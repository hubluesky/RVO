import { Agent } from "./Agent";
import { Obstacle } from "./Obstacle";
import { RVOMath } from "./RVOMath";
import { IVector2, Vector2 } from "./Vector2";

const __vecTemp1 = new Vector2();
const __vecTemp2 = new Vector2();

/**
 * Defines a pair of scalar values.
 */
class FloatPair {
    /**
     * Constructs and initializes a pair of scalar values.
     * @param a The first scalar value.
     * @param b The second scalar value.
     */
    public constructor(private a: number, private b: number) { }

    /**
     * Returns true if the first pair of scalar values is less than the second pair of scalar values.
     * @param pair1 The first pair of scalar values.
     * @param pair2 The second pair of scalar values.
     * @returns True if the first pair of scalar values is less than the second pair of scalar values.
     */
    public static lessThan(pair1: FloatPair, pair2: FloatPair): boolean {
        return pair1.a < pair2.a || !(pair2.a < pair1.a) && pair1.b < pair2.b;
    }

    /**
     * Returns true if the first pair of scalar values is less than or equal to the second pair of scalar values.
     * @param pair1 The first pair of scalar values.
     * @param pair2 The second pair of scalar values.
     * @returns True if the first pair of scalar values is less than or equal to the second pair of scalar values.
     */
    public static lessThanEq(pair1: FloatPair, pair2: FloatPair): boolean {
        return (pair1.a == pair2.a && pair1.b == pair2.b) || FloatPair.lessThan(pair1, pair2);
    }

    /**
     * Returns true if the first pair of scalar values is greater than the second pair of scalar values.
     * @param pair1 The first pair of scalar values.
     * @param pair2 The second pair of scalar values.
     * @returns True if the first pair of scalar values is greater than the second pair of scalar values.
     */
    public static greaterThan(pair1: FloatPair, pair2: FloatPair): boolean {
        return !FloatPair.lessThanEq(pair1, pair2);
    }

    /**
     * Returns true if the first pair of scalar values is greater than or equal to the second pair of scalar values.
     * @param pair1 The first pair of scalar values.
     * @param pair2 The second pair of scalar values.
     * @returns True if the first pair of scalar values is greater than or equal to the second pair of scalar values.
     */
    public static greaterThanEq(pair1: FloatPair, pair2: FloatPair): boolean {
        return !FloatPair.lessThan(pair1, pair2);
    }
}

/**
 * Defines a node of an obstacle k-D tree.
 */
class ObstacleTreeNode {
    obstacle: Obstacle;
    left: ObstacleTreeNode;
    right: ObstacleTreeNode;
};

export class ObstacleKdTree {
    private obstacleTree: ObstacleTreeNode;

    /**
     * Builds an obstacle k-D tree.
     */
    buildObstacleTree(obstacles: Obstacle[]) {
        // this.obstacleTree = new ObstacleTreeNode();
        this.obstacleTree = this.buildObstacleTreeRecursive(Array.from(obstacles), obstacles);
    }

    /**
     * Recursive method for building an obstacle k-D tree.
     * @param obstacles A list of obstacles.
     * @returns An obstacle k-D tree node.
     */
    buildObstacleTreeRecursive(obstacles: readonly Obstacle[], sourceObstacles: Obstacle[]): ObstacleTreeNode {
        if (obstacles.length == 0)
            return null;

        const node = new ObstacleTreeNode();

        let optimalSplit: number = 0;
        let minLeft: number = obstacles.length;
        let minRight: number = obstacles.length;

        for (let i = 0; i < obstacles.length; ++i) {
            let leftSize: number = 0;
            let rightSize: number = 0;

            const obstacleI1 = obstacles[i];
            const obstacleI2 = obstacleI1.next;

            /* Compute optimal split node. */
            for (let j = 0; j < obstacles.length; ++j) {
                if (i == j)
                    continue;

                const obstacleJ1 = obstacles[j];
                const obstacleJ2 = obstacleJ1.next;

                const j1LeftOfI: number = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ1.point);
                const j2LeftOfI: number = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ2.point);

                if (j1LeftOfI >= -RVOMath.RVO_EPSILON && j2LeftOfI >= -RVOMath.RVO_EPSILON) {
                    ++leftSize;
                } else if (j1LeftOfI <= RVOMath.RVO_EPSILON && j2LeftOfI <= RVOMath.RVO_EPSILON) {
                    ++rightSize;
                } else {
                    ++leftSize;
                    ++rightSize;
                }

                if (FloatPair.greaterThanEq(new FloatPair(Math.max(leftSize, rightSize), Math.min(leftSize, rightSize)),
                    new FloatPair(Math.max(minLeft, minRight), Math.min(minLeft, minRight)))) {
                    break;
                }
            }

            if (FloatPair.lessThan(new FloatPair(Math.max(leftSize, rightSize), Math.min(leftSize, rightSize)),
                new FloatPair(Math.max(minLeft, minRight), Math.min(minLeft, minRight)))) {
                minLeft = leftSize;
                minRight = rightSize;
                optimalSplit = i;
            }
        }

        {
            /* Build split node. */
            const leftObstacles = new Array<Obstacle>(minLeft);
            const rightObstacles = new Array<Obstacle>(minRight);

            let leftCounter: number = 0;
            let rightCounter: number = 0;
            const i: number = optimalSplit;

            const obstacleI1 = obstacles[i];
            const obstacleI2 = obstacleI1.next;

            for (let j = 0; j < obstacles.length; ++j) {
                if (i == j)
                    continue;

                const obstacleJ1 = obstacles[j];
                const obstacleJ2 = obstacleJ1.next;

                const j1LeftOfI: number = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ1.point);
                const j2LeftOfI: number = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ2.point);

                if (j1LeftOfI >= -RVOMath.RVO_EPSILON && j2LeftOfI >= -RVOMath.RVO_EPSILON) {
                    leftObstacles[leftCounter++] = obstacles[j];
                } else if (j1LeftOfI <= RVOMath.RVO_EPSILON && j2LeftOfI <= RVOMath.RVO_EPSILON) {
                    rightObstacles[rightCounter++] = obstacles[j];
                } else {
                    /* Split obstacle j. */
                    const i2si1 = Vector2.subtract(obstacleI2.point, obstacleI1.point, __vecTemp1);
                    const t: number = Vector2.cross(i2si1, Vector2.subtract(obstacleJ1.point, obstacleI1.point, __vecTemp2)) / Vector2.cross(i2si1, Vector2.subtract(obstacleJ1.point, obstacleJ2.point, __vecTemp2));

                    const splitPoint: Vector2 = Vector2.subtract(obstacleJ2.point, obstacleJ1.point, __vecTemp1).multiply(t).add(obstacleJ1.point);

                    const newObstacle = new Obstacle(obstacleJ1.id, obstacleJ1.layer);
                    newObstacle.point = splitPoint;
                    newObstacle.previous = obstacleJ1;
                    newObstacle.next = obstacleJ2;
                    newObstacle.convex = true;
                    newObstacle.direction = obstacleJ1.direction;

                    sourceObstacles.push(newObstacle);

                    obstacleJ1.next = newObstacle;
                    obstacleJ2.previous = newObstacle;

                    if (j1LeftOfI > 0.0) {
                        leftObstacles[leftCounter++] = obstacleJ1;
                        rightObstacles[rightCounter++] = newObstacle;
                    } else {
                        rightObstacles[rightCounter++] = obstacleJ1;
                        leftObstacles[leftCounter++] = newObstacle;
                    }
                }
            }

            node.obstacle = obstacleI1;
            node.left = this.buildObstacleTreeRecursive(leftObstacles, sourceObstacles);
            node.right = this.buildObstacleTreeRecursive(rightObstacles, sourceObstacles);

            return node;
        }
    }

    /**
     * Computes the obstacle neighbors of the specified agent.
     * @param agent The agent for which obstacle neighbors are to be computed.
     * @param rangeSq The squared range around the agent.
     */
    computeObstacleNeighbors(agent: Agent, rangeSq: number): void {
        this.queryObstacleTreeRecursive(agent, rangeSq, this.obstacleTree);
    }
    /**
     * Queries the visibility between two points within a specified radius.
     * @param q1 The first point between which visibility is to be tested.
     * @param q2 The second point between which visibility is to be tested.
     * @param radius The radius within which visibility is to be tested.
     * @returns True if q1 and q2 are mutually visible within the radius; false otherwise.
     */
    queryVisibility(q1: IVector2, q2: IVector2, radius: number): boolean {
        return this.queryVisibilityRecursive(q1, q2, radius, this.obstacleTree);
    }


    /**
     * Recursive method for computing the obstacle neighbors of the specified agent.
     * @param agent The agent for which obstacle neighbors are to be computed.
     * @param rangeSq The squared range around the agent.
     * @param node The current obstacle k-D node.
     */
    queryObstacleTreeRecursive(agent: Agent, rangeSq: number, node: ObstacleTreeNode): void {
        if (node == null) return;
        const obstacle1 = node.obstacle;
        const obstacle2 = obstacle1.next;

        const agentLeftOfLine = RVOMath.leftOf(obstacle1.point, obstacle2.point, agent.position);

        this.queryObstacleTreeRecursive(agent, rangeSq, agentLeftOfLine >= 0.0 ? node.left : node.right);

        const distSqLine = RVOMath.sqr(agentLeftOfLine) / Vector2.subtract(obstacle2.point, obstacle1.point, __vecTemp1).lengthSq();

        if (distSqLine < rangeSq) {
            if (agentLeftOfLine < 0.0) {
                /*
                 * Try obstacle at this node only if agent is on right side of
                 * obstacle (and can see obstacle).
                 */
                agent.insertObstacleNeighbor(node.obstacle, rangeSq);
            }

            /* Try other side of line. */
            this.queryObstacleTreeRecursive(agent, rangeSq, agentLeftOfLine >= 0.0 ? node.right : node.left);
        }
    }

    /**
     * Recursive method for querying the visibility between two points within a specified radius.
     * @param q1 The first point between which visibility is to be tested.
     * @param q2 The second point between which visibility is to be tested.
     * @param radius The radius within which visibility is to be tested.
     * @param node The current obstacle k-D node.
     * @returns True if q1 and q2 are mutually visible within the radius; false otherwise.
     */
    queryVisibilityRecursive(q1: IVector2, q2: IVector2, radius: number, node: ObstacleTreeNode): boolean {
        if (node == null) return true;

        const obstacle1 = node.obstacle;
        const obstacle2 = obstacle1.next;

        const q1LeftOfI = RVOMath.leftOf(obstacle1.point, obstacle2.point, q1);
        const q2LeftOfI = RVOMath.leftOf(obstacle1.point, obstacle2.point, q2);
        const invLengthI = 1.0 / Vector2.subtract(obstacle2.point, obstacle1.point, __vecTemp1).lengthSq();

        if (q1LeftOfI >= 0.0 && q2LeftOfI >= 0.0) {
            return this.queryVisibilityRecursive(q1, q2, radius, node.left) && ((RVOMath.sqr(q1LeftOfI) * invLengthI >= RVOMath.sqr(radius)
                && RVOMath.sqr(q2LeftOfI) * invLengthI >= RVOMath.sqr(radius)) || this.queryVisibilityRecursive(q1, q2, radius, node.right));
        }

        if (q1LeftOfI <= 0.0 && q2LeftOfI <= 0.0) {
            return this.queryVisibilityRecursive(q1, q2, radius, node.right) && ((RVOMath.sqr(q1LeftOfI) * invLengthI >= RVOMath.sqr(radius)
                && RVOMath.sqr(q2LeftOfI) * invLengthI >= RVOMath.sqr(radius)) || this.queryVisibilityRecursive(q1, q2, radius, node.left));
        }

        if (q1LeftOfI >= 0.0 && q2LeftOfI <= 0.0) {
            /* One can see through obstacle from left to right. */
            return this.queryVisibilityRecursive(q1, q2, radius, node.left) && this.queryVisibilityRecursive(q1, q2, radius, node.right);
        }

        const point1LeftOfQ = RVOMath.leftOf(q1, q2, obstacle1.point);
        const point2LeftOfQ = RVOMath.leftOf(q1, q2, obstacle2.point);
        const invLengthQ = 1.0 / Vector2.subtract(q2, q1, __vecTemp1).lengthSq();

        return point1LeftOfQ * point2LeftOfQ >= 0.0 && RVOMath.sqr(point1LeftOfQ) * invLengthQ > RVOMath.sqr(radius)
            && RVOMath.sqr(point2LeftOfQ) * invLengthQ > RVOMath.sqr(radius)
            && this.queryVisibilityRecursive(q1, q2, radius, node.left) && this.queryVisibilityRecursive(q1, q2, radius, node.right);
    }
}
