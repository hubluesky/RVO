import { Agent } from "./Agent";
import { Obstacle } from "./Obstacle";
import { RVOMath } from "./RVOMath";
import { IVector2, Vector2 } from "./Vector2";

const __vecTemp1 = new Vector2();
const __vecTemp2 = new Vector2();

/**
 * 定义一对标量值。
 */
class FloatPair {
    /**
     * 构造并初始化一对标量值。
     * @param a 第一个标量值。
     * @param b 第二个标量值。
     */
    public constructor(private a: number, private b: number) { }

    /**
     * 如果第一对标量值小于第二对标量值则返回true。
     * @param pair1 第一对标量值。
     * @param pair2 第二对标量值。
     * @returns 如果第一对标量值小于第二对标量值则返回true。
     */
    public static lessThan(pair1: FloatPair, pair2: FloatPair): boolean {
        return pair1.a < pair2.a || !(pair2.a < pair1.a) && pair1.b < pair2.b;
    }

    /**
     * 如果第一对标量值小于或等于第二对标量值则返回true。
     * @param pair1 第一对标量值。
     * @param pair2 第二对标量值。
     * @returns 如果第一对标量值小于或等于第二对标量值则返回true。
     */
    public static lessThanEq(pair1: FloatPair, pair2: FloatPair): boolean {
        return (pair1.a == pair2.a && pair1.b == pair2.b) || FloatPair.lessThan(pair1, pair2);
    }

    /**
     * 如果第一对标量值大于第二对标量值则返回true。
     * @param pair1 第一对标量值。
     * @param pair2 第二对标量值。
     * @returns 如果第一对标量值大于第二对标量值则返回true。
     */
    public static greaterThan(pair1: FloatPair, pair2: FloatPair): boolean {
        return !FloatPair.lessThanEq(pair1, pair2);
    }

    /**
     * 如果第一对标量值大于或等于第二对标量值则返回true。
     * @param pair1 第一对标量值。
     * @param pair2 第二对标量值。
     * @returns 如果第一对标量值大于或等于第二对标量值则返回true。
     */
    public static greaterThanEq(pair1: FloatPair, pair2: FloatPair): boolean {
        return !FloatPair.lessThan(pair1, pair2);
    }
}

/**
 * 定义障碍物k-D树的节点。
 */
class ObstacleTreeNode {
    obstacle: Obstacle;
    left: ObstacleTreeNode;
    right: ObstacleTreeNode;
};

/**
 * @deprecated 请使用 RVOObstacleAdapter 代替。
 * 此类将在未来版本中移除。
 *
 * RVOObstacleAdapter 使用 BinarySpaceTree2D + LineSplit 提供相同功能，
 * 同时与通用空间索引框架保持一致。
 *
 * @example
 * ```typescript
 * // 旧代码
 * const tree = new ObstacleKdTree();
 * tree.buildObstacleTree(obstacles);
 *
 * // 新代码
 * import { RVOObstacleAdapter } from './adapters/RVOObstacleAdapter';
 * const adapter = new RVOObstacleAdapter();
 * adapter.buildTree(obstacles);
 * ```
 */
export class ObstacleKdTree {
    private obstacleTree: ObstacleTreeNode;

    /**
     * 构建障碍物k-D树。
     */
    buildObstacleTree(obstacles: Obstacle[]) {
        // this.obstacleTree = new ObstacleTreeNode();
        this.obstacleTree = this.buildObstacleTreeRecursive(Array.from(obstacles), obstacles);
    }

    /**
     * 构建障碍物k-D树的递归方法。
     * @param obstacles 障碍物列表。
     * @returns 障碍物k-D树节点。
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

            /* 计算最优分割节点。 */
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
            /* 构建分割节点。 */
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
                    /* 分割障碍物j。 */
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
     * 计算指定代理的障碍物邻居。
     * @param agent 要计算障碍物邻居的代理。
     * @param rangeSq 代理周围的平方范围。
     */
    computeObstacleNeighbors(agent: Agent, rangeSq: number): void {
        this.queryObstacleTreeRecursive(agent, rangeSq, this.obstacleTree);
    }
    /**
     * 查询在指定半径内两点之间的可见性。
     * @param q1 要测试可见性的第一个点。
     * @param q2 要测试可见性的第二个点。
     * @param radius 要测试可见性的半径。
     * @returns 如果q1和q2在半径内相互可见则返回true；否则返回false。
     */
    queryVisibility(q1: IVector2, q2: IVector2, radius: number): boolean {
        return this.queryVisibilityRecursive(q1, q2, radius, this.obstacleTree);
    }


    /**
     * 计算指定代理障碍物邻居的递归方法。
     * @param agent 要计算障碍物邻居的代理。
     * @param rangeSq 代理周围的平方范围。
     * @param node 当前障碍物k-D节点。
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
                 * 仅当代理在障碍物右侧（并且可以看到障碍物）时，
                 * 才尝试此节点的障碍物。
                 */
                agent.insertObstacleNeighbor(node.obstacle, rangeSq);
            }

            /* 尝试线的另一侧。 */
            this.queryObstacleTreeRecursive(agent, rangeSq, agentLeftOfLine >= 0.0 ? node.right : node.left);
        }
    }

    /**
     * 查询在指定半径内两点之间可见性的递归方法。
     * @param q1 要测试可见性的第一个点。
     * @param q2 要测试可见性的第二个点。
     * @param radius 要测试可见性的半径。
     * @param node 当前障碍物k-D节点。
     * @returns 如果q1和q2在半径内相互可见则返回true；否则返回false。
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
            /* 可以从左到右穿过障碍物看到。 */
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
