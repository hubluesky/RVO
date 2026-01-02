import { Line } from "./Line";
import { Obstacle } from "./Obstacle";
import { RVOMath } from "./RVOMath";
import { Simulator } from "./Simulator";
import { IVec2Like, Vec2 } from "../packages/core/src/primitives/Vector2";
import { ISpatialIndex2D, SpatialHandle } from "../packages/core/src/interfaces/ISpatialIndex";
import { IRVOObstacleIndex } from "../packages/core/src/interfaces/IRVOObstacleIndex";

const __vecTemp1 = new Vec2();
const __vecTemp2 = new Vec2();
const __vecTemp3 = new Vec2();
const __vecTemp4 = new Vec2();
const __vecTemp5 = new Vec2();
const __vecTemp6 = new Vec2();

class KeyValuePair<TKey, TValue> {
    public constructor(readonly key: TKey, readonly value: TValue) { }
}

/**
 * 定义模拟中的代理（智能体）。
 */
export class Agent {
    private readonly agentNeighbors = new Array<KeyValuePair<number, Agent>>();
    private readonly obstacleNeighbors = new Array<KeyValuePair<number, Obstacle>>();
    private readonly orcaLines = new Array<Line>();
    readonly position: Vec2 = new Vec2();
    readonly prefVelocity: Vec2 = new Vec2();
    readonly velocity: Vec2 = new Vec2();
    radius: number = 0;
    maxSpeed: number = 0;
    timeHorizon: number = 0;
    timeHorizonObst: number = 0;
    maxNeighbors: number = 0;
    avoidenceWeight: number = 0.5;
    isFreeze: boolean = false;
    userData: any;

    /**
     * 空间索引句柄
     *
     * 用于在空间索引中标识此 Agent。
     * 由 Simulator 在 addAgent 时设置。
     * -1 表示尚未插入空间索引。
     */
    spatialHandle: SpatialHandle = -1;

    private newVelocity: Vec2 = new Vec2();

    public constructor(public readonly simulator: Simulator, public readonly id: number, public layer: number) { }

    /**
     * 计算此代理的邻居。
     *
     * @param agentIndex - Agent 空间索引
     * @param obstacleIndex - 障碍物空间索引
     * @param layerMasks - 层级掩码数组
     */
    public computeNeighbors(
        agentIndex: ISpatialIndex2D<Agent>,
        obstacleIndex: IRVOObstacleIndex<Obstacle>,
        layerMasks: readonly number[]
    ): void {
        // 障碍物邻居
        this.obstacleNeighbors.length = 0;
        const obstacleRangeSq = RVOMath.sqr(this.timeHorizonObst * this.maxSpeed + this.radius);
        obstacleIndex.queryObstacleNeighbors(
            this.position,
            obstacleRangeSq,
            (obstacle, distSq) => {
                this.insertObstacleNeighbor(obstacle, obstacleRangeSq, layerMasks);
            }
        );

        // Agent 邻居
        this.agentNeighbors.length = 0;
        if (this.maxNeighbors > 0) {
            let rangeSq = RVOMath.sqr(this.timeHorizon * this.maxSpeed + this.radius);
            const radius = Math.sqrt(rangeSq);

            agentIndex.querySphere(
                this.position as IVec2Like,
                radius,
                (neighbor, distSq) => {
                    if (neighbor === this) return;
                    const mask = layerMasks[this.layer];
                    if ((mask & (1 << neighbor.layer)) === 0) return;
                    rangeSq = this.insertAgentNeighbor(neighbor, rangeSq);
                }
            );
        }
    }

    private getAvoidenceWeight(otherAvoidenceWeight: number): number {
        return this.avoidenceWeight / (this.avoidenceWeight + otherAvoidenceWeight);
    }

    /**
     * 计算此代理的新速度。
     */
    public computeNewVelocity(timeStep: number): void {
        this.orcaLines.length = 0;

        const invTimeHorizonObst = 1.0 / this.timeHorizonObst;

        /* 创建障碍物ORCA线。 */
        for (let i = 0; i < this.obstacleNeighbors.length; ++i) {

            let obstacle1 = this.obstacleNeighbors[i].value;
            let obstacle2 = obstacle1.next;

            Vec2.subtract(__vecTemp1, obstacle1.point, this.position);
            Vec2.subtract(__vecTemp2, obstacle2.point, this.position);
            const relativePosition1 = __vecTemp1;
            const relativePosition2 = __vecTemp2;

            /*
             * 检查障碍物的速度障碍是否已经被之前构建的障碍物ORCA线处理过。
             */
            let alreadyCovered = false;

            for (let j = 0; j < this.orcaLines.length; ++j) {
                const orcaLine = this.orcaLines[j];
                Vec2.multiplyScalar(__vecTemp3, relativePosition1, invTimeHorizonObst);
                __vecTemp3.subtract(orcaLine.point);
                Vec2.multiplyScalar(__vecTemp4, relativePosition2, invTimeHorizonObst);
                __vecTemp4.subtract(orcaLine.point);
                if (Vec2.cross(__vecTemp3, orcaLine.direction) - invTimeHorizonObst * this.radius >= -RVOMath.RVO_EPSILON &&
                    Vec2.cross(__vecTemp4, orcaLine.direction) - invTimeHorizonObst * this.radius >= -RVOMath.RVO_EPSILON) {
                    alreadyCovered = true;
                    break;
                }
            }

            if (alreadyCovered)
                continue;

            /* 尚未被覆盖。检查碰撞。 */
            const distSq1 = relativePosition1.lengthSqr();
            const distSq2 = relativePosition2.lengthSqr();

            const radiusSq = RVOMath.sqr(this.radius);

            Vec2.subtract(__vecTemp3, obstacle2.point, obstacle1.point);
            const obstacleVector = __vecTemp3;
            Vec2.negate(__vecTemp4, relativePosition1);
            const rp1n = __vecTemp4;
            const s = Vec2.dot(rp1n, obstacleVector) / obstacleVector.lengthSqr();
            Vec2.multiplyScalar(__vecTemp5, obstacleVector, s);
            const distSqLine = Vec2.subtract(__vecTemp6, rp1n, __vecTemp5).lengthSqr();

            const line: Line = new Line();
            if (s < 0.0 && distSq1 <= radiusSq) {
                /* 与左顶点碰撞。如果非凸则忽略。 */
                if (obstacle1.convex) {
                    line.point.reset();
                    line.direction.reset(-relativePosition1.y, relativePosition1.x).normalize();
                    this.orcaLines.push(line);
                }

                continue;
            } else if (s > 1.0 && distSq2 <= radiusSq) {
                /*
                 * 与右顶点碰撞。如果非凸或将由相邻障碍物处理则忽略。
                 */
                if (obstacle2.convex && Vec2.cross(relativePosition2, obstacle2.direction) >= 0.0) {
                    line.point.reset();
                    line.direction.reset(-relativePosition2.y, relativePosition2.x).normalize();
                    this.orcaLines.push(line);
                }

                continue;
            } else if (s >= 0.0 && s < 1.0 && distSqLine <= radiusSq) {
                /* 与障碍物线段碰撞。 */
                line.point.reset();
                line.direction.set(obstacle1.direction).negate();
                this.orcaLines.push(line);
                continue;
            }

            /*
             * 无碰撞。计算腿部。从斜角观察时，两条腿可能来自同一顶点。
             * 当顶点非凸时，腿部延伸截止线。
             */

            const leftLegDirection: Vec2 = __vecTemp3, rightLegDirection: Vec2 = __vecTemp4;

            if (s < 0.0 && distSqLine <= radiusSq) {
                /*
                 * 从斜角观察障碍物，左顶点定义速度障碍。
                 */
                if (!obstacle1.convex) {
                    /* 忽略障碍物。 */
                    continue;
                }

                obstacle2 = obstacle1;

                const leg1 = Math.sqrt(distSq1 - radiusSq);
                leftLegDirection.reset(relativePosition1.x * leg1 - relativePosition1.y * this.radius, relativePosition1.x * this.radius + relativePosition1.y * leg1);
                leftLegDirection.divide(distSq1);
                rightLegDirection.reset(relativePosition1.x * leg1 + relativePosition1.y * this.radius, -relativePosition1.x * this.radius + relativePosition1.y * leg1);
                rightLegDirection.divide(distSq1);
            } else if (s > 1.0 && distSqLine <= radiusSq) {
                /*
                 * 从斜角观察障碍物，右顶点定义速度障碍。
                 */
                if (!obstacle2.convex) {
                    /* 忽略障碍物。 */
                    continue;
                }

                obstacle1 = obstacle2;

                const leg2 = Math.sqrt(distSq2 - radiusSq);
                leftLegDirection.reset(relativePosition2.x * leg2 - relativePosition2.y * this.radius, relativePosition2.x * this.radius + relativePosition2.y * leg2);
                leftLegDirection.divide(distSq2);
                rightLegDirection.reset(relativePosition2.x * leg2 + relativePosition2.y * this.radius, -relativePosition2.x * this.radius + relativePosition2.y * leg2);
                rightLegDirection.divide(distSq2);
            } else {
                /* 通常情况。 */
                if (obstacle1.convex) {
                    const leg1 = Math.sqrt(distSq1 - radiusSq);
                    leftLegDirection.reset(relativePosition1.x * leg1 - relativePosition1.y * this.radius, relativePosition1.x * this.radius + relativePosition1.y * leg1);
                    leftLegDirection.divide(distSq1);
                } else {
                    /* 左顶点非凸；左腿延伸截止线。 */
                    leftLegDirection.set(obstacle1.direction).negate();
                }

                if (obstacle2.convex) {
                    const leg2 = Math.sqrt(distSq2 - radiusSq);
                    rightLegDirection.reset(relativePosition2.x * leg2 + relativePosition2.y * this.radius, -relativePosition2.x * this.radius + relativePosition2.y * leg2);
                    rightLegDirection.divide(distSq2);
                } else {
                    /* 右顶点非凸；右腿延伸截止线。 */
                    rightLegDirection.set(obstacle1.direction);
                }
            }

            /*
             * 当顶点为凸时，腿部永远不能指向相邻边，
             * 而是使用相邻边的截止线。如果速度投影到"外部"腿上，
             * 则不添加约束。
             */

            const leftNeighbor = obstacle1.previous;

            let isLeftLegForeign = false;
            let isRightLegForeign = false;

            Vec2.negate(__vecTemp1, leftNeighbor.direction);
            const leftNeighborNegate = __vecTemp1;
            if (obstacle1.convex && Vec2.cross(leftLegDirection, leftNeighborNegate) >= 0.0) {
                /* 左腿指向障碍物。 */
                leftLegDirection.set(leftNeighborNegate);
                isLeftLegForeign = true;
            }

            if (obstacle2.convex && Vec2.cross(rightLegDirection, obstacle2.direction) <= 0.0) {
                /* 右腿指向障碍物。 */
                rightLegDirection.set(obstacle2.direction);
                isRightLegForeign = true;
            }

            /* 计算截止中心。 */
            Vec2.subtract(__vecTemp1, obstacle1.point, this.position);
            __vecTemp1.multiplyScalar(invTimeHorizonObst);
            const leftCutOff = __vecTemp1;
            Vec2.subtract(__vecTemp2, obstacle2.point, this.position);
            __vecTemp2.multiplyScalar(invTimeHorizonObst);
            const rightCutOff = __vecTemp2;
            Vec2.subtract(__vecTemp5, rightCutOff, leftCutOff);
            const cutOffVector = __vecTemp5;

            /* 将当前速度投影到速度障碍上。 */

            /* 检查当前速度是否投影在截止圆上。 */
            Vec2.subtract(__vecTemp6, this.velocity, leftCutOff);
            const vslc = __vecTemp6;
            const t = obstacle1 == obstacle2 ? 0.5 : Vec2.dot(vslc, cutOffVector) / cutOffVector.lengthSqr();
            const tLeft = Vec2.dot(vslc, leftLegDirection);
            const tRight = Vec2.dot(vslc, rightLegDirection);

            if ((t < 0.0 && tLeft < 0.0) || (obstacle1 == obstacle2 && tLeft < 0.0 && tRight < 0.0)) {
                /* 投影到左截止圆上。 */
                const unitW = vslc.normalize();

                line.direction.reset(unitW.y, -unitW.x);
                line.point = unitW.multiply(this.radius * invTimeHorizonObst).add(leftCutOff);
                this.orcaLines.push(line);

                continue;
            } else if (t > 1.0 && tRight < 0.0) {
                /* 投影到右截止圆上。 */
                Vec2.subtract(__vecTemp6, this.velocity, rightCutOff);
                const vsrc = __vecTemp6;
                const unitW = vsrc.normalize();

                line.direction.reset(unitW.y, -unitW.x);
                line.point = unitW.multiply(this.radius * invTimeHorizonObst).add(rightCutOff);
                this.orcaLines.push(line);

                continue;
            }

            /*
             * 投影到左腿、右腿或截止线上，取距离速度最近的。
             */
            let distSqCutoff: number;
            if (t < 0.0 || t > 1.0 || obstacle1 == obstacle2) {
                distSqCutoff = Number.MAX_VALUE;
            } else {
                Vec2.multiplyScalar(__vecTemp5, cutOffVector, t);
                __vecTemp5.add(leftCutOff);
                Vec2.subtract(__vecTemp5, this.velocity, __vecTemp5);
                distSqCutoff = __vecTemp5.lengthSqr();
            }
            let distSqLeft: number;
            if (tLeft < 0.0) {
                distSqLeft = Number.MAX_VALUE;
            } else {
                Vec2.multiplyScalar(__vecTemp5, leftLegDirection, tLeft);
                __vecTemp5.add(leftCutOff);
                Vec2.subtract(__vecTemp5, this.velocity, __vecTemp5);
                distSqLeft = __vecTemp5.lengthSqr();
            }
            let distSqRight: number;
            if (tRight < 0.0) {
                distSqRight = Number.MAX_VALUE;
            } else {
                Vec2.multiplyScalar(__vecTemp5, rightLegDirection, tRight);
                __vecTemp5.add(rightCutOff);
                Vec2.subtract(__vecTemp5, this.velocity, __vecTemp5);
                distSqRight = __vecTemp5.lengthSqr();
            }

            if (distSqCutoff <= distSqLeft && distSqCutoff <= distSqRight) {
                /* 投影到截止线上。 */
                line.direction.set(obstacle1.direction).negate();
                line.point.reset(-line.direction.y, line.direction.x).multiply(this.radius * invTimeHorizonObst).add(leftCutOff);
                this.orcaLines.push(line);
                continue;
            }

            if (distSqLeft <= distSqRight) {
                /* 投影到左腿上。 */
                if (isLeftLegForeign)
                    continue;

                line.direction = leftLegDirection;
                line.point.reset(-line.direction.y, line.direction.x).multiply(this.radius * invTimeHorizonObst).add(leftCutOff);
                this.orcaLines.push(line);
                continue;
            }

            /* 投影到右腿上。 */
            if (isRightLegForeign)
                continue;

            line.direction.set(rightLegDirection).negate();
            line.point.reset(-line.direction.y, line.direction.x).multiply(this.radius * invTimeHorizonObst).add(rightCutOff);
            this.orcaLines.push(line);
        }


        const numObstLines = this.orcaLines.length;
        const invTimeHorizon = 1.0 / this.timeHorizon;

        /* 创建代理ORCA线。 */
        for (let i = 0; i < this.agentNeighbors.length; ++i) {
            const other = this.agentNeighbors[i].value;

            Vec2.subtract(__vecTemp1, other.position, this.position);
            const relativePosition = __vecTemp1;
            Vec2.subtract(__vecTemp2, this.velocity, other.velocity);
            const relativeVelocity = __vecTemp2;
            const distSq = relativePosition.lengthSqr();
            const combinedRadius = this.radius + other.radius;
            const combinedRadiusSq = RVOMath.sqr(combinedRadius);

            const line: Line = new Line();
            let u: Vec2;

            if (distSq > combinedRadiusSq) {
                /* 无碰撞。 */
                Vec2.multiplyScalar(__vecTemp3, relativePosition, invTimeHorizon);
                Vec2.subtract(__vecTemp3, relativeVelocity, __vecTemp3);
                const w: Vec2 = __vecTemp3;

                /* 从截止中心到相对速度的向量。 */
                const wLengthSq = w.lengthSqr();
                const dotProduct1 = Vec2.dot(w, relativePosition);

                if (dotProduct1 < 0.0 && RVOMath.sqr(dotProduct1) > combinedRadiusSq * wLengthSq) {
                    /* 投影到截止圆上。 */
                    if (wLengthSq == 0) continue;
                    const wLength = Math.sqrt(wLengthSq);
                    const unitW = w.divide(wLength);

                    line.direction.reset(unitW.y, -unitW.x);
                    Vec2.multiplyScalar(__vecTemp3, unitW, combinedRadius * invTimeHorizon - wLength);
                    u = __vecTemp3;
                } else {
                    /* 投影到腿部。 */
                    const leg = Math.sqrt(distSq - combinedRadiusSq);

                    if (Vec2.cross(relativePosition, w) > 0.0) {
                        /* 投影到左腿。 */
                        line.direction.reset(relativePosition.x * leg - relativePosition.y * combinedRadius, relativePosition.x * combinedRadius + relativePosition.y * leg);

                    } else {
                        /* 投影到右腿。 */
                        line.direction.reset(relativePosition.x * leg + relativePosition.y * combinedRadius, -relativePosition.x * combinedRadius + relativePosition.y * leg).negate();
                    }

                    Vec2.multiplyScalar(line.direction, line.direction, 1 / distSq);

                    const dotProduct2 = Vec2.dot(relativeVelocity, line.direction);
                    Vec2.multiplyScalar(__vecTemp3, line.direction, dotProduct2);
                    __vecTemp3.subtract(relativeVelocity);
                    u = __vecTemp3;
                }
            } else {
                /* 发生碰撞。投影到时间步长的截止圆上。 */
                const invTimeStep = 1.0 / timeStep;

                /* 从截止中心到相对速度的向量。 */
                Vec2.multiplyScalar(__vecTemp3, relativePosition, invTimeStep);
                Vec2.subtract(__vecTemp3, relativeVelocity, __vecTemp3);
                const w = __vecTemp3;
                const wLength = w.length();
                if (wLength == 0) continue;
                const unitW = w.divide(wLength);

                line.direction.reset(unitW.y, -unitW.x);
                Vec2.multiplyScalar(__vecTemp3, unitW, combinedRadius * invTimeStep - wLength);
                u = __vecTemp3;
            }

            // Vec2.add(this.velocity, u.multiply(0.5), line.point);
            const avoidenceWeight = other.isFreeze ? 1 : this.getAvoidenceWeight(other.avoidenceWeight);
            u.multiplyScalar(avoidenceWeight);
            Vec2.add(line.point, this.velocity, u);
            this.orcaLines.push(line);
        }

        const lineFail = this.linearProgram2(this.orcaLines, this.maxSpeed, this.prefVelocity, false);
        this.newVelocity.set(lineFail.result);
        if (lineFail.count < this.orcaLines.length) {
            this.newVelocity = this.linearProgram3(this.orcaLines, numObstLines, lineFail.count, this.maxSpeed, this.newVelocity);
        }
    }

    /**
     * 将代理邻居插入到此代理的邻居集合中。
     * @param agent 要插入的代理。
     * @param rangeSq 此代理周围的平方范围。
     * @returns 更新后的 rangeSq。
     */
    private insertAgentNeighbor(agent: Agent, rangeSq: number): number {
        const distSq = Vec2.squaredDistance(this.position, agent.position);
        const radiusSq = RVOMath.sqr(this.radius + agent.radius);
        if (distSq - radiusSq >= rangeSq) return rangeSq;

        if (this.agentNeighbors.length < this.maxNeighbors) {
            this.agentNeighbors.push(new KeyValuePair(distSq, agent));
        }

        let i = this.agentNeighbors.length - 1;

        while (i != 0 && distSq < this.agentNeighbors[i - 1].key) {
            this.agentNeighbors[i] = this.agentNeighbors[i - 1];
            --i;
        }

        this.agentNeighbors[i] = new KeyValuePair(distSq, agent);

        if (this.agentNeighbors.length == this.maxNeighbors) {
            rangeSq = this.agentNeighbors[this.agentNeighbors.length - 1].key;
        }
        return rangeSq;
    }

    /**
     * 将静态障碍物邻居插入到此代理的邻居集合中。
     * @param obstacle 要插入的静态障碍物。
     * @param rangeSq 此代理周围的平方范围。
     * @param layerMasks 层级掩码数组。
     */
    private insertObstacleNeighbor(obstacle: Obstacle, rangeSq: number, layerMasks: readonly number[]): void {
        // 层级检查
        const mask = layerMasks[this.layer];
        if ((mask & (1 << obstacle.layer)) === 0) return;

        const nextObstacle = obstacle.next;
        const distSq = RVOMath.distSqPointLineSegment(obstacle.point, nextObstacle.point, this.position);

        if (distSq < rangeSq) {
            this.obstacleNeighbors.push(new KeyValuePair(distSq, obstacle));

            let i = this.obstacleNeighbors.length - 1;

            while (i != 0 && distSq < this.obstacleNeighbors[i - 1].key) {
                this.obstacleNeighbors[i] = this.obstacleNeighbors[i - 1];
                --i;
            }
            this.obstacleNeighbors[i] = new KeyValuePair(distSq, obstacle);
        }
    }

    /**
     * 更新此代理的二维位置和二维速度。
     * @param timeStep 模拟的时间步长。必须为正数。
     */
    public update(timeStep: number) {
        this.velocity.set(this.newVelocity);
        Vec2.multiplyScalar(__vecTemp1, this.velocity, timeStep);
        this.position.add(__vecTemp1);
        this.prefVelocity.reset();
    }

    /**
     * 在指定直线上求解一维线性规划问题，
     * 受由直线定义的线性约束和圆形约束限制。
     * @param lines 定义线性约束的直线。
     * @param lineNo 指定的直线约束。
     * @param radius 圆形约束的半径。
     * @param optVelocity 优化速度。
     * @param directionOpt 如果为true则优化方向。
     * @param result 线性规划结果的引用。
     * @returns 如果成功则返回速度。
     */
    private linearProgram1(lines: Array<Line>, lineNo: number, radius: number, optVelocity: Vec2, directionOpt: boolean): Vec2 {
        const lineNoDirection = lines[lineNo].direction, lineNoPoint = lines[lineNo].point;
        const dotProduct = Vec2.dot(lineNoPoint, lineNoDirection);
        const discriminant = RVOMath.sqr(dotProduct) + RVOMath.sqr(radius) - lineNoPoint.lengthSqr();

        /* 最大速度圆完全使直线lineNo失效。 */
        if (discriminant < 0.0)
            return null;

        const sqrtDiscriminant = Math.sqrt(discriminant);
        let tLeft = -dotProduct - sqrtDiscriminant;
        let tRight = -dotProduct + sqrtDiscriminant;

        for (let i = 0; i < lineNo; ++i) {
            const denominator = Vec2.cross(lineNoDirection, lines[i].direction);
            Vec2.subtract(__vecTemp1, lineNoPoint, lines[i].point);
            const numerator = Vec2.cross(lines[i].direction, __vecTemp1);

            if (Math.abs(denominator) <= RVOMath.RVO_EPSILON) {
                /* 直线lineNo和i（几乎）平行。 */
                if (numerator < 0.0)
                    return null;

                continue;
            }

            const t = numerator / denominator;
            if (denominator >= 0.0) {
                /* 直线i从右侧约束直线lineNo。 */
                tRight = Math.min(tRight, t);
            } else {
                /* 直线i从左侧约束直线lineNo。 */
                tLeft = Math.max(tLeft, t);
            }

            if (tLeft > tRight)
                return null;
        }

        let vector: Vec2;
        if (directionOpt) {
            /* 优化方向。 */
            if (Vec2.dot(optVelocity, lineNoDirection) > 0.0) {
                /* 取右极值。 */
                Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tRight);
                vector = __vecTemp1.add(lineNoPoint);
            } else {
                /* 取左极值。 */
                Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tLeft);
                vector = __vecTemp1.add(lineNoPoint);
            }
        } else {
            /* 优化最近点。 */
            Vec2.subtract(__vecTemp1, optVelocity, lineNoPoint);
            let t = Vec2.dot(lineNoDirection, __vecTemp1);
            // console.assert(tLeft <= 0 && tRight >= 0, tLeft, tRight, t);
            if (t < tLeft) {
                Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tLeft);
                vector = __vecTemp1.add(lineNoPoint);
            } else if (t > tRight) {
                Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tRight);
                vector = __vecTemp1.add(lineNoPoint);
            } else {
                // const tCenter = (tLeft + tRight) * 0.5;
                // const tMin = (tRight - tCenter) * 0.5;
                // if (t > tCenter - tMin && t < tCenter + tMin)
                //     t = Vec2.dot(optVelocity, lineNoDirection) > 0.0 ? tMin : -tMin;
                // t = t > 0 ? t * Math.abs(tRight) : t * Math.abs(tLeft);
                // 修复：当t为0时，会导致移动速度为0，角色卡死。
                if (t == 0) t = RVOMath.RVO_EPSILON;
                Vec2.multiplyScalar(__vecTemp1, lineNoDirection, t);
                vector = __vecTemp1.add(lineNoPoint);
            }
        }
        return vector;
    }

    /**
     * 求解受由直线定义的线性约束和圆形约束限制的二维线性规划问题。
     * @param lines 定义线性约束的直线。
     * @param radius 圆形约束的半径。
     * @param optVelocity 优化速度。
     * @param directionOpt 如果为true则优化方向。
     * @returns 失败时返回失败的直线编号，成功时返回直线总数。
     * 线性规划结果的引用。
     */
    private linearProgram2(lines: Array<Line>, radius: number, optVelocity: Vec2, directionOpt: boolean): { count: number, result: Vec2 } {
        let result: Vec2;
        if (directionOpt) {
            /*
             * 优化方向。注意此时优化速度为单位长度。
             */
            Vec2.multiplyScalar(__vecTemp5, optVelocity, radius);
            result = __vecTemp5;
        } else if (optVelocity.lengthSqr() > RVOMath.sqr(radius)) {
            /* 优化最近点且在圆外。 */
            Vec2.normalize(__vecTemp5, optVelocity);
            result = __vecTemp5.multiplyScalar(radius);
        } else {
            /* 优化最近点且在圆内。 */
            result = __vecTemp5.set(optVelocity);
        }

        for (let i = 0; i < lines.length; ++i) {
            Vec2.subtract(__vecTemp6, lines[i].point, result);
            const lpr = __vecTemp6;
            if (Vec2.cross(lines[i].direction, lpr) > 0.0) {
                /* 结果不满足约束i。计算新的最优结果。 */
                // const tempResult = result;
                const tempResult = this.linearProgram1(lines, i, radius, optVelocity, directionOpt);
                if (tempResult == null)
                    return { count: i, result };
                result.set(tempResult);
            }
        }

        return { count: lines.length, result };
    }

    /**
     * 求解受由直线定义的线性约束和圆形约束限制的二维线性规划问题。
     * @param lines 定义线性约束的直线。
     * @param numObstLines 障碍物直线数量。
     * @param beginLine 二维线性规划失败的直线。
     * @param radius 圆形约束的半径。
     * @param result 线性规划结果的引用。
     */
    private linearProgram3(lines: Array<Line>, numObstLines: number, beginLine: number, radius: number, result: Vec2): Vec2 {
        let distance = 0.0;

        for (let i = beginLine; i < lines.length; ++i) {
            Vec2.subtract(__vecTemp4, lines[i].point, result);
            if (Vec2.cross(lines[i].direction, __vecTemp4) > distance) {
                /* 结果不满足直线i的约束。 */
                const projLines = new Array<Line>();
                for (let ii = 0; ii < numObstLines; ++ii) {
                    projLines.push(lines[ii]);
                }

                for (let j = numObstLines; j < i; ++j) {
                    const line: Line = new Line();

                    const determinant = Vec2.cross(lines[i].direction, lines[j].direction);

                    if (Math.abs(determinant) <= RVOMath.RVO_EPSILON) {
                        /* 直线i和直线j平行。 */
                        if (Vec2.dot(lines[i].direction, lines[j].direction) > 0.0) {
                            /* 直线i和直线j指向相同方向。 */
                            continue;
                        } else {
                            /* 直线i和直线j指向相反方向。 */
                            Vec2.add(line.point, lines[i].point, lines[j].point);
                            line.point.multiplyScalar(0.5);
                        }
                    } else {
                        Vec2.subtract(line.point, lines[i].point, lines[j].point);
                        const crossVal = Vec2.cross(lines[j].direction, line.point) / determinant;
                        Vec2.multiplyScalar(line.point, lines[i].direction, crossVal);
                        Vec2.add(line.point, lines[i].point, line.point);
                    }

                    Vec2.subtract(line.direction, lines[j].direction, lines[i].direction);
                    line.direction.normalize();
                    projLines.push(line);
                }

                const results = this.linearProgram2(projLines, radius, __vecTemp4.reset(-lines[i].direction.y, lines[i].direction.x), true);
                if (results.count >= projLines.length) {
                    /*
                     * 原则上这种情况不应该发生。根据定义，结果已经在此
                     * 线性规划的可行域内。如果失败，是由于小的浮点误差，
                     * 保持当前结果。
                     */
                    result.set(results.result);
                }

                Vec2.subtract(__vecTemp4, lines[i].point, result);
                distance = Vec2.cross(lines[i].direction, __vecTemp4);
            }
        }
        return result;
    }
}