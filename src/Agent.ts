import { Line } from "./Line";
import { Obstacle } from "./Obstacle";
import { RVOMath } from "./RVOMath";
import { IVec2Like, Vec2 } from "../packages/core/src/primitives/Vector2";
import { ISpatialIndex2D, SpatialHandle } from "../packages/core/src/interfaces/ISpatialIndex";
import { IRVOObstacleIndex } from "../packages/core/src/interfaces/IRVOObstacleIndex";
import { IShape } from "./shapes/IShape";
import { VOComputer, IAgentVO } from "./algorithms/vo/VOComputer";

// 模块级临时变量（零GC，性能关键）
const __vecTemp1 = new Vec2();
const __vecTemp2 = new Vec2();
const __vecTemp3 = new Vec2();
const __vecTemp4 = new Vec2();
const __vecTemp5 = new Vec2();
const __vecTemp6 = new Vec2();

class KeyValuePair<TKey, TValue> {
  constructor(readonly key: TKey, readonly value: TValue) {}
}

/**
 * Simulator 接口（用于 Agent）
 * 避免循环依赖
 */
export interface ISimulator {
  getVOComputer(): VOComputer;
}

/**
 * RVO Agent（支持多形状）
 *
 * 关键特性：
 * 1. 使用 shape: IShape 替代 radius
 * 2. 支持 rotation 属性（用于OBB/Capsule）
 * 3. 零GC设计
 */
export class Agent implements IAgentVO {
  // === 形状信息 ===
  public readonly shape: IShape;
  public rotation: number = 0; // 弧度，用于OBB/Capsule

  // === 位置和运动 ===
  public readonly position: Vec2 = new Vec2();
  public readonly velocity: Vec2 = new Vec2();
  public readonly prefVelocity: Vec2 = new Vec2();
  private readonly newVelocity: Vec2 = new Vec2();

  // === RVO参数 ===
  public maxSpeed: number = 0;
  public timeHorizon: number = 0;
  public timeHorizonObst: number = 0;
  public maxNeighbors: number = 0;
  public avoidanceWeight: number = 0.5;

  // === 邻居和ORCA线（预分配避免GC）===
  private readonly _agentNeighbors: Array<KeyValuePair<number, Agent>> = [];
  private readonly obstacleNeighbors: Array<KeyValuePair<number, Obstacle>> = [];
  private readonly orcaLines: Array<Line> = [];

  /**
   * 获取当前帧的Agent邻居列表
   * 用于碰撞分离等后处理
   */
  public get agentNeighbors(): readonly Agent[] {
    // 返回邻居Agent数组（缓存以避免重复创建）
    const result: Agent[] = [];
    for (let i = 0; i < this._agentNeighbors.length; i++) {
      result.push(this._agentNeighbors[i].value);
    }
    return result;
  }

  // === 其他 ===
  public readonly id: number;
  public layer: number;
  public isFreeze: boolean = false;
  public userData: any;

  /**
   * 空间索引句柄
   *
   * 用于在空间索引中标识此 Agent。
   * 由 Simulator 在 addAgent 时设置。
   * -1 表示尚未插入空间索引。
   */
  spatialHandle: SpatialHandle = -1;

  constructor(
    public readonly simulator: ISimulator,
    id: number,
    layer: number,
    shape: IShape
  ) {
    this.id = id;
    this.layer = layer;
    this.shape = shape;
  }

  /**
   * 获取包围半径（用于邻居查询）
   */
  getBoundingRadius(): number {
    return this.shape.getBoundingRadius();
  }

  /**
   * 计算邻居
   */
  computeNeighbors(
    agentIndex: ISpatialIndex2D<Agent>,
    obstacleIndex: IRVOObstacleIndex<Obstacle>,
    layerMasks: readonly number[]
  ): void {
    // 障碍物邻居
    this.obstacleNeighbors.length = 0;
    const boundingRadius = this.getBoundingRadius();
    const obstacleRangeSq = RVOMath.sqr(this.timeHorizonObst * this.maxSpeed + boundingRadius);
    obstacleIndex.queryObstacleNeighbors(
      this.position,
      obstacleRangeSq,
      (obstacle, distSq) => {
        this.insertObstacleNeighbor(obstacle, obstacleRangeSq, layerMasks);
      }
    );

    // 代理邻居
    this._agentNeighbors.length = 0;
    if (this.maxNeighbors > 0) {
      let rangeSq = RVOMath.sqr(this.timeHorizon * this.maxSpeed + boundingRadius);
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

  /**
   * 插入代理邻居
   */
  private insertAgentNeighbor(agent: Agent, rangeSq: number): number {
    const distSq = Vec2.squaredDistance(this.position, agent.position);
    const combinedRadius = this.getBoundingRadius() + agent.getBoundingRadius();
    const radiusSq = RVOMath.sqr(combinedRadius);
    if (distSq - radiusSq >= rangeSq) return rangeSq;

    if (this._agentNeighbors.length < this.maxNeighbors) {
      this._agentNeighbors.push(new KeyValuePair(distSq, agent));
    }

    let i = this._agentNeighbors.length - 1;
    while (i !== 0 && distSq < this._agentNeighbors[i - 1].key) {
      this._agentNeighbors[i] = this._agentNeighbors[i - 1];
      --i;
    }
    this._agentNeighbors[i] = new KeyValuePair(distSq, agent);

    if (this._agentNeighbors.length === this.maxNeighbors) {
      rangeSq = this._agentNeighbors[this._agentNeighbors.length - 1].key;
    }
    return rangeSq;
  }

  /**
   * 插入障碍物邻居
   */
  private insertObstacleNeighbor(
    obstacle: Obstacle,
    rangeSq: number,
    layerMasks: readonly number[]
  ): void {
    const mask = layerMasks[this.layer];
    if ((mask & (1 << obstacle.layer)) === 0) return;

    const nextObstacle = obstacle.next;
    const distSq = RVOMath.distSqPointLineSegment(
      obstacle.point,
      nextObstacle.point,
      this.position
    );

    if (distSq < rangeSq) {
      this.obstacleNeighbors.push(new KeyValuePair(distSq, obstacle));

      let i = this.obstacleNeighbors.length - 1;
      while (i !== 0 && distSq < this.obstacleNeighbors[i - 1].key) {
        this.obstacleNeighbors[i] = this.obstacleNeighbors[i - 1];
        --i;
      }
      this.obstacleNeighbors[i] = new KeyValuePair(distSq, obstacle);
    }
  }

  /**
   * 更新代理位置
   */
  update(timeStep: number): void {
    this.velocity.set(this.newVelocity);
    Vec2.multiplyScalar(__vecTemp1, this.velocity, timeStep);
    this.position.add(__vecTemp1);
    this.prefVelocity.reset();
  }

  /**
   * 计算新速度
   */
  computeNewVelocity(timeStep: number): void {
    this.orcaLines.length = 0;

    const voComputer = this.simulator.getVOComputer();

    // 障碍物ORCA线
    for (let i = 0; i < this.obstacleNeighbors.length; ++i) {
      voComputer.computeObstacleORCALines(
        this,
        this.obstacleNeighbors[i].value,
        this.orcaLines
      );
    }

    const numObstLines = this.orcaLines.length;

    // 代理ORCA线
    for (let i = 0; i < this._agentNeighbors.length; ++i) {
      voComputer.computeAgentORCALine(
        this,
        this._agentNeighbors[i].value,
        timeStep,
        this.orcaLines
      );
    }

    // 线性规划求解
    const lineFail = this.linearProgram2(
      this.orcaLines,
      this.maxSpeed,
      this.prefVelocity,
      false
    );
    this.newVelocity.set(lineFail.result);

    if (lineFail.count < this.orcaLines.length) {
      this.newVelocity.set(
        this.linearProgram3(
          this.orcaLines,
          numObstLines,
          lineFail.count,
          this.maxSpeed,
          this.newVelocity
        )
      );
    }
  }

  // === 线性规划求解器 ===

  private linearProgram1(lines: Array<Line>, lineNo: number, radius: number, optVelocity: Vec2, directionOpt: boolean): Vec2 | null {
    const lineNoDirection = lines[lineNo].direction, lineNoPoint = lines[lineNo].point;
    const dotProduct = Vec2.dot(lineNoPoint, lineNoDirection);
    const discriminant = RVOMath.sqr(dotProduct) + RVOMath.sqr(radius) - lineNoPoint.lengthSqr();

    if (discriminant < 0.0) return null;

    const sqrtDiscriminant = Math.sqrt(discriminant);
    let tLeft = -dotProduct - sqrtDiscriminant;
    let tRight = -dotProduct + sqrtDiscriminant;

    for (let i = 0; i < lineNo; ++i) {
      const denominator = Vec2.cross(lineNoDirection, lines[i].direction);
      Vec2.subtract(__vecTemp1, lineNoPoint, lines[i].point);
      const numerator = Vec2.cross(lines[i].direction, __vecTemp1);

      if (Math.abs(denominator) <= RVOMath.RVO_EPSILON) {
        if (numerator < 0.0) return null;
        continue;
      }

      const t = numerator / denominator;
      if (denominator >= 0.0) {
        tRight = Math.min(tRight, t);
      } else {
        tLeft = Math.max(tLeft, t);
      }

      if (tLeft > tRight) return null;
    }

    let vector: Vec2;
    if (directionOpt) {
      if (Vec2.dot(optVelocity, lineNoDirection) > 0.0) {
        Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tRight);
        vector = __vecTemp1.add(lineNoPoint);
      } else {
        Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tLeft);
        vector = __vecTemp1.add(lineNoPoint);
      }
    } else {
      Vec2.subtract(__vecTemp1, optVelocity, lineNoPoint);
      let t = Vec2.dot(lineNoDirection, __vecTemp1);
      if (t < tLeft) {
        Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tLeft);
        vector = __vecTemp1.add(lineNoPoint);
      } else if (t > tRight) {
        Vec2.multiplyScalar(__vecTemp1, lineNoDirection, tRight);
        vector = __vecTemp1.add(lineNoPoint);
      } else {
        if (t === 0) t = RVOMath.RVO_EPSILON;
        Vec2.multiplyScalar(__vecTemp1, lineNoDirection, t);
        vector = __vecTemp1.add(lineNoPoint);
      }
    }
    return vector;
  }

  private linearProgram2(lines: Array<Line>, radius: number, optVelocity: Vec2, directionOpt: boolean): { count: number, result: Vec2 } {
    let result: Vec2;
    if (directionOpt) {
      Vec2.multiplyScalar(__vecTemp5, optVelocity, radius);
      result = __vecTemp5;
    } else if (optVelocity.lengthSqr() > RVOMath.sqr(radius)) {
      Vec2.normalize(__vecTemp5, optVelocity);
      result = __vecTemp5.multiplyScalar(radius);
    } else {
      result = __vecTemp5.set(optVelocity);
    }

    for (let i = 0; i < lines.length; ++i) {
      Vec2.subtract(__vecTemp6, lines[i].point, result);
      if (Vec2.cross(lines[i].direction, __vecTemp6) > 0.0) {
        const tempResult = this.linearProgram1(lines, i, radius, optVelocity, directionOpt);
        if (tempResult === null) return { count: i, result };
        result.set(tempResult);
      }
    }

    return { count: lines.length, result };
  }

  private linearProgram3(lines: Array<Line>, numObstLines: number, beginLine: number, radius: number, result: Vec2): Vec2 {
    let distance = 0.0;

    for (let i = beginLine; i < lines.length; ++i) {
      Vec2.subtract(__vecTemp4, lines[i].point, result);
      if (Vec2.cross(lines[i].direction, __vecTemp4) > distance) {
        const projLines = new Array<Line>();
        for (let ii = 0; ii < numObstLines; ++ii) {
          projLines.push(lines[ii]);
        }

        for (let j = numObstLines; j < i; ++j) {
          const line: Line = new Line();
          const determinant = Vec2.cross(lines[i].direction, lines[j].direction);

          if (Math.abs(determinant) <= RVOMath.RVO_EPSILON) {
            if (Vec2.dot(lines[i].direction, lines[j].direction) > 0.0) {
              continue;
            } else {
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
          result.set(results.result);
        }

        Vec2.subtract(__vecTemp4, lines[i].point, result);
        distance = Vec2.cross(lines[i].direction, __vecTemp4);
      }
    }
    return result;
  }
}
