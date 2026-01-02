import { Line } from '../../Line';
import { Obstacle } from '../../Obstacle';
import { RVOMath } from '../../RVOMath';
import { Vec2 } from '../../../packages/core/src/primitives/Vector2';
import { IShape, ShapeType } from '../../shapes/IShape';
import { ShapeSupport } from '../ShapeSupport';

// 模块级临时变量（零GC，性能关键）
const __relPos = new Vec2();
const __relVel = new Vec2();
const __w = new Vec2();
const __unitW = new Vec2();
const __u = new Vec2();
const __temp1 = new Vec2();
const __temp2 = new Vec2();
const __temp3 = new Vec2();
const __temp4 = new Vec2();
const __temp5 = new Vec2();
const __temp6 = new Vec2();

/**
 * Agent 接口（用于 VOComputer）
 * 避免循环依赖
 */
export interface IAgentVO {
  readonly position: Vec2;
  readonly velocity: Vec2;
  readonly shape: IShape;
  rotation: number;
  getBoundingRadius(): number;
  timeHorizon: number;
  timeHorizonObst: number;
  avoidanceWeight: number;
  isFreeze: boolean;
}

/**
 * Velocity Obstacle 计算器
 *
 * 负责计算不同形状组合的 ORCA 线。
 * 第一版使用等效圆近似，后续可扩展为精确计算。
 *
 * 性能优化：
 * - 所有临时变量使用模块级静态变量
 * - 避免任何运行时对象分配
 * - 热路径代码内联
 */
export class VOComputer {

  /**
   * 计算Agent-Agent的ORCA线
   *
   * 支持9种形状组合（3x3矩阵）
   */
  computeAgentORCALine(
    agent: IAgentVO,
    other: IAgentVO,
    timeStep: number,
    orcaLines: Line[]
  ): void {
    // 计算相对位置：other.position - agent.position
    Vec2.subtract(__relPos, other.position, agent.position);
    // 计算相对速度：agent.velocity - other.velocity
    Vec2.subtract(__relVel, agent.velocity, other.velocity);

    // 获取等效半径（使用方向性支撑函数）
    const distSq = __relPos.lengthSqr();

    let combinedRadius: number;
    if (distSq > RVOMath.RVO_EPSILON) {
      // 正常情况：使用方向性等效半径
      combinedRadius = ShapeSupport.getCombinedEquivalentRadius(
        agent.shape, agent.rotation,
        other.shape, other.rotation,
        __relPos
      );
    } else {
      // 距离为0：方向未定义，使用包围圆作为后备
      combinedRadius = agent.getBoundingRadius() + other.getBoundingRadius();
    }

    const timeHorizon = agent.timeHorizon;

    // 根据形状组合选择算法
    // 使用位运算快速生成形状组合键
    const key = (agent.shape.type << 4) | other.shape.type;

    switch (key) {
      // === 圆形组合（精确计算） ===
      case (ShapeType.Circle << 4) | ShapeType.Circle:
        this.computeCircleCircleORCALine(
          agent, other, __relPos, __relVel,
          combinedRadius, timeStep, timeHorizon, orcaLines
        );
        break;

      // === 所有其他组合（等效圆近似） ===
      default:
        // 第一版：使用等效圆近似（保守但安全）
        // 对于互动广告场景，这种保守策略是可接受的
        this.computeCircleCircleORCALine(
          agent, other, __relPos, __relVel,
          combinedRadius, timeStep, timeHorizon, orcaLines
        );
        break;
    }
  }

  /**
   * 圆形-圆形 ORCA 线计算（精确）
   *
   * 直接使用原 RVO2 算法，修正了所有bug
   *
   * 关键修正：
   * 1. w = relVel - relPos/τ（不是 relPos/τ - relVel）
   * 2. 使用 Vec2 静态方法进行标量乘法
   * 3. 添加零向量检查避免除零错误
   */
  private computeCircleCircleORCALine(
    agent: IAgentVO,
    other: IAgentVO,
    relPos: Vec2,
    relVel: Vec2,
    combinedRadius: number,
    timeStep: number,
    timeHorizon: number,
    orcaLines: Line[]
  ): void {
    const distSq = relPos.lengthSqr();
    const combinedRadiusSq = RVOMath.sqr(combinedRadius);
    const invTimeHorizon = 1.0 / timeHorizon;

    const line = new Line();

    if (distSq > combinedRadiusSq) {
      // ============ 无碰撞情况 ============

      // 【修正】w = relVel - relPos * invTimeHorizon
      // 这是从截止中心指向相对速度的向量
      Vec2.multiplyScalar(__temp1, relPos, invTimeHorizon);
      Vec2.subtract(__w, relVel, __temp1);

      const wLengthSq = __w.lengthSqr();

      // 【添加】零向量检查，避免除零
      if (wLengthSq < RVOMath.RVO_EPSILON * RVOMath.RVO_EPSILON) {
        return; // 相对速度恰好在截止中心，跳过
      }

      const dotProduct1 = Vec2.dot(__w, relPos);

      if (dotProduct1 < 0.0 && RVOMath.sqr(dotProduct1) > combinedRadiusSq * wLengthSq) {
        // ---- 投影到截止圆上 ----
        const wLength = Math.sqrt(wLengthSq);
        Vec2.multiplyScalar(__unitW, __w, 1.0 / wLength);

        line.direction.reset(__unitW.y, -__unitW.x);

        // 【修正】u = unitW * (combinedRadius * invTimeHorizon - wLength)
        Vec2.multiplyScalar(__u, __unitW, combinedRadius * invTimeHorizon - wLength);
        Vec2.add(line.point, agent.velocity, __u);
      } else {
        // ---- 投影到腿上 ----
        const leg = Math.sqrt(distSq - combinedRadiusSq);

        if (Vec2.cross(relPos, __w) > 0.0) {
          // 左腿
          line.direction.reset(
            relPos.x * leg - relPos.y * combinedRadius,
            relPos.x * combinedRadius + relPos.y * leg
          );
        } else {
          // 右腿
          line.direction.reset(
            -(relPos.x * leg + relPos.y * combinedRadius),
            relPos.x * combinedRadius - relPos.y * leg
          );
        }
        line.direction.divide(distSq);

        const dotProduct2 = Vec2.dot(relVel, line.direction);
        Vec2.multiplyScalar(__u, line.direction, dotProduct2);
        Vec2.subtract(__u, __u, relVel);
        Vec2.add(line.point, agent.velocity, __u);
      }
    } else {
      // ============ 碰撞情况 ============
      const invTimeStep = 1.0 / timeStep;

      // 【修正】w = relVel - relPos * invTimeStep
      Vec2.multiplyScalar(__temp1, relPos, invTimeStep);
      Vec2.subtract(__w, relVel, __temp1);

      const wLength = __w.length();

      // 【添加】零向量检查
      if (wLength < RVOMath.RVO_EPSILON) {
        return;
      }

      Vec2.multiplyScalar(__unitW, __w, 1.0 / wLength);

      line.direction.reset(__unitW.y, -__unitW.x);

      // 【修正】u = unitW * (combinedRadius * invTimeStep - wLength)
      Vec2.multiplyScalar(__u, __unitW, combinedRadius * invTimeStep - wLength);
      Vec2.add(line.point, agent.velocity, __u);
    }

    // 应用避障权重
    const otherWeight = other.isFreeze ? 0 : other.avoidanceWeight;
    const weight = agent.avoidanceWeight / (agent.avoidanceWeight + otherWeight);

    // 【修正】正确的权重应用方式
    // line.point = agent.velocity + u * weight
    // 而不是 line.point *= weight
    Vec2.subtract(__temp1, line.point, agent.velocity); // 提取 u
    Vec2.multiplyScalar(__temp1, __temp1, weight);      // u * weight
    Vec2.add(line.point, agent.velocity, __temp1);      // agent.velocity + u * weight

    orcaLines.push(line);
  }

  /**
   * 计算障碍物 ORCA 线
   *
   * 从原 Agent.computeNewVelocity 中提取，
   * 将 this.radius 替换为 agent.getBoundingRadius()
   */
  computeObstacleORCALines(
    agent: IAgentVO,
    obstacle: Obstacle,
    orcaLines: Line[]
  ): void {
    const invTimeHorizonObst = 1.0 / agent.timeHorizonObst;

    let obstacle1 = obstacle;
    let obstacle2 = obstacle1.next;

    Vec2.subtract(__temp1, obstacle1.point, agent.position);
    Vec2.subtract(__temp2, obstacle2.point, agent.position);
    const relativePosition1 = __temp1;
    const relativePosition2 = __temp2;

    // 计算方向性半径：使用障碍物法向量（垂直于障碍物线段）
    // 障碍物的direction是沿着线段方向，我们需要垂直方向来计算有效半径
    const obstacleNormal = { x: -obstacle1.direction.y, y: obstacle1.direction.x };
    const radius = ShapeSupport.getSupportDistance(
      agent.shape,
      agent.rotation,
      obstacleNormal
    );

    // 检查是否已被之前的ORCA线覆盖
    let alreadyCovered = false;
    for (let j = 0; j < orcaLines.length; ++j) {
      const orcaLine = orcaLines[j];
      Vec2.multiplyScalar(__temp3, relativePosition1, invTimeHorizonObst);
      __temp3.subtract(orcaLine.point);
      Vec2.multiplyScalar(__temp4, relativePosition2, invTimeHorizonObst);
      __temp4.subtract(orcaLine.point);
      if (Vec2.cross(__temp3, orcaLine.direction) - invTimeHorizonObst * radius >= -RVOMath.RVO_EPSILON &&
          Vec2.cross(__temp4, orcaLine.direction) - invTimeHorizonObst * radius >= -RVOMath.RVO_EPSILON) {
        alreadyCovered = true;
        break;
      }
    }

    if (alreadyCovered) return;

    // 检查碰撞
    const distSq1 = relativePosition1.lengthSqr();
    const distSq2 = relativePosition2.lengthSqr();
    const radiusSq = RVOMath.sqr(radius);

    Vec2.subtract(__temp3, obstacle2.point, obstacle1.point);
    const obstacleVector = __temp3;
    Vec2.negate(__temp4, relativePosition1);
    const rp1n = __temp4;
    const s = Vec2.dot(rp1n, obstacleVector) / obstacleVector.lengthSqr();
    Vec2.multiplyScalar(__temp5, obstacleVector, s);
    const distSqLine = Vec2.subtract(__temp6, rp1n, __temp5).lengthSqr();

    const line: Line = new Line();

    if (s < 0.0 && distSq1 <= radiusSq) {
      // 与左顶点碰撞
      if (obstacle1.convex) {
        line.point.reset();
        line.direction.reset(-relativePosition1.y, relativePosition1.x).normalize();
        orcaLines.push(line);
      }
      return;
    } else if (s > 1.0 && distSq2 <= radiusSq) {
      // 与右顶点碰撞
      if (obstacle2.convex && Vec2.cross(relativePosition2, obstacle2.direction) >= 0.0) {
        line.point.reset();
        line.direction.reset(-relativePosition2.y, relativePosition2.x).normalize();
        orcaLines.push(line);
      }
      return;
    } else if (s >= 0.0 && s < 1.0 && distSqLine <= radiusSq) {
      // 与障碍物线段碰撞
      line.point.reset();
      line.direction.set(obstacle1.direction).negate();
      orcaLines.push(line);
      return;
    }

    // 无碰撞，计算腿部
    const leftLegDirection = __temp3;
    const rightLegDirection = __temp4;

    if (s < 0.0 && distSqLine <= radiusSq) {
      if (!obstacle1.convex) return;

      obstacle2 = obstacle1;
      const leg1 = Math.sqrt(distSq1 - radiusSq);
      leftLegDirection.reset(
        relativePosition1.x * leg1 - relativePosition1.y * radius,
        relativePosition1.x * radius + relativePosition1.y * leg1
      ).divide(distSq1);
      rightLegDirection.reset(
        relativePosition1.x * leg1 + relativePosition1.y * radius,
        -relativePosition1.x * radius + relativePosition1.y * leg1
      ).divide(distSq1);
    } else if (s > 1.0 && distSqLine <= radiusSq) {
      if (!obstacle2.convex) return;

      obstacle1 = obstacle2;
      const leg2 = Math.sqrt(distSq2 - radiusSq);
      leftLegDirection.reset(
        relativePosition2.x * leg2 - relativePosition2.y * radius,
        relativePosition2.x * radius + relativePosition2.y * leg2
      ).divide(distSq2);
      rightLegDirection.reset(
        relativePosition2.x * leg2 + relativePosition2.y * radius,
        -relativePosition2.x * radius + relativePosition2.y * leg2
      ).divide(distSq2);
    } else {
      if (obstacle1.convex) {
        const leg1 = Math.sqrt(distSq1 - radiusSq);
        leftLegDirection.reset(
          relativePosition1.x * leg1 - relativePosition1.y * radius,
          relativePosition1.x * radius + relativePosition1.y * leg1
        ).divide(distSq1);
      } else {
        leftLegDirection.set(obstacle1.direction).negate();
      }

      if (obstacle2.convex) {
        const leg2 = Math.sqrt(distSq2 - radiusSq);
        rightLegDirection.reset(
          relativePosition2.x * leg2 + relativePosition2.y * radius,
          -relativePosition2.x * radius + relativePosition2.y * leg2
        ).divide(distSq2);
      } else {
        rightLegDirection.set(obstacle1.direction);
      }
    }

    // 检查腿部是否指向相邻边
    const leftNeighbor = obstacle1.previous;
    let isLeftLegForeign = false;
    let isRightLegForeign = false;

    Vec2.negate(__temp1, leftNeighbor.direction);
    if (obstacle1.convex && Vec2.cross(leftLegDirection, __temp1) >= 0.0) {
      leftLegDirection.set(__temp1);
      isLeftLegForeign = true;
    }

    if (obstacle2.convex && Vec2.cross(rightLegDirection, obstacle2.direction) <= 0.0) {
      rightLegDirection.set(obstacle2.direction);
      isRightLegForeign = true;
    }

    // 计算截止中心
    Vec2.subtract(__temp1, obstacle1.point, agent.position);
    __temp1.multiplyScalar(invTimeHorizonObst);
    const leftCutOff = __temp1;
    Vec2.subtract(__temp2, obstacle2.point, agent.position);
    __temp2.multiplyScalar(invTimeHorizonObst);
    const rightCutOff = __temp2;
    Vec2.subtract(__temp5, rightCutOff, leftCutOff);
    const cutOffVector = __temp5;

    // 投影当前速度
    Vec2.subtract(__temp6, agent.velocity, leftCutOff);
    const vslc = __temp6;
    const t = obstacle1 === obstacle2 ? 0.5 : Vec2.dot(vslc, cutOffVector) / cutOffVector.lengthSqr();
    const tLeft = Vec2.dot(vslc, leftLegDirection);
    const tRight = Vec2.dot(vslc, rightLegDirection);

    if ((t < 0.0 && tLeft < 0.0) || (obstacle1 === obstacle2 && tLeft < 0.0 && tRight < 0.0)) {
      const unitW = vslc.normalize();
      line.direction.reset(unitW.y, -unitW.x);
      line.point.set(unitW).multiply(radius * invTimeHorizonObst).add(leftCutOff);
      orcaLines.push(line);
      return;
    } else if (t > 1.0 && tRight < 0.0) {
      Vec2.subtract(__temp6, agent.velocity, rightCutOff);
      const vsrc = __temp6;
      const unitW = vsrc.normalize();
      line.direction.reset(unitW.y, -unitW.x);
      line.point.set(unitW).multiply(radius * invTimeHorizonObst).add(rightCutOff);
      orcaLines.push(line);
      return;
    }

    // 投影到最近的边
    let distSqCutoff: number;
    if (t < 0.0 || t > 1.0 || obstacle1 === obstacle2) {
      distSqCutoff = Number.MAX_VALUE;
    } else {
      Vec2.multiplyScalar(__temp5, cutOffVector, t);
      __temp5.add(leftCutOff);
      Vec2.subtract(__temp5, agent.velocity, __temp5);
      distSqCutoff = __temp5.lengthSqr();
    }

    let distSqLeft: number;
    if (tLeft < 0.0) {
      distSqLeft = Number.MAX_VALUE;
    } else {
      Vec2.multiplyScalar(__temp5, leftLegDirection, tLeft);
      __temp5.add(leftCutOff);
      Vec2.subtract(__temp5, agent.velocity, __temp5);
      distSqLeft = __temp5.lengthSqr();
    }

    let distSqRight: number;
    if (tRight < 0.0) {
      distSqRight = Number.MAX_VALUE;
    } else {
      Vec2.multiplyScalar(__temp5, rightLegDirection, tRight);
      __temp5.add(rightCutOff);
      Vec2.subtract(__temp5, agent.velocity, __temp5);
      distSqRight = __temp5.lengthSqr();
    }

    if (distSqCutoff <= distSqLeft && distSqCutoff <= distSqRight) {
      line.direction.set(obstacle1.direction).negate();
      line.point.reset(-line.direction.y, line.direction.x).multiply(radius * invTimeHorizonObst).add(leftCutOff);
      orcaLines.push(line);
      return;
    }

    if (distSqLeft <= distSqRight) {
      if (isLeftLegForeign) return;
      line.direction.set(leftLegDirection);
      line.point.reset(-line.direction.y, line.direction.x).multiply(radius * invTimeHorizonObst).add(leftCutOff);
      orcaLines.push(line);
      return;
    }

    if (isRightLegForeign) return;
    line.direction.set(rightLegDirection).negate();
    line.point.reset(-line.direction.y, line.direction.x).multiply(radius * invTimeHorizonObst).add(rightCutOff);
    orcaLines.push(line);
  }
}
