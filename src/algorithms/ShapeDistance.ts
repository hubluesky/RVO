import { IVec2Like, Vec2 } from '../../packages/core/src/primitives/Vector2';
import { RVOMath } from '../RVOMath';
import { IShape, ShapeType } from '../shapes/IShape';
import { CircleShape } from '../shapes/Circle';
import { OBBShape } from '../shapes/OBB';
import { Capsule2DShape } from '../shapes/Capsule2D';

/**
 * 模块级预分配临时变量（零GC）
 *
 * 命名规则：
 * - __verticesX: OBB顶点数组
 * - __pN: 临时点
 * - __diff: 临时差向量
 */
const __verticesA = new Float32Array(8);
const __verticesB = new Float32Array(8);
const __p1 = new Vec2();
const __p2 = new Vec2();
const __p3 = new Vec2();
const __p4 = new Vec2();
const __diff = new Vec2();

/**
 * 形状距离计算模块
 *
 * 单一职责：计算任意两个形状之间的最小距离。
 * 支持3种形状（Circle, OBB, Capsule2D）的全部9种组合。
 *
 * 设计原则：
 * - 数学精确：使用SAT、线段-线段距离等精确算法
 * - 零GC：所有临时变量使用模块级预分配
 * - 高性能：内联热路径，避免不必要的函数调用
 *
 * 参考：
 * - Real-Time Collision Detection (Christer Ericson)
 * - Unity/Unreal碰撞检测实现
 */
export class ShapeDistance {

  /**
   * 计算两个形状之间的最小距离平方
   *
   * @returns 距离平方。负值表示相交（绝对值为穿透深度平方）
   */
  static distanceSq(
    shapeA: IShape, posA: IVec2Like, rotA: number,
    shapeB: IShape, posB: IVec2Like, rotB: number
  ): number {
    // 使用位运算快速生成形状组合键
    const key = (shapeA.type << 4) | shapeB.type;

    switch (key) {
      // ========== Circle组合 ==========
      case (ShapeType.Circle << 4) | ShapeType.Circle:
        return this.circleCircleDistSq(
          shapeA as CircleShape, posA,
          shapeB as CircleShape, posB
        );

      case (ShapeType.Circle << 4) | ShapeType.OBB:
        return this.circleOBBDistSq(
          shapeA as CircleShape, posA,
          shapeB as OBBShape, posB, rotB
        );

      case (ShapeType.OBB << 4) | ShapeType.Circle:
        return this.circleOBBDistSq(
          shapeB as CircleShape, posB,
          shapeA as OBBShape, posA, rotA
        );

      case (ShapeType.Circle << 4) | ShapeType.Capsule2D:
        return this.circleCapsuleDistSq(
          shapeA as CircleShape, posA,
          shapeB as Capsule2DShape, posB, rotB
        );

      case (ShapeType.Capsule2D << 4) | ShapeType.Circle:
        return this.circleCapsuleDistSq(
          shapeB as CircleShape, posB,
          shapeA as Capsule2DShape, posA, rotA
        );

      // ========== OBB组合 ==========
      case (ShapeType.OBB << 4) | ShapeType.OBB:
        return this.obbOBBDistSq(
          shapeA as OBBShape, posA, rotA,
          shapeB as OBBShape, posB, rotB
        );

      case (ShapeType.OBB << 4) | ShapeType.Capsule2D:
        return this.obbCapsuleDistSq(
          shapeA as OBBShape, posA, rotA,
          shapeB as Capsule2DShape, posB, rotB
        );

      case (ShapeType.Capsule2D << 4) | ShapeType.OBB:
        return this.obbCapsuleDistSq(
          shapeB as OBBShape, posB, rotB,
          shapeA as Capsule2DShape, posA, rotA
        );

      // ========== Capsule组合 ==========
      case (ShapeType.Capsule2D << 4) | ShapeType.Capsule2D:
        return this.capsuleCapsuleDistSq(
          shapeA as Capsule2DShape, posA, rotA,
          shapeB as Capsule2DShape, posB, rotB
        );

      // ========== 回退：包围圆 ==========
      default:
        return this.boundingCircleDistSq(shapeA, posA, shapeB, posB);
    }
  }

  /**
   * 计算两个形状之间的最小距离
   *
   * @returns 距离。负值表示相交（绝对值为穿透深度）
   */
  static distance(
    shapeA: IShape, posA: IVec2Like, rotA: number,
    shapeB: IShape, posB: IVec2Like, rotB: number
  ): number {
    const distSq = this.distanceSq(shapeA, posA, rotA, shapeB, posB, rotB);
    if (distSq < 0) {
      return -Math.sqrt(-distSq);
    }
    return Math.sqrt(distSq);
  }

  /**
   * 快速碰撞检测（仅返回是否相交）
   */
  static intersects(
    shapeA: IShape, posA: IVec2Like, rotA: number,
    shapeB: IShape, posB: IVec2Like, rotB: number
  ): boolean {
    return this.distanceSq(shapeA, posA, rotA, shapeB, posB, rotB) < 0;
  }

  // ==================== Circle相关 ====================

  /**
   * 圆-圆距离平方
   *
   * 数学：distSq = |c2-c1|² - (r1+r2)²
   */
  private static circleCircleDistSq(
    circleA: CircleShape, posA: IVec2Like,
    circleB: CircleShape, posB: IVec2Like
  ): number {
    const dx = posB.x - posA.x;
    const dy = posB.y - posA.y;
    const centerDistSq = dx * dx + dy * dy;
    const combinedRadius = circleA.radius + circleB.radius;
    return centerDistSq - combinedRadius * combinedRadius;
  }

  /**
   * 圆-OBB距离平方
   *
   * 算法：
   * 1. 将圆心转换到OBB本地坐标系
   * 2. 将圆心钳制到OBB范围内得到最近点
   * 3. 计算圆心到最近点的距离减去圆半径
   */
  private static circleOBBDistSq(
    circle: CircleShape, circlePos: IVec2Like,
    obb: OBBShape, obbPos: IVec2Like, obbRot: number
  ): number {
    // 将圆心转换到OBB本地坐标系
    const cos = Math.cos(-obbRot);
    const sin = Math.sin(-obbRot);

    const dx = circlePos.x - obbPos.x;
    const dy = circlePos.y - obbPos.y;

    const localX = dx * cos - dy * sin;
    const localY = dx * sin + dy * cos;

    // 钳制到OBB范围
    const clampedX = Math.max(-obb.halfWidth, Math.min(obb.halfWidth, localX));
    const clampedY = Math.max(-obb.halfHeight, Math.min(obb.halfHeight, localY));

    // 圆心到最近点的距离
    const distX = localX - clampedX;
    const distY = localY - clampedY;
    const distSq = distX * distX + distY * distY;

    return distSq - circle.radius * circle.radius;
  }

  /**
   * 圆-胶囊体距离平方
   *
   * 算法：计算圆心到胶囊轴线的距离，减去两者半径之和
   */
  private static circleCapsuleDistSq(
    circle: CircleShape, circlePos: IVec2Like,
    capsule: Capsule2DShape, capsulePos: IVec2Like, capsuleRot: number
  ): number {
    // 获取胶囊体端点
    capsule.getEndpointsTo(capsulePos, capsuleRot, __p1, __p2);

    // 计算圆心到胶囊轴线段的最短距离
    const distSq = RVOMath.distSqPointLineSegment(__p1, __p2, circlePos);

    const combinedRadius = circle.radius + capsule.radius;
    return distSq - combinedRadius * combinedRadius;
  }

  // ==================== OBB相关 ====================

  /**
   * OBB-OBB距离平方
   *
   * 完整算法（SAT + 边-边距离）：
   * 1. 使用SAT检测是否碰撞
   * 2. 如果碰撞，返回负的穿透深度平方
   * 3. 如果不碰撞，计算精确的分离距离
   *
   * 参考：Real-Time Collision Detection, Chapter 4.4
   */
  private static obbOBBDistSq(
    obbA: OBBShape, posA: IVec2Like, rotA: number,
    obbB: OBBShape, posB: IVec2Like, rotB: number
  ): number {
    // 预计算三角函数（只计算一次）
    const cosA = Math.cos(rotA), sinA = Math.sin(rotA);
    const cosB = Math.cos(rotB), sinB = Math.sin(rotB);

    // OBB的轴（单位向量）
    const axA1x = cosA, axA1y = sinA;   // A的X轴
    const axA2x = -sinA, axA2y = cosA;  // A的Y轴
    const axB1x = cosB, axB1y = sinB;   // B的X轴
    const axB2x = -sinB, axB2y = cosB;  // B的Y轴

    // 中心距离向量
    const dx = posB.x - posA.x;
    const dy = posB.y - posA.y;

    let minPenetration = Infinity;
    let hasGap = false;

    // ========== SAT检测4个分离轴 ==========

    // 轴A1（A的X轴）
    {
      const projDist = Math.abs(dx * axA1x + dy * axA1y);
      const projA = obbA.halfWidth;
      const projB = Math.abs(obbB.halfWidth * (axB1x * axA1x + axB1y * axA1y)) +
                    Math.abs(obbB.halfHeight * (axB2x * axA1x + axB2y * axA1y));
      const gap = projDist - projA - projB;
      if (gap > 0) {
        hasGap = true;
      } else if (-gap < minPenetration) {
        minPenetration = -gap;
      }
    }

    // 轴A2（A的Y轴）
    {
      const projDist = Math.abs(dx * axA2x + dy * axA2y);
      const projA = obbA.halfHeight;
      const projB = Math.abs(obbB.halfWidth * (axB1x * axA2x + axB1y * axA2y)) +
                    Math.abs(obbB.halfHeight * (axB2x * axA2x + axB2y * axA2y));
      const gap = projDist - projA - projB;
      if (gap > 0) {
        hasGap = true;
      } else if (-gap < minPenetration) {
        minPenetration = -gap;
      }
    }

    // 轴B1（B的X轴）
    {
      const projDist = Math.abs(dx * axB1x + dy * axB1y);
      const projA = Math.abs(obbA.halfWidth * (axA1x * axB1x + axA1y * axB1y)) +
                    Math.abs(obbA.halfHeight * (axA2x * axB1x + axA2y * axB1y));
      const projB = obbB.halfWidth;
      const gap = projDist - projA - projB;
      if (gap > 0) {
        hasGap = true;
      } else if (-gap < minPenetration) {
        minPenetration = -gap;
      }
    }

    // 轴B2（B的Y轴）
    {
      const projDist = Math.abs(dx * axB2x + dy * axB2y);
      const projA = Math.abs(obbA.halfWidth * (axA1x * axB2x + axA1y * axB2y)) +
                    Math.abs(obbA.halfHeight * (axA2x * axB2x + axA2y * axB2y));
      const projB = obbB.halfHeight;
      const gap = projDist - projA - projB;
      if (gap > 0) {
        hasGap = true;
      } else if (-gap < minPenetration) {
        minPenetration = -gap;
      }
    }

    // ========== 根据SAT结果处理 ==========
    if (!hasGap) {
      // 碰撞：返回负的穿透深度平方
      return -(minPenetration * minPenetration);
    }

    // 不碰撞：计算精确的分离距离
    return this.obbOBBSeparationDistSq(obbA, posA, rotA, obbB, posB, rotB);
  }

  /**
   * 计算两个不碰撞OBB之间的最小分离距离平方
   *
   * 算法：
   * 1. 计算A的每个顶点到B的距离
   * 2. 计算B的每个顶点到A的距离
   * 3. 计算每对边之间的距离
   * 4. 返回最小值
   */
  private static obbOBBSeparationDistSq(
    obbA: OBBShape, posA: IVec2Like, rotA: number,
    obbB: OBBShape, posB: IVec2Like, rotB: number
  ): number {
    // 获取两个OBB的顶点（使用预分配数组）
    obbA.getVerticesTo(posA, rotA, __verticesA);
    obbB.getVerticesTo(posB, rotB, __verticesB);

    let minDistSq = Infinity;

    // 计算A的每个顶点到B的距离
    for (let i = 0; i < 4; i++) {
      __p1.x = __verticesA[i * 2];
      __p1.y = __verticesA[i * 2 + 1];
      const distSq = this.pointToOBBDistSq(__p1, obbB, posB, rotB);
      if (distSq < minDistSq) minDistSq = distSq;
    }

    // 计算B的每个顶点到A的距离
    for (let i = 0; i < 4; i++) {
      __p1.x = __verticesB[i * 2];
      __p1.y = __verticesB[i * 2 + 1];
      const distSq = this.pointToOBBDistSq(__p1, obbA, posA, rotA);
      if (distSq < minDistSq) minDistSq = distSq;
    }

    // 计算边-边距离（4x4 = 16对）
    for (let i = 0; i < 4; i++) {
      const a1x = __verticesA[i * 2];
      const a1y = __verticesA[i * 2 + 1];
      const a2x = __verticesA[((i + 1) % 4) * 2];
      const a2y = __verticesA[((i + 1) % 4) * 2 + 1];

      for (let j = 0; j < 4; j++) {
        const b1x = __verticesB[j * 2];
        const b1y = __verticesB[j * 2 + 1];
        const b2x = __verticesB[((j + 1) % 4) * 2];
        const b2y = __verticesB[((j + 1) % 4) * 2 + 1];

        __p1.x = a1x; __p1.y = a1y;
        __p2.x = a2x; __p2.y = a2y;
        __p3.x = b1x; __p3.y = b1y;
        __p4.x = b2x; __p4.y = b2y;

        const edgeDistSq = this.segmentSegmentDistSq(__p1, __p2, __p3, __p4);
        if (edgeDistSq < minDistSq) minDistSq = edgeDistSq;
      }
    }

    return minDistSq;
  }

  /**
   * OBB-胶囊体距离平方
   *
   * 精确算法（替代采样）：
   * 1. 计算胶囊体端点到OBB的距离
   * 2. 计算胶囊体轴线到OBB每条边的距离
   * 3. 取最小值，减去胶囊体半径
   */
  private static obbCapsuleDistSq(
    obb: OBBShape, obbPos: IVec2Like, obbRot: number,
    capsule: Capsule2DShape, capsulePos: IVec2Like, capsuleRot: number
  ): number {
    // 获取胶囊体端点
    capsule.getEndpointsTo(capsulePos, capsuleRot, __p1, __p2);

    // ========== Phase 1: 端点到OBB的距离 ==========
    let minDistSq = Math.min(
      this.pointToOBBDistSq(__p1, obb, obbPos, obbRot),
      this.pointToOBBDistSq(__p2, obb, obbPos, obbRot)
    );

    // ========== Phase 2: 胶囊轴线到OBB各边的距离 ==========
    // 获取OBB的4个顶点
    obb.getVerticesTo(obbPos, obbRot, __verticesA);

    for (let i = 0; i < 4; i++) {
      __p3.x = __verticesA[i * 2];
      __p3.y = __verticesA[i * 2 + 1];
      __p4.x = __verticesA[((i + 1) % 4) * 2];
      __p4.y = __verticesA[((i + 1) % 4) * 2 + 1];

      // 线段-线段精确距离
      const edgeDistSq = this.segmentSegmentDistSq(__p1, __p2, __p3, __p4);
      if (edgeDistSq < minDistSq) minDistSq = edgeDistSq;
    }

    // ========== Phase 3: 应用胶囊体半径 ==========
    const dist = Math.sqrt(minDistSq);
    const actualDist = dist - capsule.radius;

    if (actualDist < 0) {
      return -(actualDist * actualDist); // 相交
    }
    return actualDist * actualDist; // 分离
  }

  // ==================== Capsule相关 ====================

  /**
   * 胶囊体-胶囊体距离平方
   *
   * 算法：计算两条轴线之间的距离，减去两者半径之和
   */
  private static capsuleCapsuleDistSq(
    capsuleA: Capsule2DShape, posA: IVec2Like, rotA: number,
    capsuleB: Capsule2DShape, posB: IVec2Like, rotB: number
  ): number {
    // 获取两个胶囊体的端点
    capsuleA.getEndpointsTo(posA, rotA, __p1, __p2);
    capsuleB.getEndpointsTo(posB, rotB, __p3, __p4);

    // 计算两条线段之间的最短距离
    const segDistSq = this.segmentSegmentDistSq(__p1, __p2, __p3, __p4);

    const combinedRadius = capsuleA.radius + capsuleB.radius;
    return segDistSq - combinedRadius * combinedRadius;
  }

  // ==================== 辅助方法 ====================

  /**
   * 点到OBB的最短距离平方
   */
  private static pointToOBBDistSq(
    point: IVec2Like,
    obb: OBBShape, obbPos: IVec2Like, obbRot: number
  ): number {
    // 将点转换到OBB本地坐标系
    const cos = Math.cos(-obbRot);
    const sin = Math.sin(-obbRot);

    const dx = point.x - obbPos.x;
    const dy = point.y - obbPos.y;

    const localX = dx * cos - dy * sin;
    const localY = dx * sin + dy * cos;

    // 钳制到OBB范围
    const clampedX = Math.max(-obb.halfWidth, Math.min(obb.halfWidth, localX));
    const clampedY = Math.max(-obb.halfHeight, Math.min(obb.halfHeight, localY));

    // 计算距离
    const distX = localX - clampedX;
    const distY = localY - clampedY;

    return distX * distX + distY * distY;
  }

  /**
   * 两条线段之间的最短距离平方
   *
   * 参考：Real-Time Collision Detection, Christer Ericson, Chapter 5.1.9
   */
  private static segmentSegmentDistSq(
    p1: Vec2, q1: Vec2,
    p2: Vec2, q2: Vec2
  ): number {
    Vec2.subtract(__diff, q1, p1);
    const d1x = __diff.x, d1y = __diff.y;

    Vec2.subtract(__diff, q2, p2);
    const d2x = __diff.x, d2y = __diff.y;

    Vec2.subtract(__diff, p1, p2);
    const rx = __diff.x, ry = __diff.y;

    const a = d1x * d1x + d1y * d1y;
    const e = d2x * d2x + d2y * d2y;
    const f = d2x * rx + d2y * ry;

    let s: number, t: number;

    if (a <= RVOMath.RVO_EPSILON && e <= RVOMath.RVO_EPSILON) {
      // 两条线段都退化为点
      s = t = 0.0;
    } else if (a <= RVOMath.RVO_EPSILON) {
      // 第一条线段退化为点
      s = 0.0;
      t = Math.max(0.0, Math.min(1.0, f / e));
    } else {
      const c = d1x * rx + d1y * ry;
      if (e <= RVOMath.RVO_EPSILON) {
        // 第二条线段退化为点
        t = 0.0;
        s = Math.max(0.0, Math.min(1.0, -c / a));
      } else {
        const b = d1x * d2x + d1y * d2y;
        const denom = a * e - b * b;

        if (denom !== 0.0) {
          s = Math.max(0.0, Math.min(1.0, (b * f - c * e) / denom));
        } else {
          s = 0.0;
        }

        t = (b * s + f) / e;

        if (t < 0.0) {
          t = 0.0;
          s = Math.max(0.0, Math.min(1.0, -c / a));
        } else if (t > 1.0) {
          t = 1.0;
          s = Math.max(0.0, Math.min(1.0, (b - c) / a));
        }
      }
    }

    // 计算最近点
    const c1x = p1.x + s * d1x;
    const c1y = p1.y + s * d1y;
    const c2x = p2.x + t * d2x;
    const c2y = p2.y + t * d2y;

    const diffX = c1x - c2x;
    const diffY = c1y - c2y;

    return diffX * diffX + diffY * diffY;
  }

  /**
   * 包围圆距离平方（回退方案）
   */
  private static boundingCircleDistSq(
    shapeA: IShape, posA: IVec2Like,
    shapeB: IShape, posB: IVec2Like
  ): number {
    const radiusA = shapeA.getBoundingRadius();
    const radiusB = shapeB.getBoundingRadius();
    const combinedRadius = radiusA + radiusB;

    const dx = posB.x - posA.x;
    const dy = posB.y - posA.y;
    const centerDistSq = dx * dx + dy * dy;

    return centerDistSq - combinedRadius * combinedRadius;
  }
}
