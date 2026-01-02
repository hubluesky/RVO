import { IVec2Like, Vec2 } from '../../../packages/core/src/primitives/Vector2';
import { RVOMath } from '../../RVOMath';
import { IShape, ShapeType } from '../../shapes/IShape';
import { CircleShape } from '../../shapes/Circle';
import { OBBShape } from '../../shapes/OBB';
import { Capsule2DShape } from '../../shapes/Capsule2D';

// 模块级临时变量
const __p1 = new Vec2();
const __p2 = new Vec2();
const __p3 = new Vec2();
const __p4 = new Vec2();
const __diff = new Vec2();

/**
 * 形状碰撞检测矩阵
 *
 * 提供9种形状组合的碰撞检测和距离计算。
 * 所有方法都是静态的，使用模块级临时变量实现零GC。
 */
export class ShapeCollisionMatrix {

  /**
   * 计算两个形状之间的最小距离平方
   *
   * @returns 最小距离平方，负值表示相交
   */
  static distanceSq(
    shapeA: IShape, posA: IVec2Like, rotA: number,
    shapeB: IShape, posB: IVec2Like, rotB: number
  ): number {
    const key = (shapeA.type << 4) | shapeB.type;

    switch (key) {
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

      case (ShapeType.Capsule2D << 4) | ShapeType.Capsule2D:
        return this.capsuleCapsuleDistSq(
          shapeA as Capsule2DShape, posA, rotA,
          shapeB as Capsule2DShape, posB, rotB
        );

      default:
        // 回退：使用包围圆
        const radiusA = shapeA.getBoundingRadius();
        const radiusB = shapeB.getBoundingRadius();
        const combinedRadius = radiusA + radiusB;
        const centerDistSq = Vec2.squaredDistance(posA, posB);
        return centerDistSq - combinedRadius * combinedRadius;
    }
  }

  /**
   * 圆-圆距离平方
   */
  private static circleCircleDistSq(
    circleA: CircleShape, posA: IVec2Like,
    circleB: CircleShape, posB: IVec2Like
  ): number {
    const combinedRadius = circleA.radius + circleB.radius;
    const centerDistSq = Vec2.squaredDistance(posA, posB);
    return centerDistSq - combinedRadius * combinedRadius;
  }

  /**
   * 圆-OBB距离平方
   */
  private static circleOBBDistSq(
    circle: CircleShape, circlePos: IVec2Like,
    obb: OBBShape, obbPos: IVec2Like, obbRot: number
  ): number {
    // 将圆心转换到OBB的本地坐标系
    const cos = Math.cos(-obbRot);
    const sin = Math.sin(-obbRot);

    const dx = circlePos.x - obbPos.x;
    const dy = circlePos.y - obbPos.y;

    const localX = dx * cos - dy * sin;
    const localY = dx * sin + dy * cos;

    // 计算到OBB的最近点
    const clampedX = Math.max(-obb.halfWidth, Math.min(obb.halfWidth, localX));
    const clampedY = Math.max(-obb.halfHeight, Math.min(obb.halfHeight, localY));

    const distX = localX - clampedX;
    const distY = localY - clampedY;
    const distSq = distX * distX + distY * distY;

    return distSq - circle.radius * circle.radius;
  }

  /**
   * 圆-胶囊体距离平方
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

  /**
   * 计算点到OBB的最短距离平方
   */
  private static pointToOBBDistSq(
    point: IVec2Like,
    obb: OBBShape, obbPos: IVec2Like, obbRot: number
  ): number {
    // 将点转换到OBB的本地坐标系
    const cos = Math.cos(-obbRot);
    const sin = Math.sin(-obbRot);

    const dx = point.x - obbPos.x;
    const dy = point.y - obbPos.y;

    const localX = dx * cos - dy * sin;
    const localY = dx * sin + dy * cos;

    // 计算到OBB的最近点
    const clampedX = Math.max(-obb.halfWidth, Math.min(obb.halfWidth, localX));
    const clampedY = Math.max(-obb.halfHeight, Math.min(obb.halfHeight, localY));

    const distX = localX - clampedX;
    const distY = localY - clampedY;

    return distX * distX + distY * distY;
  }

  /**
   * 计算线段到OBB的最短距离平方
   */
  private static segmentToOBBDistSq(
    p1: IVec2Like, p2: IVec2Like,
    obb: OBBShape, obbPos: IVec2Like, obbRot: number
  ): number {
    // 采样线段上的多个点，找最小距离
    // 对于RVO场景，这种近似足够精确
    const samples = 5;
    let minDistSq = Infinity;

    for (let i = 0; i <= samples; i++) {
      const t = i / samples;
      __diff.x = p1.x + t * (p2.x - p1.x);
      __diff.y = p1.y + t * (p2.y - p1.y);

      const distSq = this.pointToOBBDistSq(__diff, obb, obbPos, obbRot);
      if (distSq < minDistSq) {
        minDistSq = distSq;
      }
    }

    return minDistSq;
  }

  /**
   * OBB-OBB距离平方
   * 使用边对边的最短距离计算
   */
  private static obbOBBDistSq(
    obbA: OBBShape, posA: IVec2Like, rotA: number,
    obbB: OBBShape, posB: IVec2Like, rotB: number
  ): number {
    // 获取OBB A的4个顶点
    const verticesA = new Float32Array(8);
    obbA.getVerticesTo(posA, rotA, verticesA);

    // 获取OBB B的4个顶点
    const verticesB = new Float32Array(8);
    obbB.getVerticesTo(posB, rotB, verticesB);

    let minDistSq = Infinity;

    // 计算A的每个顶点到B的距离
    for (let i = 0; i < 4; i++) {
      __p1.x = verticesA[i * 2];
      __p1.y = verticesA[i * 2 + 1];
      const distSq = this.pointToOBBDistSq(__p1, obbB, posB, rotB);
      if (distSq < minDistSq) minDistSq = distSq;
    }

    // 计算B的每个顶点到A的距离
    for (let i = 0; i < 4; i++) {
      __p1.x = verticesB[i * 2];
      __p1.y = verticesB[i * 2 + 1];
      const distSq = this.pointToOBBDistSq(__p1, obbA, posA, rotA);
      if (distSq < minDistSq) minDistSq = distSq;
    }

    // 如果最小距离为0，检查是否相交
    if (minDistSq < RVOMath.RVO_EPSILON) {
      return -1; // 相交，返回负值
    }

    return minDistSq;
  }

  /**
   * OBB-胶囊体距离平方
   * 计算胶囊轴线段到OBB的最短距离，减去胶囊半径
   */
  private static obbCapsuleDistSq(
    obb: OBBShape, obbPos: IVec2Like, obbRot: number,
    capsule: Capsule2DShape, capsulePos: IVec2Like, capsuleRot: number
  ): number {
    // 获取胶囊体的端点
    capsule.getEndpointsTo(capsulePos, capsuleRot, __p1, __p2);

    // 计算线段到OBB的最短距离
    const segDistSq = this.segmentToOBBDistSq(__p1, __p2, obb, obbPos, obbRot);

    // 距离平方减去胶囊半径的平方
    const segDist = Math.sqrt(segDistSq);
    const actualDist = segDist - capsule.radius;

    if (actualDist < 0) {
      return -1; // 相交
    }
    return actualDist * actualDist;
  }

  /**
   * 胶囊体-胶囊体距离平方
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

  /**
   * 两条线段之间的最短距离平方
   * 参考：Real-Time Collision Detection, Christer Ericson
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

    const dx = c1x - c2x;
    const dy = c1y - c2y;

    return dx * dx + dy * dy;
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
}
