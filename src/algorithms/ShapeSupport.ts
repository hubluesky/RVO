import { IVec2Like, Vec2 } from '../../packages/core/src/primitives/Vector2';
import { RVOMath } from '../RVOMath';
import { IShape, ShapeType } from '../shapes/IShape';
import { CircleShape } from '../shapes/Circle';
import { OBBShape } from '../shapes/OBB';
import { Capsule2DShape } from '../shapes/Capsule2D';

/**
 * 模块级临时变量（零GC）
 */
const __axisX = new Vec2();
const __axisY = new Vec2();
const __capsuleAxis = new Vec2();
const __relPos = new Vec2();
const __mtvDir = new Vec2();
const __p1 = new Vec2();
const __p2 = new Vec2();

/**
 * MTV（最小平移向量）结果
 * 用于精确的碰撞分离
 */
export interface MTVResult {
  /** 是否碰撞 */
  colliding: boolean;
  /** 穿透深度（仅当colliding=true时有效） */
  penetration: number;
  /** MTV方向（单位向量，从A指向B的分离方向） */
  directionX: number;
  directionY: number;
  /** 分离距离（当不碰撞时，为正值表示距离） */
  distance: number;
}

/**
 * 形状支撑函数模块
 *
 * 单一职责：提供支撑函数（Support Function）和ORCA相关的辅助计算。
 *
 * 核心概念：
 * - 支撑函数（Support Function）：给定方向，返回形状在该方向上的最远距离
 * - 等效半径（Equivalent Radius）：形状沿特定方向的"有效半径"
 * - MTV（Minimum Translation Vector）：最小平移向量
 *
 * 用途：
 * - ORCA算法需要使用等效半径进行速度障碍计算
 * - 碰撞分离需要使用MTV
 *
 * 设计原则：
 * - 零GC：所有临时变量使用模块级预分配
 * - 高性能：针对ORCA热路径优化
 */
export class ShapeSupport {

  /**
   * 计算形状沿指定方向的支撑距离（Support Distance）
   *
   * 这是形状从中心到边界沿该方向的距离。
   * 对于ORCA算法，这就是"等效半径"。
   *
   * @param shape 形状
   * @param rotation 形状的旋转角度（弧度）
   * @param direction 方向向量（必须归一化）
   * @returns 沿该方向的支撑距离
   */
  static getSupportDistance(
    shape: IShape,
    rotation: number,
    direction: IVec2Like
  ): number {
    switch (shape.type) {
      case ShapeType.Circle:
        // 圆形在任何方向的支撑距离都是半径
        return (shape as CircleShape).radius;

      case ShapeType.OBB: {
        const obb = shape as OBBShape;
        const cos = Math.cos(rotation);
        const sin = Math.sin(rotation);

        // OBB的局部坐标轴
        __axisX.x = cos;
        __axisX.y = sin;
        __axisY.x = -sin;
        __axisY.y = cos;

        // 支撑距离 = |halfWidth * dot(dir, axisX)| + |halfHeight * dot(dir, axisY)|
        const dotX = Math.abs(direction.x * __axisX.x + direction.y * __axisX.y);
        const dotY = Math.abs(direction.x * __axisY.x + direction.y * __axisY.y);

        return obb.halfWidth * dotX + obb.halfHeight * dotY;
      }

      case ShapeType.Capsule2D: {
        const capsule = shape as Capsule2DShape;
        const cos = Math.cos(rotation);
        const sin = Math.sin(rotation);

        // 胶囊体的轴线方向（沿局部Y轴）
        __capsuleAxis.x = -sin;
        __capsuleAxis.y = cos;

        // 支撑距离 = |halfLength * dot(dir, axis)| + radius
        const dotAxis = Math.abs(
          direction.x * __capsuleAxis.x + direction.y * __capsuleAxis.y
        );

        return capsule.halfLength * dotAxis + capsule.radius;
      }

      default:
        // 回退到包围圆
        return shape.getBoundingRadius();
    }
  }

  /**
   * 计算两个形状在给定相对位置下的等效半径和
   *
   * 这是ORCA算法需要的关键值：沿着中心连线方向，两个形状的"投影半径"之和。
   *
   * @param shapeA 形状A
   * @param rotA 形状A的旋转
   * @param shapeB 形状B
   * @param rotB 形状B的旋转
   * @param relativePosition 相对位置向量（B.pos - A.pos）
   * @returns 等效半径和
   */
  static getCombinedEquivalentRadius(
    shapeA: IShape, rotA: number,
    shapeB: IShape, rotB: number,
    relativePosition: IVec2Like
  ): number {
    const distSq = relativePosition.x * relativePosition.x +
                   relativePosition.y * relativePosition.y;

    if (distSq < RVOMath.RVO_EPSILON * RVOMath.RVO_EPSILON) {
      // 中心重合，使用包围圆
      return shapeA.getBoundingRadius() + shapeB.getBoundingRadius();
    }

    // 归一化方向
    const invDist = 1.0 / Math.sqrt(distSq);
    const dirX = relativePosition.x * invDist;
    const dirY = relativePosition.y * invDist;

    // A向B的方向
    __relPos.x = dirX;
    __relPos.y = dirY;
    const radiusA = this.getSupportDistance(shapeA, rotA, __relPos);

    // B向A的方向（反向）
    __relPos.x = -dirX;
    __relPos.y = -dirY;
    const radiusB = this.getSupportDistance(shapeB, rotB, __relPos);

    return radiusA + radiusB;
  }

  // ==================== MTV计算 ====================

  /**
   * 缓存的MTV结果（避免每帧创建新对象）
   */
  private static readonly _mtvResult: MTVResult = {
    colliding: false,
    penetration: 0,
    directionX: 0,
    directionY: 0,
    distance: 0
  };

  /**
   * 计算两个形状之间的MTV（最小平移向量）
   *
   * 数学原理：
   * - 对于凸多边形，使用SAT（分离轴定理）
   * - MTV = (penetration, direction)，其中direction是最小穿透轴的法线
   * - 按MTV方向移动penetration距离可以分离两个形状
   *
   * @returns MTV结果，包含碰撞状态、穿透深度和分离方向
   */
  static computeMTV(
    shapeA: IShape, posA: IVec2Like, rotA: number,
    shapeB: IShape, posB: IVec2Like, rotB: number
  ): MTVResult {
    const result = this._mtvResult;
    result.colliding = false;
    result.penetration = 0;
    result.directionX = 0;
    result.directionY = 0;
    result.distance = 0;

    const key = (shapeA.type << 4) | shapeB.type;

    switch (key) {
      case (ShapeType.Circle << 4) | ShapeType.Circle:
        this.circleCircleMTV(
          shapeA as CircleShape, posA,
          shapeB as CircleShape, posB,
          result
        );
        break;

      case (ShapeType.OBB << 4) | ShapeType.OBB:
        this.obbOBBMTV(
          shapeA as OBBShape, posA, rotA,
          shapeB as OBBShape, posB, rotB,
          result
        );
        break;

      case (ShapeType.Circle << 4) | ShapeType.OBB:
        this.circleOBBMTV(
          shapeA as CircleShape, posA,
          shapeB as OBBShape, posB, rotB,
          result, false
        );
        break;

      case (ShapeType.OBB << 4) | ShapeType.Circle:
        this.circleOBBMTV(
          shapeB as CircleShape, posB,
          shapeA as OBBShape, posA, rotA,
          result, true
        );
        break;

      case (ShapeType.Circle << 4) | ShapeType.Capsule2D:
        this.circleCapsuleMTV(
          shapeA as CircleShape, posA,
          shapeB as Capsule2DShape, posB, rotB,
          result, false
        );
        break;

      case (ShapeType.Capsule2D << 4) | ShapeType.Circle:
        this.circleCapsuleMTV(
          shapeB as CircleShape, posB,
          shapeA as Capsule2DShape, posA, rotA,
          result, true
        );
        break;

      default:
        // 回退：使用包围圆
        this.boundingCircleMTV(shapeA, posA, shapeB, posB, result);
    }

    return result;
  }

  /**
   * 圆-圆 MTV计算
   */
  private static circleCircleMTV(
    circleA: CircleShape, posA: IVec2Like,
    circleB: CircleShape, posB: IVec2Like,
    result: MTVResult
  ): void {
    const dx = posB.x - posA.x;
    const dy = posB.y - posA.y;
    const distSq = dx * dx + dy * dy;
    const combinedRadius = circleA.radius + circleB.radius;

    if (distSq < combinedRadius * combinedRadius) {
      // 碰撞
      const dist = Math.sqrt(distSq);
      result.colliding = true;
      result.penetration = combinedRadius - dist;

      if (dist > RVOMath.RVO_EPSILON) {
        result.directionX = dx / dist;
        result.directionY = dy / dist;
      } else {
        // 中心重合，使用默认方向
        result.directionX = 1;
        result.directionY = 0;
      }
      result.distance = 0;
    } else {
      // 不碰撞
      result.colliding = false;
      result.distance = Math.sqrt(distSq) - combinedRadius;
      if (distSq > RVOMath.RVO_EPSILON) {
        const dist = Math.sqrt(distSq);
        result.directionX = dx / dist;
        result.directionY = dy / dist;
      }
    }
  }

  /**
   * OBB-OBB MTV计算（SAT算法）
   */
  private static obbOBBMTV(
    obbA: OBBShape, posA: IVec2Like, rotA: number,
    obbB: OBBShape, posB: IVec2Like, rotB: number,
    result: MTVResult
  ): void {
    const cosA = Math.cos(rotA), sinA = Math.sin(rotA);
    const cosB = Math.cos(rotB), sinB = Math.sin(rotB);

    // OBB的轴
    const axA1x = cosA, axA1y = sinA;
    const axA2x = -sinA, axA2y = cosA;
    const axB1x = cosB, axB1y = sinB;
    const axB2x = -sinB, axB2y = cosB;

    // 中心距离向量
    const dx = posB.x - posA.x;
    const dy = posB.y - posA.y;

    let minOverlap = Infinity;
    let mtvAxisX = 0, mtvAxisY = 0;
    let hasGap = false;
    let minGap = Infinity;
    let gapAxisX = 0, gapAxisY = 0;

    // 检测4个分离轴
    const axes = [
      { x: axA1x, y: axA1y, projA: obbA.halfWidth },
      { x: axA2x, y: axA2y, projA: obbA.halfHeight },
      { x: axB1x, y: axB1y, projB: obbB.halfWidth },
      { x: axB2x, y: axB2y, projB: obbB.halfHeight }
    ];

    for (let i = 0; i < 4; i++) {
      const ax = axes[i].x;
      const ay = axes[i].y;

      const projDist = dx * ax + dy * ay;
      const absProjDist = Math.abs(projDist);

      let projA: number;
      if (i < 2) {
        projA = (axes[i] as any).projA;
      } else {
        projA = Math.abs(obbA.halfWidth * (axA1x * ax + axA1y * ay)) +
                Math.abs(obbA.halfHeight * (axA2x * ax + axA2y * ay));
      }

      let projB: number;
      if (i >= 2) {
        projB = (axes[i] as any).projB;
      } else {
        projB = Math.abs(obbB.halfWidth * (axB1x * ax + axB1y * ay)) +
                Math.abs(obbB.halfHeight * (axB2x * ax + axB2y * ay));
      }

      const gap = absProjDist - projA - projB;

      if (gap > 0) {
        hasGap = true;
        if (gap < minGap) {
          minGap = gap;
          if (projDist >= 0) {
            gapAxisX = ax;
            gapAxisY = ay;
          } else {
            gapAxisX = -ax;
            gapAxisY = -ay;
          }
        }
      } else {
        const overlap = -gap;
        if (overlap < minOverlap) {
          minOverlap = overlap;
          if (projDist >= 0) {
            mtvAxisX = ax;
            mtvAxisY = ay;
          } else {
            mtvAxisX = -ax;
            mtvAxisY = -ay;
          }
        }
      }
    }

    if (hasGap) {
      result.colliding = false;
      result.distance = minGap;
      result.directionX = gapAxisX;
      result.directionY = gapAxisY;
    } else {
      result.colliding = true;
      result.penetration = minOverlap;
      result.directionX = mtvAxisX;
      result.directionY = mtvAxisY;
      result.distance = 0;
    }
  }

  /**
   * 圆-OBB MTV计算
   */
  private static circleOBBMTV(
    circle: CircleShape, circlePos: IVec2Like,
    obb: OBBShape, obbPos: IVec2Like, obbRot: number,
    result: MTVResult,
    swapped: boolean
  ): void {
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

    const distX = localX - clampedX;
    const distY = localY - clampedY;
    const distSq = distX * distX + distY * distY;

    if (distSq < circle.radius * circle.radius) {
      // 碰撞
      result.colliding = true;
      const dist = Math.sqrt(distSq);
      result.penetration = circle.radius - dist;

      let localDirX: number, localDirY: number;
      if (dist > RVOMath.RVO_EPSILON) {
        localDirX = distX / dist;
        localDirY = distY / dist;
      } else {
        // 圆心在OBB内部
        localDirX = localX >= 0 ? 1 : -1;
        localDirY = 0;
        result.penetration = circle.radius + Math.min(
          obb.halfWidth - Math.abs(localX),
          obb.halfHeight - Math.abs(localY)
        );
      }

      // 转换回世界坐标系
      const worldCos = Math.cos(obbRot);
      const worldSin = Math.sin(obbRot);
      let worldDirX = localDirX * worldCos - localDirY * worldSin;
      let worldDirY = localDirX * worldSin + localDirY * worldCos;

      if (swapped) {
        worldDirX = -worldDirX;
        worldDirY = -worldDirY;
      }

      result.directionX = worldDirX;
      result.directionY = worldDirY;
    } else {
      // 不碰撞
      result.colliding = false;
      result.distance = Math.sqrt(distSq) - circle.radius;

      const dist = Math.sqrt(distSq);
      let localDirX = distX / dist;
      let localDirY = distY / dist;

      const worldCos = Math.cos(obbRot);
      const worldSin = Math.sin(obbRot);
      let worldDirX = localDirX * worldCos - localDirY * worldSin;
      let worldDirY = localDirX * worldSin + localDirY * worldCos;

      if (swapped) {
        worldDirX = -worldDirX;
        worldDirY = -worldDirY;
      }

      result.directionX = worldDirX;
      result.directionY = worldDirY;
    }
  }

  /**
   * 圆-胶囊体 MTV计算
   */
  private static circleCapsuleMTV(
    circle: CircleShape, circlePos: IVec2Like,
    capsule: Capsule2DShape, capsulePos: IVec2Like, capsuleRot: number,
    result: MTVResult,
    swapped: boolean
  ): void {
    // 获取胶囊体端点
    capsule.getEndpointsTo(capsulePos, capsuleRot, __p1, __p2);

    // 计算圆心到胶囊轴线的最近点
    const dx = __p2.x - __p1.x;
    const dy = __p2.y - __p1.y;
    const lengthSq = dx * dx + dy * dy;

    let t: number;
    if (lengthSq < RVOMath.RVO_EPSILON) {
      t = 0;
    } else {
      t = ((circlePos.x - __p1.x) * dx + (circlePos.y - __p1.y) * dy) / lengthSq;
      t = Math.max(0, Math.min(1, t));
    }

    const closestX = __p1.x + t * dx;
    const closestY = __p1.y + t * dy;

    const diffX = circlePos.x - closestX;
    const diffY = circlePos.y - closestY;
    const distSq = diffX * diffX + diffY * diffY;

    const combinedRadius = circle.radius + capsule.radius;

    if (distSq < combinedRadius * combinedRadius) {
      // 碰撞
      result.colliding = true;
      const dist = Math.sqrt(distSq);
      result.penetration = combinedRadius - dist;

      if (dist > RVOMath.RVO_EPSILON) {
        result.directionX = diffX / dist;
        result.directionY = diffY / dist;
      } else {
        result.directionX = 1;
        result.directionY = 0;
      }

      if (swapped) {
        result.directionX = -result.directionX;
        result.directionY = -result.directionY;
      }
    } else {
      // 不碰撞
      result.colliding = false;
      result.distance = Math.sqrt(distSq) - combinedRadius;

      const dist = Math.sqrt(distSq);
      result.directionX = diffX / dist;
      result.directionY = diffY / dist;

      if (swapped) {
        result.directionX = -result.directionX;
        result.directionY = -result.directionY;
      }
    }
  }

  /**
   * 包围圆MTV（回退方案）
   */
  private static boundingCircleMTV(
    shapeA: IShape, posA: IVec2Like,
    shapeB: IShape, posB: IVec2Like,
    result: MTVResult
  ): void {
    const radiusA = shapeA.getBoundingRadius();
    const radiusB = shapeB.getBoundingRadius();
    const combinedRadius = radiusA + radiusB;

    const dx = posB.x - posA.x;
    const dy = posB.y - posA.y;
    const distSq = dx * dx + dy * dy;

    if (distSq < combinedRadius * combinedRadius) {
      const dist = Math.sqrt(distSq);
      result.colliding = true;
      result.penetration = combinedRadius - dist;

      if (dist > RVOMath.RVO_EPSILON) {
        result.directionX = dx / dist;
        result.directionY = dy / dist;
      } else {
        result.directionX = 1;
        result.directionY = 0;
      }
    } else {
      result.colliding = false;
      result.distance = Math.sqrt(distSq) - combinedRadius;
      const dist = Math.sqrt(distSq);
      if (dist > RVOMath.RVO_EPSILON) {
        result.directionX = dx / dist;
        result.directionY = dy / dist;
      }
    }
  }
}
