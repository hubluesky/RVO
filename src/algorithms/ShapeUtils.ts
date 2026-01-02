import { IVec2Like, Vec2 } from '../../packages/core/src/primitives/Vector2';
import { IShape, ShapeType } from '../shapes/IShape';
import { CircleShape } from '../shapes/Circle';
import { OBBShape } from '../shapes/OBB';
import { Capsule2DShape } from '../shapes/Capsule2D';
import { RVOMath } from '../RVOMath';

// 模块级临时变量（零GC）
const __axisX = new Vec2();
const __axisY = new Vec2();
const __capsuleAxis = new Vec2();
const __relPos = new Vec2();
const __closestOnA = new Vec2();
const __closestOnB = new Vec2();
const __p1 = new Vec2();
const __p2 = new Vec2();
const __p3 = new Vec2();
const __p4 = new Vec2();
const __diff = new Vec2();
const __mtvDir = new Vec2();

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
 * 形状工具类
 *
 * 提供形状感知的距离计算和支撑函数（Support Function）。
 * 参考 Unity/Unreal 引擎的碰撞检测实现。
 *
 * 核心概念：
 * - 支撑函数（Support Function）：给定方向，返回形状在该方向上的最远距离
 * - 等效半径（Equivalent Radius）：形状沿特定方向的"有效半径"
 *
 * 零GC设计：所有临时变量使用模块级静态变量
 */
export class ShapeUtils {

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
   * 计算两个形状之间的精确最小距离
   *
   * @returns 最小距离（负值表示相交）
   */
  static getShapeDistance(
    shapeA: IShape, posA: IVec2Like, rotA: number,
    shapeB: IShape, posB: IVec2Like, rotB: number
  ): number {
    const distSq = this.getShapeDistanceSq(shapeA, posA, rotA, shapeB, posB, rotB);
    if (distSq < 0) {
      return -Math.sqrt(-distSq); // 相交深度（负值）
    }
    return Math.sqrt(distSq);
  }

  /**
   * 计算两个形状之间的精确最小距离平方
   *
   * @returns 最小距离平方（负值表示相交）
   */
  static getShapeDistanceSq(
    shapeA: IShape, posA: IVec2Like, rotA: number,
    shapeB: IShape, posB: IVec2Like, rotB: number
  ): number {
    const key = (shapeA.type << 4) | shapeB.type;

    switch (key) {
      // Circle - Circle
      case (ShapeType.Circle << 4) | ShapeType.Circle:
        return this.circleCircleDistSq(
          shapeA as CircleShape, posA,
          shapeB as CircleShape, posB
        );

      // Circle - OBB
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

      // Circle - Capsule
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

      // OBB - OBB
      case (ShapeType.OBB << 4) | ShapeType.OBB:
        return this.obbOBBDistSq(
          shapeA as OBBShape, posA, rotA,
          shapeB as OBBShape, posB, rotB
        );

      // OBB - Capsule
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

      // Capsule - Capsule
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

  // ==================== MTV计算（数学正确的碰撞检测） ====================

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
        // 中心重合，使用随机方向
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
   *
   * 数学公式：
   * 对于每个分离轴n（共4个：A的两个轴 + B的两个轴）：
   *   r_A = |hw_A * (u_A · n)| + |hh_A * (v_A · n)|
   *   r_B = |hw_B * (u_B · n)| + |hh_B * (v_B · n)|
   *   d = |(c_B - c_A) · n|
   *   overlap = r_A + r_B - d
   *
   * MTV = min(overlap) 对应的轴方向
   */
  private static obbOBBMTV(
    obbA: OBBShape, posA: IVec2Like, rotA: number,
    obbB: OBBShape, posB: IVec2Like, rotB: number,
    result: MTVResult
  ): void {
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

    // 存储最小穿透信息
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

      // 中心距离在轴上的投影
      const projDist = dx * ax + dy * ay;
      const absProjDist = Math.abs(projDist);

      // A在轴上的投影半径
      let projA: number;
      if (i < 2) {
        projA = (axes[i] as any).projA;
      } else {
        projA = Math.abs(obbA.halfWidth * (axA1x * ax + axA1y * ay)) +
                Math.abs(obbA.halfHeight * (axA2x * ax + axA2y * ay));
      }

      // B在轴上的投影半径
      let projB: number;
      if (i >= 2) {
        projB = (axes[i] as any).projB;
      } else {
        projB = Math.abs(obbB.halfWidth * (axB1x * ax + axB1y * ay)) +
                Math.abs(obbB.halfHeight * (axB2x * ax + axB2y * ay));
      }

      const gap = absProjDist - projA - projB;

      if (gap > 0) {
        // 找到分离轴，不碰撞
        hasGap = true;
        if (gap < minGap) {
          minGap = gap;
          // 方向：使得从A指向B
          if (projDist >= 0) {
            gapAxisX = ax;
            gapAxisY = ay;
          } else {
            gapAxisX = -ax;
            gapAxisY = -ay;
          }
        }
      } else {
        // 重叠
        const overlap = -gap;
        if (overlap < minOverlap) {
          minOverlap = overlap;
          // MTV方向：使得从A指向B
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
      // 不碰撞
      result.colliding = false;
      result.distance = minGap;
      result.directionX = gapAxisX;
      result.directionY = gapAxisY;
    } else {
      // 碰撞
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

    if (distSq < circle.radius * circle.radius) {
      // 碰撞
      result.colliding = true;
      const dist = Math.sqrt(distSq);
      result.penetration = circle.radius - dist;

      // 本地坐标系中的方向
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

      // 如果swapped，方向取反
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

  // ==================== 距离计算实现 ====================

  private static circleCircleDistSq(
    circleA: CircleShape, posA: IVec2Like,
    circleB: CircleShape, posB: IVec2Like
  ): number {
    const combinedRadius = circleA.radius + circleB.radius;
    const centerDistSq = Vec2.squaredDistance(posA, posB);
    return centerDistSq - combinedRadius * combinedRadius;
  }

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

  private static pointToOBBDistSq(
    point: IVec2Like,
    obb: OBBShape, obbPos: IVec2Like, obbRot: number
  ): number {
    const cos = Math.cos(-obbRot);
    const sin = Math.sin(-obbRot);

    const dx = point.x - obbPos.x;
    const dy = point.y - obbPos.y;

    const localX = dx * cos - dy * sin;
    const localY = dx * sin + dy * cos;

    const clampedX = Math.max(-obb.halfWidth, Math.min(obb.halfWidth, localX));
    const clampedY = Math.max(-obb.halfHeight, Math.min(obb.halfHeight, localY));

    const distX = localX - clampedX;
    const distY = localY - clampedY;

    return distX * distX + distY * distY;
  }

  /**
   * OBB-OBB 距离计算
   *
   * 使用完整的SAT（分离轴定理）检测碰撞，
   * 并计算精确的分离距离。
   *
   * 关键改进：
   * 1. 首先用SAT正确检测是否碰撞
   * 2. 如果碰撞，返回负的穿透深度平方
   * 3. 如果不碰撞，计算最小分离距离
   */
  private static obbOBBDistSq(
    obbA: OBBShape, posA: IVec2Like, rotA: number,
    obbB: OBBShape, posB: IVec2Like, rotB: number
  ): number {
    // ========== Step 1: 使用SAT检测是否碰撞 ==========
    // SAT: 如果在任一分离轴上投影不重叠，则不碰撞
    // 对于两个OBB，需要检测4个轴（每个OBB的2个边法线）

    const cosA = Math.cos(rotA), sinA = Math.sin(rotA);
    const cosB = Math.cos(rotB), sinB = Math.sin(rotB);

    // OBB A 的两个轴（单位向量）
    const axA1x = cosA, axA1y = sinA;   // X轴
    const axA2x = -sinA, axA2y = cosA;  // Y轴

    // OBB B 的两个轴
    const axB1x = cosB, axB1y = sinB;   // X轴
    const axB2x = -sinB, axB2y = cosB;  // Y轴

    // 中心距离向量
    const dx = posB.x - posA.x;
    const dy = posB.y - posA.y;

    // 检测所有4个分离轴
    let minPenetration = Infinity;

    // 轴 A1 (A的X轴)
    {
      const projDist = Math.abs(dx * axA1x + dy * axA1y);
      const projA = obbA.halfWidth;
      const projB = Math.abs(obbB.halfWidth * (axB1x * axA1x + axB1y * axA1y)) +
                    Math.abs(obbB.halfHeight * (axB2x * axA1x + axB2y * axA1y));
      const gap = projDist - projA - projB;
      if (gap > 0) {
        // 不碰撞，需要计算分离距离
        return this.obbOBBSeparationDistSq(obbA, posA, rotA, obbB, posB, rotB);
      }
      if (-gap < minPenetration) minPenetration = -gap;
    }

    // 轴 A2 (A的Y轴)
    {
      const projDist = Math.abs(dx * axA2x + dy * axA2y);
      const projA = obbA.halfHeight;
      const projB = Math.abs(obbB.halfWidth * (axB1x * axA2x + axB1y * axA2y)) +
                    Math.abs(obbB.halfHeight * (axB2x * axA2x + axB2y * axA2y));
      const gap = projDist - projA - projB;
      if (gap > 0) {
        return this.obbOBBSeparationDistSq(obbA, posA, rotA, obbB, posB, rotB);
      }
      if (-gap < minPenetration) minPenetration = -gap;
    }

    // 轴 B1 (B的X轴)
    {
      const projDist = Math.abs(dx * axB1x + dy * axB1y);
      const projA = Math.abs(obbA.halfWidth * (axA1x * axB1x + axA1y * axB1y)) +
                    Math.abs(obbA.halfHeight * (axA2x * axB1x + axA2y * axB1y));
      const projB = obbB.halfWidth;
      const gap = projDist - projA - projB;
      if (gap > 0) {
        return this.obbOBBSeparationDistSq(obbA, posA, rotA, obbB, posB, rotB);
      }
      if (-gap < minPenetration) minPenetration = -gap;
    }

    // 轴 B2 (B的Y轴)
    {
      const projDist = Math.abs(dx * axB2x + dy * axB2y);
      const projA = Math.abs(obbA.halfWidth * (axA1x * axB2x + axA1y * axB2y)) +
                    Math.abs(obbA.halfHeight * (axA2x * axB2x + axA2y * axB2y));
      const projB = obbB.halfHeight;
      const gap = projDist - projA - projB;
      if (gap > 0) {
        return this.obbOBBSeparationDistSq(obbA, posA, rotA, obbB, posB, rotB);
      }
      if (-gap < minPenetration) minPenetration = -gap;
    }

    // 所有轴都重叠 => 碰撞
    // 返回负的穿透深度平方
    return -(minPenetration * minPenetration);
  }

  /**
   * 计算两个不碰撞的OBB之间的最小分离距离平方
   */
  private static obbOBBSeparationDistSq(
    obbA: OBBShape, posA: IVec2Like, rotA: number,
    obbB: OBBShape, posB: IVec2Like, rotB: number
  ): number {
    // 获取两个OBB的顶点
    const verticesA = new Float32Array(8);
    const verticesB = new Float32Array(8);
    obbA.getVerticesTo(posA, rotA, verticesA);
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

    // 计算边到边的最短距离
    for (let i = 0; i < 4; i++) {
      const a1x = verticesA[i * 2];
      const a1y = verticesA[i * 2 + 1];
      const a2x = verticesA[((i + 1) % 4) * 2];
      const a2y = verticesA[((i + 1) % 4) * 2 + 1];

      for (let j = 0; j < 4; j++) {
        const b1x = verticesB[j * 2];
        const b1y = verticesB[j * 2 + 1];
        const b2x = verticesB[((j + 1) % 4) * 2];
        const b2y = verticesB[((j + 1) % 4) * 2 + 1];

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
   * 检查两条线段是否相交
   */
  private static segmentsIntersect(
    a1x: number, a1y: number, a2x: number, a2y: number,
    b1x: number, b1y: number, b2x: number, b2y: number
  ): boolean {
    const d1 = this.crossProduct(b2x - b1x, b2y - b1y, a1x - b1x, a1y - b1y);
    const d2 = this.crossProduct(b2x - b1x, b2y - b1y, a2x - b1x, a2y - b1y);
    const d3 = this.crossProduct(a2x - a1x, a2y - a1y, b1x - a1x, b1y - a1y);
    const d4 = this.crossProduct(a2x - a1x, a2y - a1y, b2x - a1x, b2y - a1y);

    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
        ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) {
      return true;
    }

    return false;
  }

  private static crossProduct(ax: number, ay: number, bx: number, by: number): number {
    return ax * by - ay * bx;
  }

  private static obbCapsuleDistSq(
    obb: OBBShape, obbPos: IVec2Like, obbRot: number,
    capsule: Capsule2DShape, capsulePos: IVec2Like, capsuleRot: number
  ): number {
    // 获取胶囊体的端点
    capsule.getEndpointsTo(capsulePos, capsuleRot, __p1, __p2);

    // 计算端点1到OBB的距离
    const dist1Sq = this.pointToOBBDistSq(__p1, obb, obbPos, obbRot);
    // 计算端点2到OBB的距离
    const dist2Sq = this.pointToOBBDistSq(__p2, obb, obbPos, obbRot);

    // 取较小的端点距离
    let minDistSq = Math.min(dist1Sq, dist2Sq);

    // 还需要检查胶囊轴线上的其他点
    // 采样检查
    for (let t = 0.25; t <= 0.75; t += 0.25) {
      __diff.x = __p1.x + t * (__p2.x - __p1.x);
      __diff.y = __p1.y + t * (__p2.y - __p1.y);
      const distSq = this.pointToOBBDistSq(__diff, obb, obbPos, obbRot);
      if (distSq < minDistSq) minDistSq = distSq;
    }

    // 考虑胶囊半径
    const dist = Math.sqrt(minDistSq);
    const actualDist = dist - capsule.radius;

    if (actualDist < 0) {
      return -actualDist * actualDist; // 相交（返回负值）
    }
    return actualDist * actualDist;
  }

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
      s = t = 0.0;
    } else if (a <= RVOMath.RVO_EPSILON) {
      s = 0.0;
      t = Math.max(0.0, Math.min(1.0, f / e));
    } else {
      const c = d1x * rx + d1y * ry;
      if (e <= RVOMath.RVO_EPSILON) {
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

    const c1x = p1.x + s * d1x;
    const c1y = p1.y + s * d1y;
    const c2x = p2.x + t * d2x;
    const c2y = p2.y + t * d2y;

    const dx = c1x - c2x;
    const dy = c1y - c2y;

    return dx * dx + dy * dy;
  }
}
