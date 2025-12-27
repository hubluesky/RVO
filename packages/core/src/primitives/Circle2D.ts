import { IVec2Like, Vec2 } from './Vector2';
import { AABB2D } from './AABB2D';

/**
 * 二维圆形
 *
 * 表示二维空间中圆形的不可变值类型
 *
 * @example
 * ```typescript
 * const circle = new Circle2D(new Vec2(5, 5), 3);
 * const contains = circle.contains(new Vec2(6, 6)); // true
 * const aabb = circle.toAABB(); // AABB(2, 2, 8, 8)
 * ```
 */
export class Circle2D {
  /**
   * 创建一个新圆形
   * @param center - 圆心位置
   * @param radius - 圆的半径（必须为非负数）
   */
  constructor(
    public readonly center: Vec2,
    public readonly radius: number
  ) {
    if (radius < 0) {
      throw new Error(`Invalid circle radius: ${radius} (must be >= 0)`);
    }
  }

  // === 查询方法 ===

  /**
   * 测试此圆形是否包含某个点
   * @param point - 要测试的点
   * @returns 如果点在圆内或边界上则返回 true
   */
  contains(point: IVec2Like): boolean {
    return Vec2.squaredDistance(this.center, point) <= this.radius * this.radius;
  }

  /**
   * 测试此圆形是否与另一个圆形相交
   * @param other - 另一个圆形
   * @returns 如果圆形重叠则返回 true
   */
  intersects(other: Circle2D): boolean {
    const combinedRadius = this.radius + other.radius;
    return Vec2.squaredDistance(this.center, other.center) <= combinedRadius * combinedRadius;
  }

  /**
   * 测试此圆形是否与 AABB 相交
   * @param aabb - 要测试的 AABB
   * @returns 如果圆形和 AABB 重叠则返回 true
   */
  intersectsAABB(aabb: AABB2D): boolean {
    return aabb.intersectsCircle(this.center, this.radius);
  }

  /**
   * 计算从某个点到圆形边界的距离平方
   * @param point - 要测量距离的点
   * @returns 距离平方（如果在圆内则为负数）
   */
  distanceSqToBoundary(point: IVec2Like): number {
    const centerDistSq = Vec2.squaredDistance(this.center, point);
    const centerDist = Math.sqrt(centerDistSq);
    const boundaryDist = centerDist - this.radius;
    return boundaryDist * boundaryDist;
  }

  /**
   * 返回圆形边界上距离给定点最近的点
   * @param point - 参考点
   * @returns 边界上最近的点
   */
  closestPointOnBoundary(point: IVec2Like): Vec2 {
    const direction = new Vec2(
      point.x - this.center.x,
      point.y - this.center.y
    ).normalize();

    return new Vec2(
      this.center.x + direction.x * this.radius,
      this.center.y + direction.y * this.radius
    );
  }

  // === 属性 ===

  /**
   * 获取此圆形的面积
   */
  get area(): number {
    return Math.PI * this.radius * this.radius;
  }

  /**
   * 获取此圆形的周长
   */
  get circumference(): number {
    return 2 * Math.PI * this.radius;
  }

  /**
   * 获取此圆形的直径
   */
  get diameter(): number {
    return 2 * this.radius;
  }

  // === 变换方法 ===

  /**
   * 将此圆形转换为包围的 AABB
   * @returns 包围此圆形的 AABB
   */
  toAABB(): AABB2D {
    return AABB2D.fromCircle(this.center, this.radius);
  }

  /**
   * 通过给定偏移量平移此圆形
   * @param offset - 平移偏移量
   * @returns 平移后的新圆形
   */
  translate(offset: IVec2Like): Circle2D {
    return new Circle2D(
      new Vec2(this.center.x + offset.x, this.center.y + offset.y),
      this.radius
    );
  }

  /**
   * 按给定因子缩放此圆形
   * @param scale - 缩放因子（必须为非负数）
   * @returns 缩放后的新圆形
   */
  scale(scale: number): Circle2D {
    if (scale < 0) {
      throw new Error(`Invalid scale factor: ${scale} (must be >= 0)`);
    }
    return new Circle2D(this.center, this.radius * scale);
  }

  /**
   * 按给定量扩展此圆形
   * @param amount - 扩展半径的量（可以为负数以收缩）
   * @returns 扩展后的新圆形
   */
  expand(amount: number): Circle2D {
    const newRadius = this.radius + amount;
    if (newRadius < 0) {
      throw new Error(`Cannot expand circle: resulting radius would be negative (${newRadius})`);
    }
    return new Circle2D(this.center, newRadius);
  }

  // === 工具方法 ===

  /**
   * 创建此圆形的副本
   * @returns 具有相同属性的新圆形
   */
  clone(): Circle2D {
    return new Circle2D(this.center.clone(), this.radius);
  }

  /**
   * 检查此圆形是否等于另一个圆形（在 epsilon 容差范围内）
   * @param other - 要比较的圆形
   * @param epsilon - 容差（默认：1e-10）
   * @returns 如果圆形在容差范围内相等则返回 true
   */
  equals(other: Circle2D, epsilon: number = 1e-10): boolean {
    return this.center.equals(other.center, epsilon) &&
           Math.abs(this.radius - other.radius) < epsilon;
  }

  /**
   * 返回此圆形的字符串表示
   * @returns 格式为 "Circle(center, radius)" 的字符串
   */
  toString(): string {
    return `Circle(${this.center.toString()}, r=${this.radius.toFixed(2)})`;
  }

  /**
   * 将此圆形转换为普通对象
   * @returns 具有 center 和 radius 属性的对象
   */
  toJSON(): { center: { x: number; y: number }; radius: number } {
    return {
      center: this.center.toJSON(),
      radius: this.radius
    };
  }
}
