import { IVector2, Vector2 } from './Vector2';

/**
 * 二维轴对齐包围盒
 *
 * 受 Unity 的 Bounds 类启发：
 * - 不可变值类型
 * - 以 min/max 形式存储以高效进行相交测试
 * - 同时提供 min/max 和 center/extents 视图
 *
 * @example
 * ```typescript
 * const aabb = new AABB2D(0, 0, 10, 10);
 * const circle = AABB2D.fromCircle(new Vector2(5, 5), 3);
 * const expanded = aabb.expand(1); // 添加 1 单位边距
 * const merged = aabb.merge(circle);
 * ```
 */
export class AABB2D {
  /**
   * 从 min/max 坐标创建新的 AABB
   * @param minX - 最小 X 坐标
   * @param minY - 最小 Y 坐标
   * @param maxX - 最大 X 坐标
   * @param maxY - 最大 Y 坐标
   */
  constructor(
    public readonly minX: number,
    public readonly minY: number,
    public readonly maxX: number,
    public readonly maxY: number
  ) {
    // 确保 min <= max
    if (minX > maxX || minY > maxY) {
      throw new Error(
        `Invalid AABB: min(${minX}, ${minY}) must be <= max(${maxX}, ${maxY})`
      );
    }
  }

  // === 工厂方法 ===

  /**
   * 从中心点和范围（半尺寸）创建 AABB
   *
   * Unity 风格的构造
   *
   * @param center - 中心点
   * @param extents - 各维度的半尺寸
   * @returns 新的 AABB
   *
   * @example
   * ```typescript
   * // 创建中心在 (5, 5) 的 10x10 盒子
   * const aabb = AABB2D.fromCenterExtents(new Vector2(5, 5), new Vector2(5, 5));
   * ```
   */
  static fromCenterExtents(center: IVector2, extents: IVector2): AABB2D {
    return new AABB2D(
      center.x - extents.x,
      center.y - extents.y,
      center.x + extents.x,
      center.y + extents.y
    );
  }

  /**
   * 从中心点和尺寸创建 AABB
   * @param center - 中心点
   * @param size - 各维度的完整尺寸
   * @returns 新的 AABB
   */
  static fromCenterSize(center: IVector2, size: IVector2): AABB2D {
    const halfWidth = size.x * 0.5;
    const halfHeight = size.y * 0.5;
    return new AABB2D(
      center.x - halfWidth,
      center.y - halfHeight,
      center.x + halfWidth,
      center.y + halfHeight
    );
  }

  /**
   * 创建包围圆形的 AABB
   * @param center - 圆心
   * @param radius - 圆半径
   * @returns 新的 AABB
   */
  static fromCircle(center: IVector2, radius: number): AABB2D {
    return new AABB2D(
      center.x - radius,
      center.y - radius,
      center.x + radius,
      center.y + radius
    );
  }

  /**
   * 创建包围所有给定点的 AABB
   * @param points - 点数组
   * @returns 新的 AABB，如果点数组为空则返回 null
   */
  static fromPoints(points: readonly IVector2[]): AABB2D | null {
    if (points.length === 0) {
      return null;
    }

    let minX = points[0].x;
    let minY = points[0].y;
    let maxX = points[0].x;
    let maxY = points[0].y;

    for (let i = 1; i < points.length; i++) {
      const p = points[i];
      minX = Math.min(minX, p.x);
      minY = Math.min(minY, p.y);
      maxX = Math.max(maxX, p.x);
      maxY = Math.max(maxY, p.y);
    }

    return new AABB2D(minX, minY, maxX, maxY);
  }

  /**
   * 在原点创建空的 AABB
   * @returns 空 AABB (0, 0, 0, 0)
   */
  static empty(): AABB2D {
    return new AABB2D(0, 0, 0, 0);
  }

  // === 查询方法 ===

  /**
   * 测试此 AABB 是否包含某个点
   * @param point - 要测试的点
   * @returns 如果点在内部或边界上则返回 true
   */
  contains(point: IVector2): boolean {
    return point.x >= this.minX &&
           point.x <= this.maxX &&
           point.y >= this.minY &&
           point.y <= this.maxY;
  }

  /**
   * 测试此 AABB 是否与另一个 AABB 相交
   * @param other - 另一个 AABB
   * @returns 如果 AABB 重叠则返回 true
   */
  intersects(other: AABB2D): boolean {
    return this.minX <= other.maxX &&
           this.maxX >= other.minX &&
           this.minY <= other.maxY &&
           this.maxY >= other.minY;
  }

  /**
   * 测试此 AABB 是否与圆形相交
   * @param center - 圆心
   * @param radius - 圆半径
   * @returns 如果 AABB 和圆形重叠则返回 true
   */
  intersectsCircle(center: IVector2, radius: number): boolean {
    const distSq = this.distanceSqToPoint(center);
    return distSq <= radius * radius;
  }

  /**
   * 计算从某个点到此 AABB 的距离平方
   *
   * **关键性能方法** - 在空间查询中广泛用于
   * 早期排除和 k-最近邻搜索
   *
   * @param point - 要测量距离的点
   * @returns 距离平方（如果点在内部则为 0）
   *
   * @example
   * ```typescript
   * const aabb = new AABB2D(0, 0, 10, 10);
   * const distSq = aabb.distanceSqToPoint(new Vector2(15, 5)); // 25
   * const inside = aabb.distanceSqToPoint(new Vector2(5, 5)); // 0
   * ```
   */
  distanceSqToPoint(point: IVector2): number {
    // 计算各轴的距离
    const dx = Math.max(0, Math.max(this.minX - point.x, point.x - this.maxX));
    const dy = Math.max(0, Math.max(this.minY - point.y, point.y - this.maxY));
    return dx * dx + dy * dy;
  }

  /**
   * 计算从某个点到此 AABB 的距离
   * @param point - 要测量距离的点
   * @returns 距离（如果点在内部则为 0）
   */
  distanceToPoint(point: IVector2): number {
    return Math.sqrt(this.distanceSqToPoint(point));
  }

  /**
   * 返回此 AABB 上或内部距离给定点最近的点
   * @param point - 参考点
   * @returns 最近的点
   */
  closestPoint(point: IVector2): Vector2 {
    return new Vector2(
      Math.max(this.minX, Math.min(this.maxX, point.x)),
      Math.max(this.minY, Math.min(this.maxY, point.y))
    );
  }

  // === 属性 ===

  /**
   * 获取此 AABB 的中心点
   */
  get center(): Vector2 {
    return new Vector2(
      (this.minX + this.maxX) * 0.5,
      (this.minY + this.maxY) * 0.5
    );
  }

  /**
   * 获取此 AABB 的范围（半尺寸）
   */
  get extents(): Vector2 {
    return new Vector2(
      (this.maxX - this.minX) * 0.5,
      (this.maxY - this.minY) * 0.5
    );
  }

  /**
   * 获取此 AABB 的完整尺寸
   */
  get size(): Vector2 {
    return new Vector2(
      this.maxX - this.minX,
      this.maxY - this.minY
    );
  }

  /**
   * 获取此 AABB 的宽度
   */
  get width(): number {
    return this.maxX - this.minX;
  }

  /**
   * 获取此 AABB 的高度
   */
  get height(): number {
    return this.maxY - this.minY;
  }

  /**
   * 获取此 AABB 的面积
   */
  get area(): number {
    return this.width * this.height;
  }

  /**
   * 获取最小角点
   */
  get min(): Vector2 {
    return new Vector2(this.minX, this.minY);
  }

  /**
   * 获取最大角点
   */
  get max(): Vector2 {
    return new Vector2(this.maxX, this.maxY);
  }

  // === 变换方法 ===

  /**
   * 在所有方向上按给定量扩展此 AABB
   * @param amount - 扩展量（可以为负数以收缩）
   * @returns 扩展后的新 AABB
   *
   * @example
   * ```typescript
   * const aabb = new AABB2D(0, 0, 10, 10);
   * const expanded = aabb.expand(1); // AABB(-1, -1, 11, 11)
   * const shrunk = aabb.expand(-1); // AABB(1, 1, 9, 9)
   * ```
   */
  expand(amount: number): AABB2D {
    return new AABB2D(
      this.minX - amount,
      this.minY - amount,
      this.maxX + amount,
      this.maxY + amount
    );
  }

  /**
   * 合并此 AABB 与另一个 AABB
   * @param other - 另一个 AABB
   * @returns 包围两个 AABB 的新 AABB
   */
  merge(other: AABB2D): AABB2D {
    return new AABB2D(
      Math.min(this.minX, other.minX),
      Math.min(this.minY, other.minY),
      Math.max(this.maxX, other.maxX),
      Math.max(this.maxY, other.maxY)
    );
  }

  /**
   * 计算此 AABB 与另一个 AABB 的交集
   * @param other - 另一个 AABB
   * @returns 表示交集的新 AABB，如果不相交则返回 null
   */
  intersection(other: AABB2D): AABB2D | null {
    if (!this.intersects(other)) {
      return null;
    }

    return new AABB2D(
      Math.max(this.minX, other.minX),
      Math.max(this.minY, other.minY),
      Math.min(this.maxX, other.maxX),
      Math.min(this.maxY, other.maxY)
    );
  }

  /**
   * 通过给定偏移量平移此 AABB
   * @param offset - 平移偏移量
   * @returns 平移后的新 AABB
   */
  translate(offset: IVector2): AABB2D {
    return new AABB2D(
      this.minX + offset.x,
      this.minY + offset.y,
      this.maxX + offset.x,
      this.maxY + offset.y
    );
  }

  /**
   * 从中心缩放此 AABB
   * @param scale - 缩放因子
   * @returns 缩放后的新 AABB
   */
  scale(scale: number): AABB2D {
    const center = this.center;
    const extents = this.extents.multiplyScalar(scale);
    return AABB2D.fromCenterExtents(center, extents);
  }

  // === 工具方法 ===

  /**
   * 创建此 AABB 的副本
   * @returns 具有相同边界的新 AABB
   */
  clone(): AABB2D {
    return new AABB2D(this.minX, this.minY, this.maxX, this.maxY);
  }

  /**
   * 检查此 AABB 是否等于另一个 AABB（在 epsilon 容差范围内）
   * @param other - 要比较的 AABB
   * @param epsilon - 容差（默认：1e-10）
   * @returns 如果 AABB 在容差范围内相等则返回 true
   */
  equals(other: AABB2D, epsilon: number = 1e-10): boolean {
    return Math.abs(this.minX - other.minX) < epsilon &&
           Math.abs(this.minY - other.minY) < epsilon &&
           Math.abs(this.maxX - other.maxX) < epsilon &&
           Math.abs(this.maxY - other.maxY) < epsilon;
  }

  /**
   * 返回此 AABB 的字符串表示
   * @returns 格式为 "AABB(minX, minY, maxX, maxY)" 的字符串
   */
  toString(): string {
    return `AABB(${this.minX.toFixed(2)}, ${this.minY.toFixed(2)}, ${this.maxX.toFixed(2)}, ${this.maxY.toFixed(2)})`;
  }

  /**
   * 将此 AABB 转换为普通对象
   * @returns 具有 min/max 属性的对象
   */
  toJSON(): { minX: number; minY: number; maxX: number; maxY: number } {
    return {
      minX: this.minX,
      minY: this.minY,
      maxX: this.maxX,
      maxY: this.maxY
    };
  }
}
