/**
 * 轻量级向量接口 - 允许 {x,y} 对象互操作性
 */
export interface IVector2 {
  readonly x: number;
  readonly y: number;
}

/**
 * 二维向量 - 不可变值类型
 *
 * 受 Unity 的 Vector3 设计理念启发：
 * - 值语义（不可变）
 * - 所有操作都返回新实例
 * - 丰富的静态工具方法
 * - 高效的基础操作
 *
 * @example
 * ```typescript
 * const v1 = new Vector2(3, 4);
 * const v2 = v1.add(new Vector2(1, 2)); // 返回新实例
 * const length = v1.length; // 5
 * const normalized = v1.normalize(); // (0.6, 0.8)
 * ```
 */
export class Vector2 implements IVector2 {
  /**
   * 创建一个新的二维向量
   * @param x - X 分量（默认：0）
   * @param y - Y 分量（默认：0）
   */
  constructor(
    public readonly x: number = 0,
    public readonly y: number = 0
  ) {}

  // === 静态常量 ===

  /** 零向量 (0, 0) */
  static readonly zero: Vector2 = new Vector2(0, 0);

  /** 单位向量 (1, 1) */
  static readonly one: Vector2 = new Vector2(1, 1);

  /** 上方向向量 (0, 1) */
  static readonly up: Vector2 = new Vector2(0, 1);

  /** 下方向向量 (0, -1) */
  static readonly down: Vector2 = new Vector2(0, -1);

  /** 左方向向量 (-1, 0) */
  static readonly left: Vector2 = new Vector2(-1, 0);

  /** 右方向向量 (1, 0) */
  static readonly right: Vector2 = new Vector2(1, 0);

  // === 不可变操作（返回新实例）===

  /**
   * 将另一个向量加到此向量
   * @param other - 要相加的向量
   * @returns 表示和的新向量
   */
  add(other: IVector2): Vector2 {
    return new Vector2(this.x + other.x, this.y + other.y);
  }

  /**
   * 从此向量减去另一个向量
   * @param other - 要减去的向量
   * @returns 表示差的新向量
   */
  subtract(other: IVector2): Vector2 {
    return new Vector2(this.x - other.x, this.y - other.y);
  }

  /**
   * 将此向量乘以标量
   * @param scalar - 标量值
   * @returns 缩放后的新向量
   */
  multiply(scalar: number): Vector2 {
    return new Vector2(this.x * scalar, this.y * scalar);
  }

  /**
   * 将此向量除以标量
   * @param scalar - 标量值（不能为零）
   * @returns 除法后的新向量
   */
  divide(scalar: number): Vector2 {
    return new Vector2(this.x / scalar, this.y / scalar);
  }

  /**
   * 返回此向量的归一化版本（长度 = 1）
   * @returns 归一化向量，如果长度为零则返回零向量
   */
  normalize(): Vector2 {
    const len = this.length;
    if (len < 1e-10) {
      return Vector2.zero;
    }
    return this.divide(len);
  }

  /**
   * 取反此向量
   * @returns 分量取反的新向量
   */
  negate(): Vector2 {
    return new Vector2(-this.x, -this.y);
  }

  /**
   * 返回垂直向量（逆时针旋转 90 度）
   * @returns 垂直向量
   */
  perpendicular(): Vector2 {
    return new Vector2(-this.y, this.x);
  }

  // === 静态工具方法 ===

  /**
   * 计算两个向量的点积
   * @param a - 第一个向量
   * @param b - 第二个向量
   * @returns 点积 (a.x * b.x + a.y * b.y)
   */
  static dot(a: IVector2, b: IVector2): number {
    return a.x * b.x + a.y * b.y;
  }

  /**
   * 计算两个向量的二维叉积（标量）
   *
   * 返回三维叉积的 Z 分量 (a × b).z
   * 用于确定方向（正值 = 逆时针）
   *
   * @param a - 第一个向量
   * @param b - 第二个向量
   * @returns 叉积大小 (a.x * b.y - a.y * b.x)
   */
  static cross(a: IVector2, b: IVector2): number {
    return a.x * b.y - a.y * b.x;
  }

  /**
   * 计算两点之间的欧几里得距离
   * @param a - 第一个点
   * @param b - 第二个点
   * @returns 距离
   */
  static distance(a: IVector2, b: IVector2): number {
    return Math.sqrt(Vector2.distanceSq(a, b));
  }

  /**
   * 计算两点之间的距离平方
   *
   * 当只需要比较距离或不需要实际距离值时，比 distance() 更高效
   *
   * @param a - 第一个点
   * @param b - 第二个点
   * @returns 距离平方
   */
  static distanceSq(a: IVector2, b: IVector2): number {
    const dx = a.x - b.x;
    const dy = a.y - b.y;
    return dx * dx + dy * dy;
  }

  /**
   * 两个向量之间的线性插值
   * @param a - 起始向量
   * @param b - 结束向量
   * @param t - 插值因子（0 = a，1 = b）
   * @returns 插值向量
   */
  static lerp(a: IVector2, b: IVector2, t: number): Vector2 {
    return new Vector2(
      a.x + (b.x - a.x) * t,
      a.y + (b.y - a.y) * t
    );
  }

  /**
   * 返回两个向量的最小分量
   * @param a - 第一个向量
   * @param b - 第二个向量
   * @returns 具有最小分量的向量
   */
  static min(a: IVector2, b: IVector2): Vector2 {
    return new Vector2(
      Math.min(a.x, b.x),
      Math.min(a.y, b.y)
    );
  }

  /**
   * 返回两个向量的最大分量
   * @param a - 第一个向量
   * @param b - 第二个向量
   * @returns 具有最大分量的向量
   */
  static max(a: IVector2, b: IVector2): Vector2 {
    return new Vector2(
      Math.max(a.x, b.x),
      Math.max(a.y, b.y)
    );
  }

  /**
   * 将向量限制在最小和最大向量之间
   * @param value - 要限制的向量
   * @param min - 最小边界
   * @param max - 最大边界
   * @returns 限制后的向量
   */
  static clamp(value: IVector2, min: IVector2, max: IVector2): Vector2 {
    return new Vector2(
      Math.max(min.x, Math.min(max.x, value.x)),
      Math.max(min.y, Math.min(max.y, value.y))
    );
  }

  /**
   * 根据给定法线反射向量
   * @param vector - 要反射的向量
   * @param normal - 表面法线（应为归一化向量）
   * @returns 反射向量
   */
  static reflect(vector: IVector2, normal: IVector2): Vector2 {
    const dot = Vector2.dot(vector, normal);
    return new Vector2(
      vector.x - 2 * dot * normal.x,
      vector.y - 2 * dot * normal.y
    );
  }

  /**
   * 从角度创建向量（弧度）
   * @param angle - 角度（弧度）
   * @param length - 向量长度（默认：1）
   * @returns 指向角度方向的向量
   */
  static fromAngle(angle: number, length: number = 1): Vector2 {
    return new Vector2(
      Math.cos(angle) * length,
      Math.sin(angle) * length
    );
  }

  // === 属性 ===

  /**
   * 获取此向量的长度（模）
   */
  get length(): number {
    return Math.sqrt(this.lengthSq);
  }

  /**
   * 获取此向量的长度平方
   *
   * 当只需要比较长度或不需要实际长度值时，比 length 更高效
   */
  get lengthSq(): number {
    return this.x * this.x + this.y * this.y;
  }

  /**
   * 获取此向量的角度（弧度）
   * @returns 角度（弧度）（范围：-π 到 π）
   */
  get angle(): number {
    return Math.atan2(this.y, this.x);
  }

  // === 工具方法 ===

  /**
   * 创建此向量的副本
   * @returns 具有相同分量的新向量
   */
  clone(): Vector2 {
    return new Vector2(this.x, this.y);
  }

  /**
   * 检查此向量是否等于另一个向量（在 epsilon 容差范围内）
   * @param other - 要比较的向量
   * @param epsilon - 容差（默认：1e-10）
   * @returns 如果向量在容差范围内相等则返回 true
   */
  equals(other: IVector2, epsilon: number = 1e-10): boolean {
    return Math.abs(this.x - other.x) < epsilon &&
           Math.abs(this.y - other.y) < epsilon;
  }

  /**
   * 返回此向量的字符串表示
   * @returns 格式为 "(x, y)" 的字符串
   */
  toString(): string {
    return `(${this.x.toFixed(2)}, ${this.y.toFixed(2)})`;
  }

  /**
   * 将此向量转换为普通对象
   * @returns 具有 x 和 y 属性的对象
   */
  toJSON(): { x: number; y: number } {
    return { x: this.x, y: this.y };
  }
}
