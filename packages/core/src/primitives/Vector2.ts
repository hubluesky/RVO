/**
 * @en 2D vector-like interface for interoperability
 * @zh 二维向量接口，用于互操作性
 */
export interface IVec2Like {
  x: number;
  y: number;
}

/**
 * @en Array-like interface for vector conversion
 * @zh 类数组接口，用于向量转换
 */
export interface IWritableArrayLike<T> {
  length: number;
  [index: number]: T;
}

/**
 * @en Epsilon for floating point comparison
 * @zh 浮点数比较的容差值
 */
export const EPSILON = 0.000001;

/**
 * @en Representation of 2D vectors and points.
 * @zh 二维向量。
 *
 * 设计参考 Cocos Creator 的 Vec2：
 * - 静态方法使用 out 参数模式（零GC设计）
 * - 实例方法直接修改自身并返回 this（可链式调用）
 * - 提供 2f 后缀版本接受分量参数
 */
export class Vec2 implements IVec2Like {
  // === 静态常量 ===

  /** @en Zero vector (0, 0) @zh 零向量 */
  public static readonly ZERO = Object.freeze(new Vec2(0, 0));

  /** @en One vector (1, 1) @zh 单位向量 */
  public static readonly ONE = Object.freeze(new Vec2(1, 1));

  /** @en Negative one vector (-1, -1) @zh 负单位向量 */
  public static readonly NEG_ONE = Object.freeze(new Vec2(-1, -1));

  /** @en Unit X vector (1, 0) @zh X轴单位向量 */
  public static readonly UNIT_X = Object.freeze(new Vec2(1, 0));

  /** @en Unit Y vector (0, 1) @zh Y轴单位向量 */
  public static readonly UNIT_Y = Object.freeze(new Vec2(0, 1));

  // === 静态方法（零GC设计，使用 out 参数）===

  /**
   * @en Obtains a clone of the given vector object
   * @zh 获得指定向量的拷贝
   */
  public static clone<Out extends IVec2Like>(a: Out): Vec2 {
    return new Vec2(a.x, a.y);
  }

  /**
   * @en Copy the target vector and save the results to out vector object
   * @zh 复制目标向量
   */
  public static copy<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    out.x = a.x;
    out.y = a.y;
    return out;
  }

  /**
   * @en Sets the out vector with the given x and y values
   * @zh 设置向量值
   */
  public static set<Out extends IVec2Like>(out: Out, x: number, y: number): Out {
    out.x = x;
    out.y = y;
    return out;
  }

  /**
   * @en Element-wise vector addition and save the results to out vector object
   * @zh 逐元素向量加法
   */
  public static add<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like): Out {
    out.x = a.x + b.x;
    out.y = a.y + b.y;
    return out;
  }

  /**
   * @en Element-wise vector subtraction and save the results to out vector object
   * @zh 逐元素向量减法
   */
  public static subtract<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like): Out {
    out.x = a.x - b.x;
    out.y = a.y - b.y;
    return out;
  }

  /**
   * @en Element-wise vector multiplication and save the results to out vector object
   * @zh 逐元素向量乘法
   */
  public static multiply<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like): Out {
    out.x = a.x * b.x;
    out.y = a.y * b.y;
    return out;
  }

  /**
   * @en Element-wise vector division and save the results to out vector object
   * @zh 逐元素向量除法
   */
  public static divide<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like): Out {
    out.x = a.x / b.x;
    out.y = a.y / b.y;
    return out;
  }

  /**
   * @en Rounds up by elements of the vector and save the results to out vector object
   * @zh 逐元素向量向上取整
   */
  public static ceil<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    out.x = Math.ceil(a.x);
    out.y = Math.ceil(a.y);
    return out;
  }

  /**
   * @en Element-wise rounds down of the current vector and save the results to the out vector
   * @zh 逐元素向量向下取整
   */
  public static floor<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    out.x = Math.floor(a.x);
    out.y = Math.floor(a.y);
    return out;
  }

  /**
   * @en Calculates element-wise minimum values and save to the out vector
   * @zh 逐元素向量最小值
   */
  public static min<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like): Out {
    out.x = Math.min(a.x, b.x);
    out.y = Math.min(a.y, b.y);
    return out;
  }

  /**
   * @en Calculates element-wise maximum values and save to the out vector
   * @zh 逐元素向量最大值
   */
  public static max<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like): Out {
    out.x = Math.max(a.x, b.x);
    out.y = Math.max(a.y, b.y);
    return out;
  }

  /**
   * @en Calculates element-wise round results and save to the out vector
   * @zh 逐元素向量四舍五入取整
   */
  public static round<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    out.x = Math.round(a.x);
    out.y = Math.round(a.y);
    return out;
  }

  /**
   * @en Vector scalar multiplication and save the results to out vector object
   * @zh 向量标量乘法
   */
  public static multiplyScalar<Out extends IVec2Like>(out: Out, a: IVec2Like, b: number): Out {
    out.x = a.x * b;
    out.y = a.y * b;
    return out;
  }

  /**
   * @en Element-wise multiplication and addition with the equation: a + b * scale
   * @zh 逐元素向量乘加: A + B * scale
   */
  public static scaleAndAdd<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like, scale: number): Out {
    out.x = a.x + b.x * scale;
    out.y = a.y + b.y * scale;
    return out;
  }

  /**
   * @en Calculates the euclidean distance of two vectors
   * @zh 求两向量的欧氏距离
   */
  public static distance(a: IVec2Like, b: IVec2Like): number {
    const x = b.x - a.x;
    const y = b.y - a.y;
    return Math.sqrt(x * x + y * y);
  }

  /**
   * @en Calculates the squared euclidean distance of two vectors
   * @zh 求两向量的欧氏距离平方
   */
  public static squaredDistance(a: IVec2Like, b: IVec2Like): number {
    const x = b.x - a.x;
    const y = b.y - a.y;
    return x * x + y * y;
  }

  /**
   * @en Calculates the length of the vector
   * @zh 求向量长度
   */
  public static len(a: IVec2Like): number {
    const x = a.x;
    const y = a.y;
    return Math.sqrt(x * x + y * y);
  }

  /**
   * @en Calculates the squared length of the vector
   * @zh 求向量长度平方
   */
  public static lengthSqr(a: IVec2Like): number {
    const x = a.x;
    const y = a.y;
    return x * x + y * y;
  }

  /**
   * @en Sets each element to its negative value
   * @zh 逐元素向量取负
   */
  public static negate<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    out.x = -a.x;
    out.y = -a.y;
    return out;
  }

  /**
   * @en Sets each element to its inverse value, zero value will become Infinity
   * @zh 逐元素向量取倒数，接近 0 时返回 Infinity
   */
  public static inverse<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    out.x = 1.0 / a.x;
    out.y = 1.0 / a.y;
    return out;
  }

  /**
   * @en Sets each element to its inverse value, zero value will remain zero
   * @zh 逐元素向量取倒数，接近 0 时返回 0
   */
  public static inverseSafe<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    const x = a.x;
    const y = a.y;

    if (Math.abs(x) < EPSILON) {
      out.x = 0;
    } else {
      out.x = 1.0 / x;
    }

    if (Math.abs(y) < EPSILON) {
      out.y = 0;
    } else {
      out.y = 1.0 / y;
    }

    return out;
  }

  /**
   * @en Sets the normalized vector to the out vector, returns a zero vector if input is a zero vector.
   * @zh 归一化向量，输入零向量将会返回零向量。
   */
  public static normalize<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    const x = a.x;
    const y = a.y;
    let len = x * x + y * y;
    if (len > 0) {
      len = 1 / Math.sqrt(len);
      out.x = x * len;
      out.y = y * len;
    } else {
      out.x = 0;
      out.y = 0;
    }
    return out;
  }

  /**
   * @en Calculates the dot product of the vector
   * @zh 向量点积（数量积）
   */
  public static dot(a: IVec2Like, b: IVec2Like): number {
    return a.x * b.x + a.y * b.y;
  }

  /**
   * @en Calculates the cross product of the vector (2D cross product returns scalar)
   * @zh 向量叉积（向量积），二维向量的叉积返回标量
   */
  public static cross(a: IVec2Like, b: IVec2Like): number {
    return a.x * b.y - a.y * b.x;
  }

  /**
   * @en Calculates the linear interpolation between two vectors with a given ratio: A + t * (B - A)
   * @zh 逐元素向量线性插值： A + t * (B - A)
   */
  public static lerp<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like, t: number): Out {
    const x = a.x;
    const y = a.y;
    out.x = x + t * (b.x - x);
    out.y = y + t * (b.y - y);
    return out;
  }

  /**
   * @en Generates a uniformly distributed random vector points from center to the surface of the unit circle
   * @zh 生成一个在单位圆上均匀分布的随机向量
   * @param scale vector length
   */
  public static random<Out extends IVec2Like>(out: Out, scale: number = 1.0): Out {
    const r = Math.random() * 2.0 * Math.PI;
    out.x = Math.cos(r) * scale;
    out.y = Math.sin(r) * scale;
    return out;
  }

  /**
   * @en Create vector from angle (in radians)
   * @zh 从角度创建向量（弧度）
   */
  public static fromAngle<Out extends IVec2Like>(out: Out, angle: number, length: number = 1): Out {
    out.x = Math.cos(angle) * length;
    out.y = Math.sin(angle) * length;
    return out;
  }

  /**
   * @en Gets the string representation of the given vector
   * @zh 返回向量的字符串表示
   */
  public static str(a: IVec2Like): string {
    return `Vec2(${a.x}, ${a.y})`;
  }

  /**
   * @en Converts the given vector to an array
   * @zh 向量转数组
   * @param ofs Array Start Offset
   */
  public static toArray<Out extends IWritableArrayLike<number>>(out: Out, v: IVec2Like, ofs: number = 0): Out {
    out[ofs + 0] = v.x;
    out[ofs + 1] = v.y;
    return out;
  }

  /**
   * @en Converts the given array to a vector
   * @zh 数组转向量
   * @param ofs Array Start Offset
   */
  public static fromArray<Out extends IVec2Like>(out: Out, arr: IWritableArrayLike<number>, ofs: number = 0): Out {
    out.x = arr[ofs + 0];
    out.y = arr[ofs + 1];
    return out;
  }

  /**
   * @en Check the equality of the two given vectors
   * @zh 向量等价判断
   */
  public static strictEquals(a: IVec2Like, b: IVec2Like): boolean {
    return a.x === b.x && a.y === b.y;
  }

  /**
   * @en Check whether the two given vectors are approximately equivalent
   * @zh 排除浮点数误差的向量近似等价判断
   */
  public static equals(a: IVec2Like, b: IVec2Like, epsilon: number = EPSILON): boolean {
    return (
      Math.abs(a.x - b.x) <= epsilon * Math.max(1.0, Math.abs(a.x), Math.abs(b.x)) &&
      Math.abs(a.y - b.y) <= epsilon * Math.max(1.0, Math.abs(a.y), Math.abs(b.y))
    );
  }

  /**
   * @en Calculates the radian angle between two vectors, returns zero if either vector is a zero vector.
   * @zh 求两向量夹角弧度，任意一个向量是零向量则返回零。
   */
  public static angle(a: IVec2Like, b: IVec2Like): number {
    const magSqr1 = a.x * a.x + a.y * a.y;
    const magSqr2 = b.x * b.x + b.y * b.y;

    if (magSqr1 === 0 || magSqr2 === 0) {
      return 0.0;
    }

    const dot = a.x * b.x + a.y * b.y;
    let cosine = dot / Math.sqrt(magSqr1 * magSqr2);
    cosine = Math.max(-1.0, Math.min(1.0, cosine));
    return Math.acos(cosine);
  }

  /**
   * @en Reflects a vector off the plane defined by a normal
   * @zh 根据给定法线反射向量
   */
  public static reflect<Out extends IVec2Like>(out: Out, vector: IVec2Like, normal: IVec2Like): Out {
    const dot = vector.x * normal.x + vector.y * normal.y;
    out.x = vector.x - 2 * dot * normal.x;
    out.y = vector.y - 2 * dot * normal.y;
    return out;
  }

  /**
   * @en Returns perpendicular vector (rotated 90 degrees counter-clockwise)
   * @zh 返回垂直向量（逆时针旋转90度）
   */
  public static perpendicular<Out extends IVec2Like>(out: Out, a: IVec2Like): Out {
    out.x = -a.y;
    out.y = a.x;
    return out;
  }

  /**
   * @en Rotates a vector by the given angle
   * @zh 将向量旋转指定弧度
   */
  public static rotate<Out extends IVec2Like>(out: Out, a: IVec2Like, radians: number): Out {
    const x = a.x;
    const y = a.y;
    const sin = Math.sin(radians);
    const cos = Math.cos(radians);
    out.x = cos * x - sin * y;
    out.y = sin * x + cos * y;
    return out;
  }

  /**
   * @en Projects vector a onto vector b
   * @zh 计算向量 a 在向量 b 上的投影
   */
  public static project<Out extends IVec2Like>(out: Out, a: IVec2Like, b: IVec2Like): Out {
    const scalar = (a.x * b.x + a.y * b.y) / (b.x * b.x + b.y * b.y);
    out.x = b.x * scalar;
    out.y = b.y * scalar;
    return out;
  }

  /**
   * @en Clamps a vector between min and max vectors
   * @zh 将向量限制在最小和最大向量之间
   */
  public static clamp<Out extends IVec2Like>(out: Out, value: IVec2Like, min: IVec2Like, max: IVec2Like): Out {
    out.x = Math.max(min.x, Math.min(max.x, value.x));
    out.y = Math.max(min.y, Math.min(max.y, value.y));
    return out;
  }

  // === 实例属性 ===

  /**
   * @en x component.
   * @zh x 分量。
   */
  public x: number;

  /**
   * @en y component.
   * @zh y 分量。
   */
  public y: number;

  // === 构造函数 ===

  constructor(other: IVec2Like);
  constructor(x?: number, y?: number);
  constructor(x?: number | IVec2Like, y?: number) {
    if (typeof x === 'object') {
      this.x = x.x;
      this.y = x.y;
    } else {
      this.x = x || 0;
      this.y = y || 0;
    }
  }

  // === 实例方法（修改自身，返回 this）===

  /**
   * @en clone a Vec2 value
   * @zh 克隆当前向量。
   */
  public clone(): Vec2 {
    return new Vec2(this.x, this.y);
  }

  /**
   * @en Set the current vector value with the given vector.
   * @zh 设置当前向量使其与指定向量相等。
   */
  public set(other: IVec2Like): this;
  public set(x: number, y: number): this;
  public set(x?: number | IVec2Like, y?: number): this {
    if (typeof x === 'object') {
      this.x = x.x;
      this.y = x.y;
    } else {
      this.x = x || 0;
      this.y = y || 0;
    }
    return this;
  }

  /**
   * @en Check whether the vector approximately equals another one.
   * @zh 判断当前向量是否在误差范围内与指定向量相等。
   */
  public equals(other: IVec2Like, epsilon: number = EPSILON): boolean {
    return (
      Math.abs(this.x - other.x) <= epsilon * Math.max(1.0, Math.abs(this.x), Math.abs(other.x)) &&
      Math.abs(this.y - other.y) <= epsilon * Math.max(1.0, Math.abs(this.y), Math.abs(other.y))
    );
  }

  /**
   * @en Check whether the vector approximately equals another one.
   * @zh 判断当前向量是否在误差范围内与指定分量的向量相等。
   */
  public equals2f(x: number, y: number, epsilon: number = EPSILON): boolean {
    return (
      Math.abs(this.x - x) <= epsilon * Math.max(1.0, Math.abs(this.x), Math.abs(x)) &&
      Math.abs(this.y - y) <= epsilon * Math.max(1.0, Math.abs(this.y), Math.abs(y))
    );
  }

  /**
   * @en Check whether the current vector strictly equals another Vec2.
   * @zh 判断当前向量是否与指定向量相等。
   */
  public strictEquals(other: IVec2Like): boolean {
    return this.x === other.x && this.y === other.y;
  }

  /**
   * @en Check whether the current vector strictly equals another Vec2.
   * @zh 判断当前向量是否与指定分量的向量相等。
   */
  public strictEquals2f(x: number, y: number): boolean {
    return this.x === x && this.y === y;
  }

  /**
   * @en Transform to string with vector information.
   * @zh 返回当前向量的字符串表示。
   */
  public toString(): string {
    return `(${this.x.toFixed(2)}, ${this.y.toFixed(2)})`;
  }

  /**
   * @en Calculate linear interpolation result between this vector and another one with given ratio.
   * @zh 根据指定的插值比率，从当前向量到目标向量之间做插值。
   */
  public lerp(to: IVec2Like, ratio: number): this {
    const x = this.x;
    const y = this.y;
    this.x = x + ratio * (to.x - x);
    this.y = y + ratio * (to.y - y);
    return this;
  }

  /**
   * @en Clamp the vector between minInclusive and maxInclusive.
   * @zh 设置当前向量的值，使其各个分量都处于指定的范围内。
   */
  public clampf(minInclusive: IVec2Like, maxInclusive: IVec2Like): this {
    this.x = Math.max(minInclusive.x, Math.min(maxInclusive.x, this.x));
    this.y = Math.max(minInclusive.y, Math.min(maxInclusive.y, this.y));
    return this;
  }

  /**
   * @en Adds the current vector with another one and return this
   * @zh 向量加法。将当前向量与指定向量的相加
   */
  public add(other: IVec2Like): this {
    this.x += other.x;
    this.y += other.y;
    return this;
  }

  /**
   * @en Adds the current vector with another one and return this
   * @zh 向量加法。将当前向量与指定分量的向量相加
   */
  public add2f(x: number, y: number): this {
    this.x += x;
    this.y += y;
    return this;
  }

  /**
   * @en Subtracts one vector from this, and returns this.
   * @zh 向量减法。将当前向量减去指定向量
   */
  public subtract(other: IVec2Like): this {
    this.x -= other.x;
    this.y -= other.y;
    return this;
  }

  /**
   * @en Subtracts one vector from this, and returns this.
   * @zh 向量减法。将当前向量减去指定分量的向量
   */
  public subtract2f(x: number, y: number): this {
    this.x -= x;
    this.y -= y;
    return this;
  }

  /**
   * @en Multiplies the current vector with a number, and returns this.
   * @zh 向量数乘。将当前向量数乘指定标量
   */
  public multiplyScalar(scalar: number): this {
    this.x *= scalar;
    this.y *= scalar;
    return this;
  }

  /**
   * @en Multiplies the current vector with another one or a scalar and return this
   * @zh 向量乘法。将当前向量乘以指定向量或标量。
   */
  public multiply(other: IVec2Like): this;
  public multiply(scalar: number): this;
  public multiply(value: IVec2Like | number): this {
    if (typeof value === 'number') {
      this.x *= value;
      this.y *= value;
    } else {
      this.x *= value.x;
      this.y *= value.y;
    }
    return this;
  }

  /**
   * @en Multiplies the current vector with another one and return this
   * @zh 向量乘法。将当前向量与指定分量的向量相乘的结果赋值给当前向量。
   */
  public multiply2f(x: number, y: number): this {
    this.x *= x;
    this.y *= y;
    return this;
  }

  /**
   * @en Element-wisely divides this vector with another one or a scalar, and return this.
   * @zh 向量除法。将当前向量除以指定向量或标量。
   */
  public divide(other: IVec2Like): this;
  public divide(scalar: number): this;
  public divide(value: IVec2Like | number): this {
    if (typeof value === 'number') {
      this.x /= value;
      this.y /= value;
    } else {
      this.x /= value.x;
      this.y /= value.y;
    }
    return this;
  }

  /**
   * @en Element-wisely divides this vector with another one, and return this.
   * @zh 向量逐元素相除。将当前向量与指定分量的向量相除的结果赋值给当前向量。
   */
  public divide2f(x: number, y: number): this {
    this.x /= x;
    this.y /= y;
    return this;
  }

  /**
   * @en Sets each component of this vector with its negative value
   * @zh 将当前向量的各个分量取反
   */
  public negative(): this {
    this.x = -this.x;
    this.y = -this.y;
    return this;
  }

  /**
   * @en Calculates the dot product with another vector
   * @zh 向量点乘。
   */
  public dot(other: IVec2Like): number {
    return this.x * other.x + this.y * other.y;
  }

  /**
   * @en Calculates the cross product with another vector.
   * @zh 向量叉乘。
   */
  public cross(other: IVec2Like): number {
    return this.x * other.y - this.y * other.x;
  }

  /**
   * @en Returns the length of this vector.
   * @zh 计算向量的长度（模）。
   */
  public length(): number {
    return Math.sqrt(this.x * this.x + this.y * this.y);
  }

  /**
   * @en Returns the squared length of this vector.
   * @zh 计算向量长度（模）的平方。
   */
  public lengthSqr(): number {
    return this.x * this.x + this.y * this.y;
  }

  /**
   * @en Normalize the current vector.
   * @zh 将当前向量归一化。
   */
  public normalize(): this {
    const x = this.x;
    const y = this.y;
    let len = x * x + y * y;
    if (len > 0) {
      len = 1 / Math.sqrt(len);
      this.x *= len;
      this.y *= len;
    }
    return this;
  }

  /**
   * @en Calculates radian angle between two vectors, returns zero if either vector is a zero vector.
   * @zh 获取当前向量和指定向量之间的弧度。
   */
  public angle(other: IVec2Like): number {
    const magSqr1 = this.lengthSqr();
    const magSqr2 = other.x * other.x + other.y * other.y;

    if (magSqr1 === 0 || magSqr2 === 0) {
      return 0.0;
    }

    const dot = this.dot(other);
    let cosine = dot / Math.sqrt(magSqr1 * magSqr2);
    cosine = Math.max(-1.0, Math.min(1.0, cosine));
    return Math.acos(cosine);
  }

  /**
   * @en Get angle in radian between this and vector with direction.
   * @zh 获取当前向量和指定向量之间的有符号弧度。
   */
  public signAngle(other: IVec2Like): number {
    const cross = this.cross(other);
    const dot = this.dot(other);
    return Math.atan2(cross, dot);
  }

  /**
   * @en Rotates the current vector by an angle in radian value. Counterclockwise is the positive direction.
   * @zh 将当前向量进行旋转，逆时针为正方向。
   */
  public rotate(radians: number): this {
    const x = this.x;
    const y = this.y;
    const sin = Math.sin(radians);
    const cos = Math.cos(radians);
    this.x = cos * x - sin * y;
    this.y = sin * x + cos * y;
    return this;
  }

  /**
   * @en Projects the current vector on another one
   * @zh 计算当前向量在指定向量上的投影向量。
   */
  public project(other: IVec2Like): this {
    const scalar = this.dot(other) / (other.x * other.x + other.y * other.y);
    this.x = other.x * scalar;
    this.y = other.y * scalar;
    return this;
  }

  /**
   * @en Returns perpendicular vector (rotated 90 degrees counter-clockwise)
   * @zh 返回垂直向量（逆时针旋转90度）
   */
  public perpendicular(): this {
    const x = this.x;
    this.x = -this.y;
    this.y = x;
    return this;
  }

  /**
   * @en Converts the current Vec2 object to a JSON-serializable object
   * @zh 将当前向量转换为可序列化对象
   */
  public toJSON(): { x: number; y: number } {
    return { x: this.x, y: this.y };
  }

  /**
   * @en Reset this vector with the given x and y values (alias for set with numbers)
   * @zh 重置向量的分量值
   */
  public reset(x: number = 0, y: number = 0): this {
    this.x = x;
    this.y = y;
    return this;
  }

  /**
   * @en Negate this vector (alias for negative)
   * @zh 取反当前向量（negative 的别名）
   */
  public negate(): this {
    return this.negative();
  }

}

/**
 * @en Convenience method to create a new Vec2
 * @zh 创建 Vec2 的便捷方法
 */
export function v2(other: IVec2Like): Vec2;
export function v2(x?: number, y?: number): Vec2;
export function v2(x?: number | IVec2Like, y?: number): Vec2 {
  return new Vec2(x as any, y);
}

// === 向后兼容性别名 ===

/**
 * @en Alias for Vec2 (for backward compatibility)
 * @zh Vec2 的别名（向后兼容）
 */
export { Vec2 as Vector2 };

/**
 * @en Alias for IVec2Like (for backward compatibility)
 * @zh IVec2Like 的别名（向后兼容）
 */
export type IVector2 = IVec2Like;
