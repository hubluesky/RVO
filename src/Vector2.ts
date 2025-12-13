export interface IVector2 { x: number, y: number }

/**
 * 定义二维向量。
 */
export class Vector2 implements IVector2 {
    /**
     * 从指定的xy坐标构造并初始化二维向量。
     * @param x 二维向量的x坐标。
     * @param y 二维向量的y坐标。
     */
    public constructor(public x: number = 0, public y: number = 0) { }

    /**
     * 返回此向量的字符串表示。
     * @returns 此向量的字符串表示。
     */
    public toString(): string {
        return "(" + this.x + "," + this.y + ")";
    }

    /**
     * 计算指定二维向量的平方长度。
     * @returns 二维向量的平方长度。
     */
    public lengthSq(): number {
        return this.dot(this);
    }

    /**
     * 计算指定二维向量的长度。
     * @returns 二维向量的长度。
     */
    public length(): number {
        return Math.sqrt(this.lengthSq());
    }

    /**
     * 计算指定二维向量的归一化。
     * @returns 二维向量的归一化。
     */
    public normalize(): Vector2 {
        return this.multiply(1 / this.length());
    }

    public dot(other: IVector2): number {
        return this.x * other.x + this.y * other.y;
    }

    /**
     * 计算由指定二维向量组成的二维方阵的行列式。
     * @param other 二维方阵的底行。
     * @returns 二维方阵的行列式。
     */
    public cross(other: IVector2): number {
        return this.x * other.y - this.y * other.x;
    }

    public multiply(scalar: number): this {
        this.x = this.x * scalar;
        this.y = this.y * scalar;
        return this;
    }

    public divide(scalar: number): this {
        this.x = this.x / scalar;
        this.y = this.y / scalar;
        return this;
    }

    public add(other: IVector2): this {
        this.x = this.x + other.x;
        this.y = this.y + other.y;
        return this;
    }

    public subtract(other: IVector2): this {
        this.x = this.x - other.x;
        this.y = this.y - other.y;
        return this;
    }

    public reset(x: number = 0, y: number = 0): this {
        this.x = x;
        this.y = y;
        return this;
    }

    public set(other: IVector2): this {
        this.x = other.x;
        this.y = other.y;
        return this;
    }

    /**
     * 计算指定二维向量的取反。
     * @returns 指定二维向量的取反。
     */
    public negate(): Vector2 {
        this.x = -this.x;
        this.y = -this.y;
        return this;
    }

    public clone(): Vector2 {
        return new Vector2(this.x, this.y);
    }

    public static lengthSq(vector: IVector2): number {
        return Vector2.dot(vector, vector);
    }

    public static distanceSq(vector1: IVector2, vector2: IVector2): number {
        const x = vector1.x - vector2.x;
        const y = vector1.y - vector2.y;
        return x * x + y * y;
    }

    public static distance(vector1: IVector2, vector2: IVector2): number {
        return Math.sqrt(Vector2.distanceSq(vector1, vector2));
    }

    /**
     * 计算两个指定二维向量的向量和。
     * @param vector1 第一个二维向量。
     * @param vector2 第二个二维向量。
     * @param out 输出向量。
     * @returns 两个指定二维向量的向量和。
     */
    public static add(a: IVector2, b: IVector2, out: Vector2 = new Vector2()): Vector2 {
        out.x = a.x + b.x;
        out.y = a.y + b.y;
        return out;
    }

    /**
     * 计算两个指定二维向量的向量差。
     * @param vector1 第一个二维向量。
     * @param vector2 第二个二维向量。
     * @param out 输出向量。
     * @returns 两个指定二维向量的向量差。
     */
    public static subtract(a: IVector2, b: IVector2, out: Vector2 = new Vector2()): Vector2 {
        out.x = a.x - b.x;
        out.y = a.y - b.y;
        return out;
    }

    /**
     * 计算指定二维向量与指定标量值的标量乘法。
     * @param vector 二维向量。
     * @param scalar 标量值。
     * @param out 输出向量。
     * @returns 指定二维向量与指定标量值的标量乘法结果。
     */
    public static multiply(a: IVector2, scalar: number, out: Vector2 = new Vector2()): Vector2 {
        out.x = a.x * scalar;
        out.y = a.y * scalar;
        return out;
    }

    /**
     * 计算指定二维向量与指定标量值的标量除法。
     * @param vector 二维向量。
     * @param scalar 标量值。
     * @param out 输出向量。
     * @returns 指定二维向量与指定标量值的标量除法结果。
     */
    public static divide(a: IVector2, scalar: number, out: Vector2 = new Vector2()): Vector2 {
        out.x = a.x / scalar;
        out.y = a.y / scalar;
        return out;
    }

    /**
     * 计算两个指定二维向量的点积。
     * @param vector1 第一个二维向量。
     * @param vector2 第二个二维向量。
     * @returns 两个指定二维向量的点积。
     */
    public static dot(a: IVector2, b: IVector2): number {
        return a.x * b.x + a.y * b.y;
    }

    /**
     * 计算由指定二维向量组成的二维方阵的行列式。
     * @param vector1 二维方阵的顶行。
     * @param vector2 二维方阵的底行。
     * @returns 二维方阵的行列式。
     */
    public static cross(vector1: IVector2, vector2: IVector2): number {
        return vector1.x * vector2.y - vector1.y * vector2.x;
    }

    /**
     * 计算指定二维向量的归一化。
     * @param vector 要计算归一化的二维向量。
     * @returns 二维向量的归一化。
     */
    public static normalize(vector: IVector2, out: Vector2 = new Vector2): Vector2 {
        return Vector2.divide(vector, Math.sqrt(Vector2.lengthSq(vector)), out);
    }

    /**
     * 计算指定二维向量的取反。
     * @param vector 二维向量。
     * @param out 输出向量。
     * @returns 指定二维向量的取反。
     */
    public static negate(a: IVector2, out: Vector2 = new Vector2()): Vector2 {
        out.x = -a.x;
        out.y = -a.y;
        return out;
    }
}