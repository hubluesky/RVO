import { IVector2, Vector2 } from "./Vector2";

const __vec_temp1 = new Vector2();
const __vec_temp2 = new Vector2();

/**
 * 包含在多个类中使用的函数和常量。
 */
export class RVOMath {
    /**
     * 一个足够小的正数。
     */
    public static readonly RVO_EPSILON = 0.00001;

    /**
     * 计算浮点数的平方。
     * @param scalar 要计算平方的浮点数。
     * @returns 浮点数的平方。
     */
    public static sqr(scalar: number): number {
        return scalar * scalar;
    }

    /**
     * 计算从具有指定端点的线段到指定点的平方距离。
     * @param vector1 线段的第一个端点。
     * @param vector2 线段的第二个端点。
     * @param vector3 要计算平方距离的点。
     * @returns 从线段到点的平方距离。
     */
    public static distSqPointLineSegment(vector1: IVector2, vector2: IVector2, vector3: IVector2): number {
        const vt1 = Vector2.subtract(vector3, vector1, __vec_temp1);
        let vt2 = Vector2.subtract(vector2, vector1, __vec_temp2);
        const r = Vector2.dot(vt1, vt2) / vt2.lengthSq();
        if (r < 0) return vt1.lengthSq();
        if (r > 1) return Vector2.subtract(vector3, vector2, __vec_temp1).lengthSq();
        vt2 = Vector2.multiply(vt2, r, __vec_temp2);
        vt2 = Vector2.add(vector1, vt2, __vec_temp2);
        return Vector2.subtract(vector3, vt2, __vec_temp2).lengthSq();
    }

    /**
     * 计算从连接指定点的线到指定点的有符号距离。
     * @param a 线上的第一个点。
     * @param b 线上的第二个点。
     * @param c 要计算有符号距离的点。
     * @returns 当点c位于线ab左侧时为正值。
     */
    public static leftOf(a: IVector2, b: IVector2, c: IVector2): number {
        return Vector2.cross(Vector2.subtract(a, c, __vec_temp1), Vector2.subtract(b, a, __vec_temp2));
    }
}