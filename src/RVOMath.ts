import { IVec2Like, Vec2 } from "../packages/core/src/primitives/Vector2";

const __vec_temp1 = new Vec2();
const __vec_temp2 = new Vec2();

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
    public static distSqPointLineSegment(vector1: IVec2Like, vector2: IVec2Like, vector3: IVec2Like): number {
        const vt1 = Vec2.subtract(__vec_temp1, vector3, vector1);
        let vt2 = Vec2.subtract(__vec_temp2, vector2, vector1);
        const r = Vec2.dot(vt1, vt2) / vt2.lengthSqr();
        if (r < 0) return vt1.lengthSqr();
        if (r > 1) return Vec2.subtract(__vec_temp1, vector3, vector2).lengthSqr();
        vt2 = Vec2.multiplyScalar(__vec_temp2, vt2, r);
        vt2 = Vec2.add(__vec_temp2, vector1, vt2);
        return Vec2.subtract(__vec_temp2, vector3, vt2).lengthSqr();
    }

    /**
     * 计算从连接指定点的线到指定点的有符号距离。
     * @param a 线上的第一个点。
     * @param b 线上的第二个点。
     * @param c 要计算有符号距离的点。
     * @returns 当点c位于线ab左侧时为正值。
     */
    public static leftOf(a: IVec2Like, b: IVec2Like, c: IVec2Like): number {
        return Vec2.cross(Vec2.subtract(__vec_temp1, a, c), Vec2.subtract(__vec_temp2, b, a));
    }
}