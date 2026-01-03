import { IVec2Like, Vec2 } from './Vector2';
import { AABB2D } from './AABB2D';
import { Circle2D } from './Circle2D';

/**
 * 射线投射命中信息
 */
export interface RaycastHit {
  /** 沿射线发生命中的距离 */
  readonly distance: number;

  /** 命中点的世界位置 */
  readonly point: Vec2;

  /** 命中点的表面法线 */
  readonly normal: Vec2;
}

/**
 * 二维射线
 *
 * 表示从原点开始并沿某个方向延伸的无限射线
 *
 * @example
 * ```typescript
 * const ray = new Ray2D(new Vec2(0, 0), new Vec2(1, 0));
 * const point = ray.getPoint(5); // (5, 0)
 * const hit = ray.intersectAABB(new AABB2D(3, -1, 7, 1));
 * if (hit) {
 *   console.log(`Hit at distance ${hit.distance}`);
 * }
 * ```
 */
export class Ray2D {
  /**
   * 创建一个新射线
   * @param origin - 射线起点
   * @param direction - 射线方向（将被归一化）
   */
  constructor(
    public readonly origin: Vec2,
    public readonly direction: Vec2
  ) {
    // 归一化方向
    const len = direction.length();
    if (len < 1e-10) {
      throw new Error('Ray direction must be non-zero');
    }
    this.direction = new Vec2(direction.x / len, direction.y / len);
  }

  /**
   * 获取射线上给定距离处的点
   * @param distance - 从原点的距离
   * @returns 给定距离处的点
   */
  getPoint(distance: number): Vec2 {
    return new Vec2(
      this.origin.x + this.direction.x * distance,
      this.origin.y + this.direction.y * distance
    );
  }

  /**
   * 此射线与 AABB 相交检测
   *
   * 使用平板法进行高效的 AABB-射线相交检测
   *
   * @param aabb - 要测试的 AABB
   * @returns 命中信息，如果没有相交则返回 null
   */
  intersectAABB(aabb: AABB2D): RaycastHit | null {
    // 平板法
    let tmin = 0;
    let tmax = Infinity;
    let normalAxis: 'x' | 'y' | null = null;
    let normalSign = 1;

    // X 轴
    if (Math.abs(this.direction.x) > 1e-10) {
      const invDirX = 1 / this.direction.x;
      let t1 = (aabb.minX - this.origin.x) * invDirX;
      let t2 = (aabb.maxX - this.origin.x) * invDirX;

      if (t1 > t2) {
        [t1, t2] = [t2, t1];
      }

      if (t1 > tmin) {
        tmin = t1;
        normalAxis = 'x';
        normalSign = this.direction.x > 0 ? -1 : 1;
      }
      tmax = Math.min(tmax, t2);

      if (tmin > tmax) return null;
    } else {
      // 射线平行于 X 轴
      if (this.origin.x < aabb.minX || this.origin.x > aabb.maxX) {
        return null;
      }
    }

    // Y 轴
    if (Math.abs(this.direction.y) > 1e-10) {
      const invDirY = 1 / this.direction.y;
      let t1 = (aabb.minY - this.origin.y) * invDirY;
      let t2 = (aabb.maxY - this.origin.y) * invDirY;

      if (t1 > t2) {
        [t1, t2] = [t2, t1];
      }

      if (t1 > tmin) {
        tmin = t1;
        normalAxis = 'y';
        normalSign = this.direction.y > 0 ? -1 : 1;
      }
      tmax = Math.min(tmax, t2);

      if (tmin > tmax) return null;
    } else {
      // 射线平行于 Y 轴
      if (this.origin.y < aabb.minY || this.origin.y > aabb.maxY) {
        return null;
      }
    }

    // 存在相交
    if (tmin < 0) {
      // 射线原点在 AABB 内部
      return null;
    }

    const point = this.getPoint(tmin);
    const normal = normalAxis === 'x'
      ? new Vec2(normalSign, 0)
      : new Vec2(0, normalSign);

    return {
      distance: tmin,
      point,
      normal
    };
  }

  /**
   * 此射线与圆形相交检测
   *
   * @param circle - 要测试的圆形
   * @returns 命中信息，如果没有相交则返回 null
   */
  intersectCircle(circle: Circle2D): RaycastHit | null {
    // 从射线原点到圆心的向量
    const ocX = this.origin.x - circle.center.x;
    const ocY = this.origin.y - circle.center.y;

    // 二次方程系数：at^2 + bt + c = 0
    const a = Vec2.dot(this.direction, this.direction); // 应该为 1（已归一化）
    const b = 2 * (ocX * this.direction.x + ocY * this.direction.y);
    const c = ocX * ocX + ocY * ocY - circle.radius * circle.radius;

    // 判别式
    const discriminant = b * b - 4 * a * c;

    if (discriminant < 0) {
      // 没有相交
      return null;
    }

    // 两个解（进入点和退出点）
    const sqrtDiscriminant = Math.sqrt(discriminant);
    const t1 = (-b - sqrtDiscriminant) / (2 * a);
    const t2 = (-b + sqrtDiscriminant) / (2 * a);

    // 我们需要最近的正 t 值
    let t: number;
    if (t1 >= 0) {
      t = t1; // 进入点
    } else if (t2 >= 0) {
      t = t2; // 射线原点在圆内，使用退出点
    } else {
      // 两个相交点都在射线原点之后
      return null;
    }

    const point = this.getPoint(t);
    const normalX = point.x - circle.center.x;
    const normalY = point.y - circle.center.y;
    const normalLen = Math.sqrt(normalX * normalX + normalY * normalY);
    const normal = normalLen > 0
      ? new Vec2(normalX / normalLen, normalY / normalLen)
      : new Vec2(1, 0);

    return {
      distance: t,
      point,
      normal
    };
  }

  /**
   * 测试此射线是否与 AABB 相交（比完整相交检测更快）
   * @param aabb - 要测试的 AABB
   * @param maxDistance - 最大射线距离（默认：Infinity）
   * @returns 如果射线在 maxDistance 内与 AABB 相交则返回 true
   */
  intersectsAABB(aabb: AABB2D, maxDistance: number = Infinity): boolean {
    const hit = this.intersectAABB(aabb);
    return hit !== null && hit.distance <= maxDistance;
  }

  /**
   * 测试此射线是否与圆形相交（比完整相交检测更快）
   * @param circle - 要测试的圆形
   * @param maxDistance - 最大射线距离（默认：Infinity）
   * @returns 如果射线在 maxDistance 内与圆形相交则返回 true
   */
  intersectsCircle(circle: Circle2D, maxDistance: number = Infinity): boolean {
    const hit = this.intersectCircle(circle);
    return hit !== null && hit.distance <= maxDistance;
  }

  // === 工具方法 ===

  /**
   * 创建此射线的副本
   * @returns 具有相同属性的新射线
   */
  clone(): Ray2D {
    return new Ray2D(this.origin.clone(), this.direction.clone());
  }

  /**
   * 返回此射线的字符串表示
   * @returns 格式为 "Ray(origin, direction)" 的字符串
   */
  toString(): string {
    return `Ray(origin: ${this.origin.toString()}, dir: ${this.direction.toString()})`;
  }

  /**
   * 将此射线转换为普通对象
   * @returns 具有 origin 和 direction 属性的对象
   */
  toJSON(): { origin: { x: number; y: number }; direction: { x: number; y: number } } {
    return {
      origin: this.origin.toJSON(),
      direction: this.direction.toJSON()
    };
  }
}
