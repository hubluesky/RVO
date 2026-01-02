import { IVec2Like, Vec2 } from '../../packages/core/src/primitives/Vector2';
import { AABB2D } from '../../packages/core/src/primitives/AABB2D';
import { IShape, ShapeType } from './IShape';

/**
 * 2D胶囊体（两个半圆+矩形）
 *
 * 定义：沿局部Y轴延伸，两端半圆形
 */
export class Capsule2DShape implements IShape {
  public readonly type = ShapeType.Capsule2D;

  /** 胶囊半径 */
  public readonly radius: number;

  /** 胶囊半长度（不含半圆） */
  public readonly halfLength: number;

  /** 缓存的包围半径 */
  private readonly _boundingRadius: number;

  constructor(radius: number, halfLength: number) {
    if (radius <= 0) {
      throw new Error('Capsule radius must be positive');
    }
    if (halfLength < 0) {
      throw new Error('Capsule halfLength cannot be negative');
    }

    this.radius = radius;
    this.halfLength = halfLength;
    this._boundingRadius = radius + halfLength;
  }

  getBoundingRadius(): number {
    return this._boundingRadius;
  }

  getAABB(position: IVec2Like, rotation: number): AABB2D {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);

    // 两个端点（沿局部Y轴）
    const p1x = position.x - this.halfLength * sin;
    const p1y = position.y + this.halfLength * cos;
    const p2x = position.x + this.halfLength * sin;
    const p2y = position.y - this.halfLength * cos;

    return new AABB2D(
      Math.min(p1x, p2x) - this.radius,
      Math.min(p1y, p2y) - this.radius,
      Math.max(p1x, p2x) + this.radius,
      Math.max(p1y, p2y) + this.radius
    );
  }

  getAABBValues(position: IVec2Like, rotation: number, out: Float32Array): void {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);

    const p1x = position.x - this.halfLength * sin;
    const p1y = position.y + this.halfLength * cos;
    const p2x = position.x + this.halfLength * sin;
    const p2y = position.y - this.halfLength * cos;

    out[0] = Math.min(p1x, p2x) - this.radius;
    out[1] = Math.min(p1y, p2y) - this.radius;
    out[2] = Math.max(p1x, p2x) + this.radius;
    out[3] = Math.max(p1y, p2y) + this.radius;
  }

  clone(): Capsule2DShape {
    return new Capsule2DShape(this.radius, this.halfLength);
  }

  /**
   * 获取胶囊的中心轴线段端点（世界坐标）
   * 零GC版本
   *
   * @param position 中心位置
   * @param rotation 旋转角度
   * @param outP1 输出端点1
   * @param outP2 输出端点2
   */
  getEndpointsTo(position: IVec2Like, rotation: number, outP1: Vec2, outP2: Vec2): void {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);

    outP1.x = position.x - this.halfLength * sin;
    outP1.y = position.y + this.halfLength * cos;
    outP2.x = position.x + this.halfLength * sin;
    outP2.y = position.y - this.halfLength * cos;
  }
}
