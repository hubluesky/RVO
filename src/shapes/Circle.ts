import { IVec2Like } from '../../packages/core/src/primitives/Vector2';
import { AABB2D } from '../../packages/core/src/primitives/AABB2D';
import { IShape, ShapeType } from './IShape';

/**
 * 圆形形状
 */
export class CircleShape implements IShape {
  public readonly type = ShapeType.Circle;

  constructor(public readonly radius: number) {
    if (radius <= 0) {
      throw new Error('Circle radius must be positive');
    }
  }

  getBoundingRadius(): number {
    return this.radius;
  }

  getAABB(position: IVec2Like, rotation: number): AABB2D {
    // 圆形忽略 rotation 参数
    return new AABB2D(
      position.x - this.radius,
      position.y - this.radius,
      position.x + this.radius,
      position.y + this.radius
    );
  }

  getAABBValues(position: IVec2Like, rotation: number, out: Float32Array): void {
    out[0] = position.x - this.radius;
    out[1] = position.y - this.radius;
    out[2] = position.x + this.radius;
    out[3] = position.y + this.radius;
  }

  clone(): CircleShape {
    return new CircleShape(this.radius);
  }
}
