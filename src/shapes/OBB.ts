import { IVec2Like, Vec2 } from '../../packages/core/src/primitives/Vector2';
import { AABB2D } from '../../packages/core/src/primitives/AABB2D';
import { IShape, ShapeType } from './IShape';

/**
 * 有向包围盒（Oriented Bounding Box）
 *
 * 本地空间：中心在原点，未旋转时X轴对齐
 */
export class OBBShape implements IShape {
  public readonly type = ShapeType.OBB;
  public readonly halfWidth: number;
  public readonly halfHeight: number;
  private readonly _boundingRadius: number;

  constructor(halfWidth: number, halfHeight: number) {
    if (halfWidth <= 0 || halfHeight <= 0) {
      throw new Error('OBB dimensions must be positive');
    }

    this.halfWidth = halfWidth;
    this.halfHeight = halfHeight;
    // 包围圆半径 = 对角线长度的一半
    this._boundingRadius = Math.sqrt(
      halfWidth * halfWidth + halfHeight * halfHeight
    );
  }

  getBoundingRadius(): number {
    return this._boundingRadius;
  }

  getAABB(position: IVec2Like, rotation: number): AABB2D {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);

    // 旋转半边向量的投影
    const wx = Math.abs(this.halfWidth * cos) + Math.abs(this.halfHeight * sin);
    const wy = Math.abs(this.halfWidth * sin) + Math.abs(this.halfHeight * cos);

    return new AABB2D(
      position.x - wx,
      position.y - wy,
      position.x + wx,
      position.y + wy
    );
  }

  getAABBValues(position: IVec2Like, rotation: number, out: Float32Array): void {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);

    const wx = Math.abs(this.halfWidth * cos) + Math.abs(this.halfHeight * sin);
    const wy = Math.abs(this.halfWidth * sin) + Math.abs(this.halfHeight * cos);

    out[0] = position.x - wx;
    out[1] = position.y - wy;
    out[2] = position.x + wx;
    out[3] = position.y + wy;
  }

  clone(): OBBShape {
    return new OBBShape(this.halfWidth, this.halfHeight);
  }

  /**
   * 获取旋转后的4个顶点（世界坐标，逆时针顺序）
   * 零GC版本：结果写入预分配数组
   *
   * @param position 中心位置
   * @param rotation 旋转角度（弧度）
   * @param out Float32Array[8] - [x0,y0, x1,y1, x2,y2, x3,y3]
   */
  getVerticesTo(position: IVec2Like, rotation: number, out: Float32Array): void {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);

    // 本地坐标偏移
    const hw = this.halfWidth;
    const hh = this.halfHeight;

    // 左下 (-hw, -hh)
    out[0] = position.x + (-hw) * cos - (-hh) * sin;
    out[1] = position.y + (-hw) * sin + (-hh) * cos;
    // 右下 (hw, -hh)
    out[2] = position.x + hw * cos - (-hh) * sin;
    out[3] = position.y + hw * sin + (-hh) * cos;
    // 右上 (hw, hh)
    out[4] = position.x + hw * cos - hh * sin;
    out[5] = position.y + hw * sin + hh * cos;
    // 左上 (-hw, hh)
    out[6] = position.x + (-hw) * cos - hh * sin;
    out[7] = position.y + (-hw) * sin + hh * cos;
  }

  /**
   * 获取局部坐标轴（世界坐标）
   * 零GC版本
   *
   * @param rotation 旋转角度
   * @param outAxisX 输出X轴方向
   * @param outAxisY 输出Y轴方向
   */
  getAxesTo(rotation: number, outAxisX: Vec2, outAxisY: Vec2): void {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);

    outAxisX.x = cos;
    outAxisX.y = sin;
    outAxisY.x = -sin;
    outAxisY.y = cos;
  }
}
