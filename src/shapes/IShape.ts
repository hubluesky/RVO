import { IVec2Like } from '../../packages/core/src/primitives/Vector2';
import { AABB2D } from '../../packages/core/src/primitives/AABB2D';

export enum ShapeType {
  Circle = 0,
  OBB = 1,      // Oriented Bounding Box
  Capsule2D = 2
}

/**
 * 所有形状的抽象接口
 *
 * 设计原则：
 * - 最小接口（只包含RVO算法需要的方法）
 * - 不可变性（形状属性通过Agent管理）
 * - 零GC（提供 out 参数版本）
 */
export interface IShape {
  /** 形状类型（用于快速类型判断，避免 instanceof） */
  readonly type: ShapeType;

  /** 计算包围圆半径（用于粗筛） */
  getBoundingRadius(): number;

  /**
   * 获取AABB包围盒（用于空间索引）
   * @param position - 形状位置
   * @param rotation - 形状旋转（弧度）
   */
  getAABB(position: IVec2Like, rotation: number): AABB2D;

  /**
   * 获取AABB包围盒（零GC版本，写入预分配对象）
   * @param position - 形状位置
   * @param rotation - 形状旋转（弧度）
   * @param out - 输出AABB的4个值 [minX, minY, maxX, maxY]
   */
  getAABBValues(position: IVec2Like, rotation: number, out: Float32Array): void;

  /** 克隆形状（用于对象池） */
  clone(): IShape;
}
