import { IVector2 } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * 点语义
 *
 * 从仅具有 position 属性的元素中提取空间信息
 *
 * 为点创建一个微小的 AABB 以保证空间索引兼容性
 *
 * **适用场景：**
 * - 寻路节点
 * - 路径点
 * - 点云
 * - 位置标记
 *
 * @template TElement - 具有 position: IVector2 的元素类型
 *
 * @example
 * ```typescript
 * interface Waypoint {
 *   position: IVector2;
 *   name: string;
 * }
 *
 * const semantics = new PointSemantics<Waypoint>();
 * const index = new KdTree2D(semantics);
 * ```
 */
export class PointSemantics<TElement extends { position: IVector2 }>
  implements IElementSemantics<TElement, AABB2D> {

  /** 点 AABB 的微小尺寸，以确保数值稳定性 */
  private static readonly POINT_SIZE = 0.001;

  /**
   * 从点元素提取 AABB 边界
   *
   * 创建以点为中心的微小 AABB
   *
   * @param element - 具有 position 的元素
   * @returns 点周围的微小 AABB
   */
  getBounds(element: TElement): AABB2D {
    const p = element.position;
    const s = PointSemantics.POINT_SIZE;
    return new AABB2D(p.x - s, p.y - s, p.x + s, p.y + s);
  }

  /**
   * 从点元素提取位置
   * @param element - 具有 position 的元素
   * @returns 元素的位置
   */
  getPosition(element: TElement): IVector2 {
    return element.position;
  }

  /**
   * 点元素的半径
   * @param element - 点元素
   * @returns 0（点没有半径）
   */
  getRadius(element: TElement): number {
    return 0;
  }
}
