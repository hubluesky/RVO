import { IVec2Like } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * 圆形语义
 *
 * 从具有 position 和 radius 属性的元素中提取空间信息
 *
 * **适用场景：**
 * - RVO2 代理
 * - 粒子
 * - 简单游戏对象（敌人、拾取物等）
 * - 2D 游戏中的圆形实体
 *
 * @template TElement - 具有 position: IVector2 和 radius: number 的元素类型
 *
 * @example
 * ```typescript
 * interface Agent {
 *   position: IVector2;
 *   radius: number;
 * }
 *
 * const semantics = new CircleSemantics<Agent>();
 * const index = new KdTree2D(semantics);
 * ```
 */
export class CircleSemantics<TElement extends { position: IVec2Like; radius: number }>
  implements IElementSemantics<TElement, AABB2D> {

  /**
   * 从圆形元素提取 AABB 边界
   * @param element - 具有 position 和 radius 的元素
   * @returns 包围圆形的 AABB
   */
  getBounds(element: TElement): AABB2D {
    return AABB2D.fromCircle(element.position, element.radius);
  }

  /**
   * 从圆形元素提取位置
   * @param element - 具有 position 的元素
   * @returns 元素的位置
   */
  getPosition(element: TElement): IVec2Like {
    return element.position;
  }

  /**
   * 从圆形元素提取半径
   * @param element - 具有 radius 的元素
   * @returns 元素的半径
   */
  getRadius(element: TElement): number {
    return element.radius;
  }
}
