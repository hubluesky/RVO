import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * 属性语义
 *
 * 从具有 bounds 属性的元素中提取空间信息
 *
 * 适用于已提供边界的元素的简单直通语义
 *
 * **适用场景：**
 * - 具有预计算边界的元素
 * - 具有自定义边界体的复杂形状
 * - 缓存的空间信息
 *
 * @template TElement - 具有 bounds 属性的元素类型
 * @template TBounds - 边界体的类型
 *
 * @example
 * ```typescript
 * interface GameObject {
 *   bounds: AABB2D;
 *   sprite: Sprite;
 * }
 *
 * const semantics = new PropertySemantics<GameObject, AABB2D>();
 * const index = new KdTree2D(semantics);
 * ```
 */
export class PropertySemantics<TElement extends { bounds: TBounds; radius: number }, TBounds>
  implements IElementSemantics<TElement, TBounds> {

  /**
   * 从元素的 bounds 属性提取边界
   * @param element - 具有 bounds 属性的元素
   * @returns 元素的边界
   */
  getBounds(element: TElement): TBounds {
    return element.bounds;
  }

  /**
   * 从元素的 radius 属性提取半径
   * @param element - 具有 radius 属性的元素
   * @returns 元素的半径
   */
  getRadius(element: TElement): number {
    return element.radius;
  }
}
