import { IVector2 } from '../primitives/Vector2';
import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * 函数语义
 *
 * 使用自定义函数提取空间信息
 *
 * 最灵活的语义实现 - 当元素不符合标准模式或需要自定义逻辑时使用
 *
 * @template TElement - 任意元素类型
 * @template TBounds - 边界体的类型
 *
 * @example
 * ```typescript
 * // 自定义元素类型
 * interface Entity {
 *   x: number;
 *   y: number;
 *   size: number;
 * }
 *
 * const semantics = new FunctionSemantics<Entity, AABB2D>(
 *   (entity) => AABB2D.fromCenterSize(
 *     new Vector2(entity.x, entity.y),
 *     new Vector2(entity.size, entity.size)
 *   ),
 *   (entity) => new Vector2(entity.x, entity.y)
 * );
 * ```
 */
export class FunctionSemantics<TElement, TBounds>
  implements IElementSemantics<TElement, TBounds> {

  /**
   * 创建基于函数的语义
   * @param boundsGetter - 提取边界的函数
   * @param positionGetter - 提取位置的可选函数
   * @param radiusGetter - 提取半径的可选函数
   */
  constructor(
    private readonly boundsGetter: (element: TElement) => TBounds,
    private readonly positionGetter?: (element: TElement) => IVector2,
    private readonly radiusGetter?: (element: TElement) => number
  ) {}

  /**
   * 使用提供的函数提取边界
   * @param element - 要提取边界的元素
   * @returns 来自 boundsGetter 函数的边界
   */
  getBounds(element: TElement): TBounds {
    return this.boundsGetter(element);
  }

  /**
   * 使用提供的函数提取位置（如果有）
   * @param element - 要提取位置的元素
   * @returns 来自 positionGetter 函数的位置，或 undefined
   */
  getPosition(element: TElement): IVector2 | undefined {
    return this.positionGetter?.(element);
  }

  /**
   * 使用提供的函数提取半径
   * @param element - 要提取半径的元素
   * @returns 来自 radiusGetter 函数的半径，如果未提供则返回 0
   */
  getRadius(element: TElement): number {
    return this.radiusGetter?.(element) ?? 0;
  }
}
