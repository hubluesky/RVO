import { IVector2 } from '../primitives/Vector2';
import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * Function Semantics
 *
 * Extracts spatial information using custom functions.
 *
 * Most flexible semantics implementation - use when elements don't fit
 * standard patterns or when you need custom logic.
 *
 * @template TElement - Arbitrary element type
 * @template TBounds - Type of bounding volume
 *
 * @example
 * ```typescript
 * // Custom element type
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
   * Creates function-based semantics
   * @param boundsGetter - Function to extract bounds
   * @param positionGetter - Optional function to extract position
   */
  constructor(
    private readonly boundsGetter: (element: TElement) => TBounds,
    private readonly positionGetter?: (element: TElement) => IVector2
  ) {}

  /**
   * Extracts bounds using the provided function
   * @param element - Element to extract bounds from
   * @returns Bounds from boundsGetter function
   */
  getBounds(element: TElement): TBounds {
    return this.boundsGetter(element);
  }

  /**
   * Extracts position using the provided function (if any)
   * @param element - Element to extract position from
   * @returns Position from positionGetter function, or undefined
   */
  getPosition(element: TElement): IVector2 | undefined {
    return this.positionGetter?.(element);
  }
}
