import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * Property Semantics
 *
 * Extracts spatial information from elements that have a bounds property.
 *
 * Simple pass-through semantics for elements that already provide their bounds.
 *
 * **Perfect for:**
 * - Elements with pre-computed bounds
 * - Complex shapes with custom bounding volumes
 * - Cached spatial information
 *
 * @template TElement - Element type with bounds property
 * @template TBounds - Type of bounding volume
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
export class PropertySemantics<TElement extends { bounds: TBounds }, TBounds>
  implements IElementSemantics<TElement, TBounds> {

  /**
   * Extracts bounds from an element's bounds property
   * @param element - Element with bounds property
   * @returns Element's bounds
   */
  getBounds(element: TElement): TBounds {
    return element.bounds;
  }
}
