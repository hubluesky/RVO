import { IVector2 } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * Point Semantics
 *
 * Extracts spatial information from elements that only have a position property.
 *
 * Creates a tiny AABB around the point for spatial indexing compatibility.
 *
 * **Perfect for:**
 * - Pathfinding nodes
 * - Waypoints
 * - Point clouds
 * - Location markers
 *
 * @template TElement - Element type with position: IVector2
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

  /** Tiny size for point AABB to ensure numerical stability */
  private static readonly POINT_SIZE = 0.001;

  /**
   * Extracts AABB bounds from a point element
   *
   * Creates a tiny AABB centered on the point
   *
   * @param element - Element with position
   * @returns Tiny AABB around the point
   */
  getBounds(element: TElement): AABB2D {
    const p = element.position;
    const s = PointSemantics.POINT_SIZE;
    return new AABB2D(p.x - s, p.y - s, p.x + s, p.y + s);
  }

  /**
   * Extracts position from a point element
   * @param element - Element with position
   * @returns Element's position
   */
  getPosition(element: TElement): IVector2 {
    return element.position;
  }
}
