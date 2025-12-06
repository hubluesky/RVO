import { IVector2 } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { IElementSemantics } from '../interfaces/IElementSemantics';

/**
 * Circle Semantics
 *
 * Extracts spatial information from elements that have position and radius properties.
 *
 * **Perfect for:**
 * - RVO2 Agents
 * - Particles
 * - Simple game objects (enemies, pickups, etc.)
 * - Circular entities in 2D games
 *
 * @template TElement - Element type with position: IVector2 and radius: number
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
export class CircleSemantics<TElement extends { position: IVector2; radius: number }>
  implements IElementSemantics<TElement, AABB2D> {

  /**
   * Extracts AABB bounds from a circular element
   * @param element - Element with position and radius
   * @returns AABB enclosing the circle
   */
  getBounds(element: TElement): AABB2D {
    return AABB2D.fromCircle(element.position, element.radius);
  }

  /**
   * Extracts position from a circular element
   * @param element - Element with position
   * @returns Element's position
   */
  getPosition(element: TElement): IVector2 {
    return element.position;
  }
}
