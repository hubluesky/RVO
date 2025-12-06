import { IVector2 } from '../primitives/Vector2';

/**
 * Element Semantics Interface
 *
 * **KEY ABSTRACTION** - Enables framework-independent spatial indexing
 *
 * Defines how to extract spatial information from arbitrary element types.
 * Inspired by Unreal Engine's FOctreeSemantics pattern.
 *
 * This interface completely decouples the spatial index from the element type,
 * allowing the same spatial algorithms to work with agents, game objects,
 * particles, or any other spatially-indexed data.
 *
 * @template TElement - The type of element being indexed (completely arbitrary)
 * @template TBounds - The type of bounding volume (AABB2D, Circle2D, etc.)
 *
 * @example
 * ```typescript
 * // For RVO2 Agents with position and radius
 * class AgentSemantics implements IElementSemantics<Agent, AABB2D> {
 *   getBounds(agent: Agent): AABB2D {
 *     return AABB2D.fromCircle(agent.position, agent.radius);
 *   }
 *   getPosition(agent: Agent): IVector2 {
 *     return agent.position;
 *   }
 * }
 *
 * // For arbitrary game objects
 * class GameObjectSemantics implements IElementSemantics<GameObject, AABB2D> {
 *   getBounds(obj: GameObject): AABB2D {
 *     return obj.bounds;
 *   }
 * }
 * ```
 */
export interface IElementSemantics<TElement, TBounds> {
  /**
   * Extracts the bounding volume from an element
   *
   * **PERFORMANCE CRITICAL** - This method is called frequently during
   * spatial queries and tree building!
   *
   * Recommendations:
   * - Return pre-computed or cached bounds when possible
   * - Avoid allocations inside this method
   * - Keep computation lightweight
   *
   * @param element - The element to extract bounds from
   * @returns The element's bounding volume
   */
  getBounds(element: TElement): TBounds;

  /**
   * Extracts the position (center point) from an element
   *
   * **OPTIONAL** - If not implemented, the spatial index will use the
   * center of the bounding volume returned by getBounds().
   *
   * Implement this method if:
   * - The element has an explicit position property
   * - Computing position is cheaper than computing bounds center
   * - You need precise position for k-nearest neighbor queries
   *
   * @param element - The element to extract position from
   * @returns The element's center position, or undefined to use bounds center
   */
  getPosition?(element: TElement): IVector2;

  /**
   * Checks if an element is still valid
   *
   * **OPTIONAL** - Used to handle deleted or invalidated elements that
   * are still in the spatial index.
   *
   * Implement this method if:
   * - Elements can be marked as deleted without removing from index
   * - Elements can become invalid during queries
   * - You have a validation mechanism (e.g., weak references)
   *
   * @param element - The element to validate
   * @returns True if element is valid, false if it should be skipped
   */
  isValid?(element: TElement): boolean;
}
