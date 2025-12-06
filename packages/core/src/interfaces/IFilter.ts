/**
 * Filter Interface
 *
 * Enables selective filtering of spatial query results.
 * Inspired by Unity's LayerMask system.
 *
 * @template TElement - The type of element being filtered
 *
 * @example
 * ```typescript
 * // Filter by predicate
 * const enemyFilter = new PredicateFilter<Agent>(agent => agent.isEnemy);
 *
 * // Filter by layer (Unity-style)
 * const layerFilter = new LayerMaskFilter(myLayer, layerMasks);
 *
 * // Combine filters
 * const combined = new CompositeFilter([enemyFilter, distanceFilter]);
 * ```
 */
export interface IFilter<TElement> {
  /**
   * Tests whether an element should be included in query results
   *
   * @param element - The element to test
   * @returns True if element should be included, false to exclude
   */
  test(element: TElement): boolean;
}
