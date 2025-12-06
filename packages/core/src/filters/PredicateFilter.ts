import { IFilter } from '../interfaces/IFilter';

/**
 * Predicate Filter
 *
 * Filters elements using a custom predicate function.
 *
 * Most flexible filter - use any custom logic.
 *
 * @template TElement - Element type
 *
 * @example
 * ```typescript
 * // Filter for enemies only
 * const enemyFilter = new PredicateFilter<Agent>(agent => agent.isEnemy);
 *
 * // Filter by distance
 * const nearFilter = new PredicateFilter<Agent>(
 *   agent => Vector2.distance(agent.position, myPos) < 50
 * );
 *
 * // Filter by property
 * const activeFilter = new PredicateFilter<Agent>(agent => agent.isActive);
 * ```
 */
export class PredicateFilter<TElement> implements IFilter<TElement> {
  /**
   * Creates a predicate filter
   * @param predicate - Function that returns true for elements to include
   */
  constructor(
    private readonly predicate: (element: TElement) => boolean
  ) {}

  /**
   * Tests an element against the predicate
   * @param element - Element to test
   * @returns Result of predicate function
   */
  test(element: TElement): boolean {
    return this.predicate(element);
  }
}
