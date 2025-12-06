import { IFilter } from '../interfaces/IFilter';

/**
 * Composite Filter
 *
 * Combines multiple filters with AND logic (all must pass).
 *
 * @template TElement - Element type
 *
 * @example
 * ```typescript
 * const enemyFilter = new PredicateFilter<Agent>(a => a.isEnemy);
 * const excludeSelf = new ExcludeFilter(myAgent);
 * const layerFilter = new LayerMaskFilter(myLayer, masks);
 *
 * // Combine: must be enemy AND not self AND on correct layer
 * const combined = new CompositeFilter([enemyFilter, excludeSelf, layerFilter]);
 * index.querySphere(pos, radius, callback, combined);
 * ```
 */
export class CompositeFilter<TElement> implements IFilter<TElement> {
  /**
   * Creates a composite filter
   * @param filters - Array of filters to combine with AND logic
   */
  constructor(
    private readonly filters: readonly IFilter<TElement>[]
  ) {}

  /**
   * Tests if element passes all filters
   * @param element - Element to test
   * @returns True if element passes ALL filters
   */
  test(element: TElement): boolean {
    return this.filters.every(filter => filter.test(element));
  }
}

/**
 * OR Composite Filter
 *
 * Combines multiple filters with OR logic (any can pass).
 *
 * @template TElement - Element type
 *
 * @example
 * ```typescript
 * const enemyFilter = new PredicateFilter<Agent>(a => a.isEnemy);
 * const lowHealthFilter = new PredicateFilter<Agent>(a => a.health < 20);
 *
 * // Match: enemy OR low health
 * const combined = new OrCompositeFilter([enemyFilter, lowHealthFilter]);
 * ```
 */
export class OrCompositeFilter<TElement> implements IFilter<TElement> {
  /**
   * Creates an OR composite filter
   * @param filters - Array of filters to combine with OR logic
   */
  constructor(
    private readonly filters: readonly IFilter<TElement>[]
  ) {}

  /**
   * Tests if element passes any filter
   * @param element - Element to test
   * @returns True if element passes ANY filter
   */
  test(element: TElement): boolean {
    return this.filters.some(filter => filter.test(element));
  }
}
