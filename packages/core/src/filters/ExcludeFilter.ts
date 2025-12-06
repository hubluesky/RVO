import { IFilter } from '../interfaces/IFilter';

/**
 * Exclude Filter
 *
 * Excludes a specific element from query results.
 *
 * **Perfect for:**
 * - Neighbor queries (exclude self)
 * - "All except X" queries
 *
 * @template TElement - Element type
 *
 * @example
 * ```typescript
 * // Find neighbors excluding self
 * const excludeSelf = new ExcludeFilter(myAgent);
 * index.querySphere(myAgent.position, radius, callback, excludeSelf);
 * ```
 */
export class ExcludeFilter<TElement> implements IFilter<TElement> {
  /**
   * Creates an exclude filter
   * @param excluded - Element to exclude from results
   */
  constructor(
    private readonly excluded: TElement
  ) {}

  /**
   * Tests if element should be included (not the excluded element)
   * @param element - Element to test
   * @returns False if element is the excluded element, true otherwise
   */
  test(element: TElement): boolean {
    return element !== this.excluded;
  }
}
