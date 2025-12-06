import { IVector2 } from '../../../core/src/primitives/Vector2';
import { AABB2D } from '../../../core/src/primitives/AABB2D';
import { Ray2D } from '../../../core/src/primitives/Ray2D';
import { ISpatialIndex2D } from '../../../core/src/interfaces/ISpatialIndex';
import { IFilter } from '../../../core/src/interfaces/IFilter';

/**
 * Query Options
 *
 * Common options for spatial queries
 */
export interface QueryOptions<TElement> {
  /** Optional filter to exclude elements */
  filter?: IFilter<TElement>;

  /** Maximum number of results to return */
  maxResults?: number;

  /** Maximum search distance */
  maxDistance?: number;
}

/**
 * Spatial Queries 2D
 *
 * **Unity Physics-style convenience API** for spatial queries.
 *
 * Provides high-level query methods that wrap the low-level ISpatialIndex2D
 * callback API with more convenient return types.
 *
 * Inspired by Unity's Physics class:
 * - Physics.OverlapSphere() -> SpatialQueries2D.overlapSphere()
 * - Physics.OverlapSphereNonAlloc() -> SpatialQueries2D.overlapSphereNonAlloc()
 * - Physics.Raycast() -> SpatialQueries2D.raycastFirst()
 *
 * @example
 * ```typescript
 * // Find all agents in radius
 * const nearby = SpatialQueries2D.overlapSphere(index, position, 10);
 *
 * // Find 5 nearest agents
 * const nearest = SpatialQueries2D.getKNearest(index, position, 5);
 *
 * // Raycast to find first hit
 * const hit = SpatialQueries2D.raycastFirst(index, ray, 100);
 * ```
 */
export class SpatialQueries2D {
  /**
   * Finds all elements within a circular region
   *
   * Unity-style: Physics.OverlapSphere()
   *
   * **Note:** Allocates a new array. For zero-allocation, use overlapSphereNonAlloc()
   *
   * @param index - Spatial index to query
   * @param center - Circle center
   * @param radius - Circle radius
   * @param options - Query options
   * @returns Array of found elements
   *
   * @example
   * ```typescript
   * const nearby = SpatialQueries2D.overlapSphere(index, agent.position, 10, {
   *   filter: new ExcludeFilter(agent),
   *   maxResults: 20
   * });
   * ```
   */
  static overlapSphere<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVector2,
    radius: number,
    options?: QueryOptions<TElement>
  ): TElement[] {
    const results: TElement[] = [];
    const maxResults = options?.maxResults ?? Infinity;

    index.querySphere(center, radius, (element) => {
      results.push(element);
      return results.length < maxResults; // Stop when limit reached
    }, options?.filter);

    return results;
  }

  /**
   * Finds elements within a circular region (zero-allocation version)
   *
   * Unity-style: Physics.OverlapSphereNonAlloc()
   *
   * Fills the provided array with results. Returns the number of elements found.
   * If more elements are found than the array can hold, only fills the array.
   *
   * @param index - Spatial index to query
   * @param center - Circle center
   * @param radius - Circle radius
   * @param results - Pre-allocated array to fill with results
   * @param options - Query options
   * @returns Number of elements found
   *
   * @example
   * ```typescript
   * // Pre-allocate result array (reuse across frames)
   * const resultBuffer = new Array(100);
   * let count = SpatialQueries2D.overlapSphereNonAlloc(
   *   index,
   *   position,
   *   radius,
   *   resultBuffer
   * );
   * for (let i = 0; i < count; i++) {
   *   console.log('Found:', resultBuffer[i]);
   * }
   * ```
   */
  static overlapSphereNonAlloc<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVector2,
    radius: number,
    results: TElement[],
    options?: QueryOptions<TElement>
  ): number {
    let count = 0;

    index.querySphere(center, radius, (element) => {
      if (count < results.length) {
        results[count++] = element;
        return true;
      }
      return false; // Array full, stop
    }, options?.filter);

    return count;
  }

  /**
   * Finds all elements within a bounding box
   *
   * @param index - Spatial index to query
   * @param bounds - Query bounding box
   * @param options - Query options
   * @returns Array of found elements
   */
  static overlapBounds<TElement>(
    index: ISpatialIndex2D<TElement>,
    bounds: AABB2D,
    options?: QueryOptions<TElement>
  ): TElement[] {
    const results: TElement[] = [];
    const maxResults = options?.maxResults ?? Infinity;

    index.queryBounds(bounds, (element) => {
      results.push(element);
      return results.length < maxResults;
    }, options?.filter);

    return results;
  }

  /**
   * Finds K nearest neighbors to a point
   *
   * Returns results sorted by distance (nearest first).
   *
   * @param index - Spatial index to query
   * @param point - Query point
   * @param k - Number of neighbors to find
   * @param options - Query options
   * @returns Array of { element, distance } objects, sorted by distance
   *
   * @example
   * ```typescript
   * const nearest = SpatialQueries2D.getKNearest(index, position, 5, {
   *   maxDistance: 100,
   *   filter: new ExcludeFilter(myAgent)
   * });
   *
   * nearest.forEach(({ element, distance }) => {
   *   console.log(`Agent ${element.id} at distance ${distance}`);
   * });
   * ```
   */
  static getKNearest<TElement>(
    index: ISpatialIndex2D<TElement>,
    point: IVector2,
    k: number,
    options?: QueryOptions<TElement>
  ): Array<{ element: TElement; distance: number }> {
    const results: Array<{ element: TElement; distance: number }> = [];

    index.queryKNearest(
      point,
      k,
      options?.maxDistance ?? Infinity,
      (element, distSq) => {
        results.push({
          element,
          distance: Math.sqrt(distSq!)
        });
      },
      options?.filter
    );

    return results;
  }

  /**
   * Finds the single nearest neighbor to a point
   *
   * Convenience method for k=1 queries.
   *
   * @param index - Spatial index to query
   * @param point - Query point
   * @param options - Query options
   * @returns Nearest element and distance, or null if none found
   */
  static getNearest<TElement>(
    index: ISpatialIndex2D<TElement>,
    point: IVector2,
    options?: QueryOptions<TElement>
  ): { element: TElement; distance: number } | null {
    const results = this.getKNearest(index, point, 1, options);
    return results.length > 0 ? results[0] : null;
  }

  /**
   * Raycasts through the index and returns the first hit
   *
   * Unity-style: Physics.Raycast()
   *
   * @param index - Spatial index to query
   * @param ray - Ray to cast
   * @param maxDistance - Maximum ray distance
   * @param options - Query options
   * @returns First hit element and distance, or null if no hits
   *
   * @example
   * ```typescript
   * const ray = new Ray2D(origin, direction);
   * const hit = SpatialQueries2D.raycastFirst(index, ray, 100);
   * if (hit) {
   *   console.log(`Hit ${hit.element.id} at distance ${hit.distance}`);
   * }
   * ```
   */
  static raycastFirst<TElement>(
    index: ISpatialIndex2D<TElement>,
    ray: Ray2D,
    maxDistance: number,
    options?: QueryOptions<TElement>
  ): { element: TElement; distance: number } | null {
    let closest: { element: TElement; distance: number } | null = null;

    index.raycast(ray, maxDistance, (element, distSq) => {
      const distance = Math.sqrt(distSq!);
      if (!closest || distance < closest.distance) {
        closest = { element, distance };
      }
    }, options?.filter);

    return closest;
  }

  /**
   * Raycasts through the index and returns all hits
   *
   * Unity-style: Physics.RaycastAll()
   *
   * @param index - Spatial index to query
   * @param ray - Ray to cast
   * @param maxDistance - Maximum ray distance
   * @param options - Query options
   * @returns Array of all hit elements and distances, sorted by distance
   */
  static raycastAll<TElement>(
    index: ISpatialIndex2D<TElement>,
    ray: Ray2D,
    maxDistance: number,
    options?: QueryOptions<TElement>
  ): Array<{ element: TElement; distance: number }> {
    const hits: Array<{ element: TElement; distance: number }> = [];
    const maxResults = options?.maxResults ?? Infinity;

    index.raycast(ray, maxDistance, (element, distSq) => {
      hits.push({
        element,
        distance: Math.sqrt(distSq!)
      });
      return hits.length < maxResults;
    }, options?.filter);

    // Sort by distance (nearest first)
    hits.sort((a, b) => a.distance - b.distance);

    return hits;
  }

  /**
   * Counts elements within a circular region (zero-allocation)
   *
   * Useful when you only need to know how many elements are nearby,
   * not which elements they are.
   *
   * @param index - Spatial index to query
   * @param center - Circle center
   * @param radius - Circle radius
   * @param options - Query options
   * @returns Number of elements found
   *
   * @example
   * ```typescript
   * const enemyCount = SpatialQueries2D.countInSphere(
   *   index,
   *   position,
   *   10,
   *   { filter: enemyFilter }
   * );
   * console.log(`${enemyCount} enemies nearby`);
   * ```
   */
  static countInSphere<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVector2,
    radius: number,
    options?: QueryOptions<TElement>
  ): number {
    let count = 0;
    index.querySphere(center, radius, () => {
      count++;
    }, options?.filter);
    return count;
  }

  /**
   * Counts elements within a bounding box (zero-allocation)
   *
   * @param index - Spatial index to query
   * @param bounds - Query bounding box
   * @param options - Query options
   * @returns Number of elements found
   */
  static countInBounds<TElement>(
    index: ISpatialIndex2D<TElement>,
    bounds: AABB2D,
    options?: QueryOptions<TElement>
  ): number {
    let count = 0;
    index.queryBounds(bounds, () => {
      count++;
    }, options?.filter);
    return count;
  }

  /**
   * Checks if any element exists within a circular region
   *
   * Early-terminates on first match for maximum performance.
   *
   * @param index - Spatial index to query
   * @param center - Circle center
   * @param radius - Circle radius
   * @param options - Query options
   * @returns True if at least one element was found
   *
   * @example
   * ```typescript
   * if (SpatialQueries2D.checkSphere(index, position, 5, { filter: enemyFilter })) {
   *   console.log('Enemy nearby!');
   * }
   * ```
   */
  static checkSphere<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVector2,
    radius: number,
    options?: QueryOptions<TElement>
  ): boolean {
    let found = false;
    index.querySphere(center, radius, () => {
      found = true;
      return false; // Stop immediately
    }, options?.filter);
    return found;
  }
}
