import { IVector2 } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { Ray2D } from '../primitives/Ray2D';
import { IFilter } from './IFilter';

/**
 * Spatial Handle
 *
 * Opaque identifier for tracking inserted elements in the spatial index.
 * Similar to Godot's BroadPhase ID system.
 *
 * Use handles to efficiently update or remove elements without searching.
 */
export type SpatialHandle = number;

/**
 * Query Result Callback
 *
 * Called for each element found during a spatial query.
 *
 * @param element - The found element
 * @param distanceSq - Optional squared distance to query point (for distance-based queries)
 * @returns Return false to stop the query early, or void/true to continue
 *
 * @example
 * ```typescript
 * // Collect all results
 * const results: Agent[] = [];
 * index.querySphere(center, radius, (agent) => {
 *   results.push(agent);
 * });
 *
 * // Find first match and stop
 * let found: Agent | null = null;
 * index.querySphere(center, radius, (agent) => {
 *   if (agent.isEnemy) {
 *     found = agent;
 *     return false; // Stop searching
 *   }
 * });
 * ```
 */
export type QueryCallback<TElement> = (
  element: TElement,
  distanceSq?: number
) => void | boolean;

/**
 * Spatial Index Statistics
 *
 * Provides insight into the internal structure for debugging and optimization.
 */
export interface SpatialIndexStats {
  /** Total number of elements in the index */
  elementCount: number;

  /** Number of internal nodes (if applicable) */
  nodeCount?: number;

  /** Maximum tree depth (if applicable) */
  maxDepth?: number;

  /** Average elements per leaf node (if applicable) */
  averageElementsPerLeaf?: number;

  /** Approximate memory usage in bytes (if available) */
  memoryUsage?: number;
}

/**
 * Generic 2D Spatial Index Interface
 *
 * **Core abstraction** for all spatial indexing algorithms.
 *
 * Inspired by:
 * - Unity Physics: Clean API, callback pattern, NonAlloc variants
 * - Godot BroadPhase: Handle-based element tracking
 * - Unreal Octree: Generic element type with semantics
 *
 * Implementations:
 * - KdTree2D: Static/semi-static scenes, excellent for k-NN queries
 * - QuadTree2D: Dynamic scenes, spatial partitioning
 * - HashGrid2D: Very dynamic scenes (particles), O(1) updates
 * - BVH2D: Balanced hierarchies, good for raycast-heavy scenes
 * - SweepAndPrune2D: Simple axis-sweep for small sets
 *
 * @template TElement - The type of element being indexed (completely arbitrary)
 *
 * @example
 * ```typescript
 * // Create index with semantics
 * const semantics = new CircleSemantics<Agent>();
 * const index = new KdTree2D(semantics);
 *
 * // Insert elements
 * const handle = index.insert(agent);
 *
 * // Query nearby elements
 * index.querySphere(position, radius, (agent) => {
 *   console.log('Found:', agent.id);
 * });
 *
 * // Update element
 * index.update(handle, agent);
 *
 * // Remove element
 * index.remove(handle);
 * ```
 */
export interface ISpatialIndex2D<TElement> {
  // === Element Management ===

  /**
   * Inserts an element into the spatial index
   *
   * @param element - Element to insert
   * @returns Handle for later update/removal
   *
   * @example
   * ```typescript
   * const handle = index.insert(agent);
   * agentHandles.set(agent, handle);
   * ```
   */
  insert(element: TElement): SpatialHandle;

  /**
   * Batch inserts multiple elements
   *
   * **OPTIONAL** - Implementations may provide this for better performance
   * when inserting many elements at once.
   *
   * @param elements - Elements to insert
   * @returns Handles for inserted elements (same order as input)
   */
  insertBatch?(elements: readonly TElement[]): SpatialHandle[];

  /**
   * Updates an element's spatial information
   *
   * More efficient than remove + insert for dynamic elements that move.
   *
   * @param handle - Handle returned from insert()
   * @param element - Updated element (may be same object with changed properties)
   *
   * @example
   * ```typescript
   * // Agent moved
   * agent.position = newPosition;
   * index.update(handle, agent);
   * ```
   */
  update(handle: SpatialHandle, element: TElement): void;

  /**
   * Removes an element from the spatial index
   *
   * @param handle - Handle returned from insert()
   * @returns True if element was found and removed, false if handle was invalid
   */
  remove(handle: SpatialHandle): boolean;

  /**
   * Batch removes multiple elements
   *
   * **OPTIONAL** - Implementations may provide this for better performance.
   *
   * @param handles - Handles to remove
   * @returns Number of elements successfully removed
   */
  removeBatch?(handles: readonly SpatialHandle[]): number;

  /**
   * Clears all elements from the index
   */
  clear(): void;

  /**
   * Rebuilds the spatial index
   *
   * **Behavior varies by implementation:**
   * - Static structures (KdTree): **REQUIRED** - Must call after inserts/removes
   * - Dynamic structures (HashGrid, BVH): May be no-op or optimization hint
   *
   * @example
   * ```typescript
   * // KdTree: rebuild required
   * agents.forEach(a => kdTree.insert(a));
   * kdTree.rebuild(); // MUST call!
   *
   * // HashGrid: rebuild is no-op
   * agents.forEach(a => hashGrid.insert(a));
   * hashGrid.rebuild(); // Optional, does nothing
   * ```
   */
  rebuild(): void;

  // === Spatial Queries ===

  /**
   * Queries all elements within an AABB
   *
   * @param bounds - Query bounding box
   * @param callback - Called for each found element
   * @param filter - Optional filter to exclude elements
   * @returns Number of elements found
   *
   * @example
   * ```typescript
   * const bounds = new AABB2D(0, 0, 100, 100);
   * const count = index.queryBounds(bounds, (agent) => {
   *   console.log('Found:', agent.id);
   * });
   * ```
   */
  queryBounds(
    bounds: AABB2D,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  /**
   * Queries all elements within a circular region
   *
   * Unity-style: Physics.OverlapSphere()
   *
   * @param center - Circle center
   * @param radius - Circle radius
   * @param callback - Called for each found element
   * @param filter - Optional filter to exclude elements
   * @returns Number of elements found
   *
   * @example
   * ```typescript
   * // Find all agents within 10 units
   * index.querySphere(position, 10, (agent, distSq) => {
   *   const dist = Math.sqrt(distSq!);
   *   console.log(`Agent ${agent.id} at distance ${dist}`);
   * });
   * ```
   */
  querySphere(
    center: IVector2,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  /**
   * Queries K nearest neighbors to a point
   *
   * Callback is invoked with elements sorted by distance (nearest first).
   * The distanceSq parameter is provided to avoid redundant sqrt() calls.
   *
   * @param point - Query point
   * @param k - Number of neighbors to find
   * @param maxDistance - Maximum search distance
   * @param callback - Called for each neighbor (nearest to farthest)
   * @param filter - Optional filter to exclude elements
   * @returns Number of neighbors found (may be less than k)
   *
   * @example
   * ```typescript
   * // Find 5 nearest agents
   * index.queryKNearest(position, 5, 100, (agent, distSq) => {
   *   console.log(`Neighbor: ${agent.id}, distance: ${Math.sqrt(distSq!)}`);
   * });
   * ```
   */
  queryKNearest(
    point: IVector2,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  /**
   * Raycasts through the spatial index
   *
   * Unity-style: Physics.RaycastAll()
   *
   * Callback is invoked in order of hit distance (nearest to farthest).
   * Return false from callback to stop raycast early.
   *
   * @param ray - Ray to cast
   * @param maxDistance - Maximum ray distance
   * @param callback - Called for each hit element
   * @param filter - Optional filter to exclude elements
   * @returns Number of elements hit
   *
   * @example
   * ```typescript
   * const ray = new Ray2D(origin, direction);
   * index.raycast(ray, 100, (agent, distSq) => {
   *   console.log(`Hit: ${agent.id} at ${Math.sqrt(distSq!)}`);
   *   return true; // Continue to next hit
   * });
   * ```
   */
  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  // === Introspection ===

  /**
   * Gets statistics about the spatial index
   *
   * Useful for debugging and performance tuning.
   *
   * @returns Statistics object
   */
  getStats(): SpatialIndexStats;
}
