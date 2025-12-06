import { IVector2, Vector2 } from '../../../../core/src/primitives/Vector2';
import { AABB2D } from '../../../../core/src/primitives/AABB2D';
import { Ray2D } from '../../../../core/src/primitives/Ray2D';
import { IElementSemantics } from '../../../../core/src/interfaces/IElementSemantics';
import {
  ISpatialIndex2D,
  SpatialHandle,
  QueryCallback,
  SpatialIndexStats
} from '../../../../core/src/interfaces/ISpatialIndex';
import { IFilter } from '../../../../core/src/interfaces/IFilter';
import { BinaryMinHeap } from './BinaryMinHeap';

/**
 * KdTree Node
 *
 * Internal node structure for the KdTree.
 * Stores AABB and range of elements in the leaf or child node indices.
 */
class KdTreeNode {
  /** Start index in elements array */
  begin: number = 0;

  /** End index in elements array (exclusive) */
  end: number = 0;

  /** Left child node index */
  left: number = -1;

  /** Right child node index */
  right: number = -1;

  /** Minimum X coordinate of AABB */
  minX: number = 0;

  /** Minimum Y coordinate of AABB */
  minY: number = 0;

  /** Maximum X coordinate of AABB */
  maxX: number = 0;

  /** Maximum Y coordinate of AABB */
  maxY: number = 0;
}

/**
 * KdTree2D Configuration
 */
export interface KdTree2DConfig {
  /**
   * Maximum number of elements in a leaf node before splitting
   * Default: 10
   *
   * Lower values: Deeper tree, faster queries, slower build
   * Higher values: Shallower tree, slower queries, faster build
   */
  maxLeafSize?: number;
}

/**
 * Generic 2D K-d Tree Implementation
 *
 * **Performance characteristics:**
 * - Build: O(n log n)
 * - Query (sphere/bounds): O(log n + k) where k = results
 * - Query (k-NN): O(log n + k)
 * - Memory: O(n)
 *
 * **Best for:**
 * - Static or semi-static scenes (rebuild infrequently)
 * - K-nearest neighbor queries
 * - Range queries with reasonable result counts
 * - RVO2-style neighbor finding
 *
 * **Avoid when:**
 * - Elements move every frame (use HashGrid2D instead)
 * - Very large result sets (quadtree may be better)
 * - Elements inserted/removed frequently
 *
 * @template TElement - Element type (completely arbitrary)
 *
 * @example
 * ```typescript
 * const semantics = new CircleSemantics<Agent>();
 * const kdTree = new KdTree2D(semantics, { maxLeafSize: 10 });
 *
 * // Insert elements
 * agents.forEach(agent => kdTree.insert(agent));
 *
 * // MUST rebuild after inserts (static structure)
 * kdTree.rebuild();
 *
 * // Query
 * kdTree.querySphere(position, radius, (agent) => {
 *   console.log('Found:', agent.id);
 * });
 * ```
 */
export class KdTree2D<TElement> implements ISpatialIndex2D<TElement> {
  private static readonly DEFAULT_MAX_LEAF_SIZE = 10;

  private elements: TElement[] = [];
  private nodes: KdTreeNode[] = [];
  private elementToHandle = new Map<TElement, SpatialHandle>();
  private handleToIndex = new Map<SpatialHandle, number>();
  private handleCounter = 0;
  private needsRebuild = false;

  /**
   * Creates a new KdTree2D
   * @param semantics - Element semantics for extracting spatial information
   * @param config - Optional configuration
   */
  constructor(
    private readonly semantics: IElementSemantics<TElement, AABB2D>,
    private readonly config: KdTree2DConfig = {}
  ) {}

  // === ISpatialIndex2D Implementation ===

  insert(element: TElement): SpatialHandle {
    const handle = this.handleCounter++;
    const index = this.elements.length;

    this.elements.push(element);
    this.elementToHandle.set(element, handle);
    this.handleToIndex.set(handle, index);
    this.needsRebuild = true;

    return handle;
  }

  insertBatch(elements: readonly TElement[]): SpatialHandle[] {
    const handles: SpatialHandle[] = [];

    for (const element of elements) {
      handles.push(this.insert(element));
    }

    return handles;
  }

  update(handle: SpatialHandle, element: TElement): void {
    // KdTree is a static structure - updates require rebuild
    const index = this.handleToIndex.get(handle);
    if (index !== undefined) {
      this.elements[index] = element;
      this.needsRebuild = true;
    }
  }

  remove(handle: SpatialHandle): boolean {
    const index = this.handleToIndex.get(handle);
    if (index === undefined) {
      return false;
    }

    const element = this.elements[index];

    // Remove by swapping with last element
    const lastIndex = this.elements.length - 1;
    if (index !== lastIndex) {
      const lastElement = this.elements[lastIndex];
      this.elements[index] = lastElement;

      // Update handle mapping for swapped element
      const lastHandle = this.elementToHandle.get(lastElement)!;
      this.handleToIndex.set(lastHandle, index);
    }

    this.elements.pop();
    this.elementToHandle.delete(element);
    this.handleToIndex.delete(handle);
    this.needsRebuild = true;

    return true;
  }

  removeBatch(handles: readonly SpatialHandle[]): number {
    let removed = 0;
    for (const handle of handles) {
      if (this.remove(handle)) {
        removed++;
      }
    }
    return removed;
  }

  clear(): void {
    this.elements = [];
    this.nodes = [];
    this.elementToHandle.clear();
    this.handleToIndex.clear();
    this.needsRebuild = false;
  }

  rebuild(): void {
    if (this.elements.length === 0) {
      this.nodes = [];
      this.needsRebuild = false;
      return;
    }

    // Pre-allocate node array (worst case: 2n nodes)
    const maxNodes = 2 * this.elements.length;
    this.nodes = new Array(maxNodes);
    for (let i = 0; i < maxNodes; i++) {
      this.nodes[i] = new KdTreeNode();
    }

    // Rebuild tree recursively
    const maxLeafSize = this.config.maxLeafSize ?? KdTree2D.DEFAULT_MAX_LEAF_SIZE;
    this.buildRecursive(0, this.elements.length, 0, maxLeafSize);
    this.needsRebuild = false;
  }

  queryBounds(
    bounds: AABB2D,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0) return 0;

    let count = 0;

    this.queryBoundsRecursive(0, bounds, (element) => {
      // Apply filter
      if (filter && !filter.test(element)) {
        return;
      }

      // Apply validation
      if (this.semantics.isValid && !this.semantics.isValid(element)) {
        return;
      }

      // Check if element's bounds actually intersect query bounds
      const elementBounds = this.semantics.getBounds(element);
      if (!bounds.intersects(elementBounds)) {
        return;
      }

      count++;
      const result = callback(element);
      if (result === false) {
        return false; // Early termination
      }
    });

    return count;
  }

  querySphere(
    center: IVector2,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0) return 0;

    const radiusSq = radius * radius;
    let count = 0;

    this.querySphereRecursive(0, center, radiusSq, (element) => {
      // Apply filter
      if (filter && !filter.test(element)) {
        return;
      }

      // Apply validation
      if (this.semantics.isValid && !this.semantics.isValid(element)) {
        return;
      }

      // Compute precise distance
      const position = this.semantics.getPosition?.(element)
        ?? this.getBoundsCenter(element);
      const distSq = Vector2.distanceSq(center, position);

      if (distSq <= radiusSq) {
        count++;
        const result = callback(element, distSq);
        if (result === false) {
          return false; // Early termination
        }
      }
    });

    return count;
  }

  queryKNearest(
    point: IVector2,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0 || k <= 0) return 0;

    // Use max-heap to maintain k nearest elements
    const heap = new BinaryMinHeap<{ element: TElement; distSq: number }>(
      (a, b) => b.distSq - a.distSq // Max-heap (largest distance on top)
    );

    let currentMaxDistSq = maxDistance * maxDistance;

    this.querySphereRecursive(0, point, currentMaxDistSq, (element) => {
      // Apply filter
      if (filter && !filter.test(element)) return;

      // Apply validation
      if (this.semantics.isValid && !this.semantics.isValid(element)) return;

      // Compute distance
      const position = this.semantics.getPosition?.(element)
        ?? this.getBoundsCenter(element);
      const distSq = Vector2.distanceSq(point, position);

      if (heap.size() < k) {
        heap.push({ element, distSq });
        if (heap.size() === k) {
          currentMaxDistSq = heap.peek()!.distSq;
        }
      } else if (distSq < currentMaxDistSq) {
        heap.pop();
        heap.push({ element, distSq });
        currentMaxDistSq = heap.peek()!.distSq;
      }
    });

    // Extract results and sort by distance (nearest first)
    const results = heap.toArray().sort((a, b) => a.distSq - b.distSq);

    // Call callback for each result
    results.forEach(({ element, distSq }) => callback(element, distSq));

    return results.length;
  }

  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0) return 0;

    // Create bounding box for ray
    const rayEnd = ray.getPoint(maxDistance);
    const rayBounds = AABB2D.fromPoints([ray.origin, rayEnd]);

    let count = 0;

    this.queryBoundsRecursive(0, rayBounds, (element) => {
      // Apply filter
      if (filter && !filter.test(element)) return;

      // Apply validation
      if (this.semantics.isValid && !this.semantics.isValid(element)) return;

      // Get element bounds and check ray intersection
      const elementBounds = this.semantics.getBounds(element);
      const hit = ray.intersectAABB(elementBounds);

      if (hit && hit.distance <= maxDistance) {
        count++;
        const result = callback(element, hit.distance * hit.distance);
        if (result === false) {
          return false; // Early termination
        }
      }
    });

    return count;
  }

  getStats(): SpatialIndexStats {
    return {
      elementCount: this.elements.length,
      nodeCount: this.nodes.length,
      maxDepth: this.elements.length > 0 ? this.computeMaxDepth(0) : 0,
      averageElementsPerLeaf: this.computeAverageElementsPerLeaf()
    };
  }

  // === Private Methods ===

  /**
   * Recursively builds the KdTree
   * @param begin - Start index in elements array
   * @param end - End index in elements array (exclusive)
   * @param nodeIndex - Current node index
   * @param maxLeafSize - Maximum leaf size
   */
  private buildRecursive(
    begin: number,
    end: number,
    nodeIndex: number,
    maxLeafSize: number
  ): void {
    const node = this.nodes[nodeIndex];
    node.begin = begin;
    node.end = end;

    // Compute node AABB
    this.computeNodeBounds(node, begin, end);

    // Leaf node check
    if (end - begin <= maxLeafSize) {
      return;
    }

    // Choose split axis (largest extent)
    const isVertical = (node.maxX - node.minX) > (node.maxY - node.minY);
    const splitValue = isVertical
      ? (node.maxX + node.minX) * 0.5
      : (node.maxY + node.minY) * 0.5;

    // Partition elements by split value (3-way partitioning)
    let left = begin;
    let right = end;

    while (left < right) {
      while (left < right) {
        const bounds = this.semantics.getBounds(this.elements[left]);
        const center = isVertical
          ? (bounds.minX + bounds.maxX) * 0.5
          : (bounds.minY + bounds.maxY) * 0.5;
        if (center >= splitValue) break;
        left++;
      }

      while (right > left) {
        const bounds = this.semantics.getBounds(this.elements[right - 1]);
        const center = isVertical
          ? (bounds.minX + bounds.maxX) * 0.5
          : (bounds.minY + bounds.maxY) * 0.5;
        if (center < splitValue) break;
        right--;
      }

      if (left < right) {
        // Swap elements
        const temp = this.elements[left];
        this.elements[left] = this.elements[right - 1];
        this.elements[right - 1] = temp;

        // Update handle mappings
        const handleLeft = this.elementToHandle.get(this.elements[left])!;
        const handleRight = this.elementToHandle.get(this.elements[right - 1])!;
        this.handleToIndex.set(handleLeft, left);
        this.handleToIndex.set(handleRight, right - 1);

        left++;
        right--;
      }
    }

    // Handle degenerate case (all elements on one side)
    let leftSize = left - begin;
    if (leftSize === 0) {
      leftSize = 1;
      left++;
      right++;
    }

    // Recursively build child nodes
    node.left = nodeIndex + 1;
    node.right = nodeIndex + 2 * leftSize;

    this.buildRecursive(begin, left, node.left, maxLeafSize);
    this.buildRecursive(left, end, node.right, maxLeafSize);
  }

  /**
   * Recursively queries bounds
   */
  private queryBoundsRecursive(
    nodeIndex: number,
    bounds: AABB2D,
    callback: QueryCallback<TElement>
  ): void | boolean {
    const node = this.nodes[nodeIndex];
    const maxLeafSize = this.config.maxLeafSize ?? KdTree2D.DEFAULT_MAX_LEAF_SIZE;

    // Check if node AABB intersects query bounds
    if (!this.nodeIntersectsBounds(node, bounds)) {
      return;
    }

    if (node.end - node.begin <= maxLeafSize) {
      // Leaf node - test all elements
      for (let i = node.begin; i < node.end; i++) {
        const result = callback(this.elements[i]);
        if (result === false) return false;
      }
      return;
    }

    // Internal node - recurse
    const resultLeft = this.queryBoundsRecursive(node.left, bounds, callback);
    if (resultLeft === false) return false;

    return this.queryBoundsRecursive(node.right, bounds, callback);
  }

  /**
   * Recursively queries sphere
   */
  private querySphereRecursive(
    nodeIndex: number,
    center: IVector2,
    radiusSq: number,
    callback: QueryCallback<TElement>
  ): void | boolean {
    const node = this.nodes[nodeIndex];
    const maxLeafSize = this.config.maxLeafSize ?? KdTree2D.DEFAULT_MAX_LEAF_SIZE;

    // Compute AABB distance to sphere center
    const distSq = this.computeAABBDistanceSq(node, center);
    if (distSq > radiusSq) {
      return; // Node AABB too far from sphere
    }

    if (node.end - node.begin <= maxLeafSize) {
      // Leaf node - test all elements
      for (let i = node.begin; i < node.end; i++) {
        const result = callback(this.elements[i]);
        if (result === false) return false;
      }
      return;
    }

    // Internal node - visit closer child first for better pruning
    const leftNode = this.nodes[node.left];
    const rightNode = this.nodes[node.right];

    const distSqLeft = this.computeAABBDistanceSq(leftNode, center);
    const distSqRight = this.computeAABBDistanceSq(rightNode, center);

    if (distSqLeft < distSqRight) {
      if (distSqLeft <= radiusSq) {
        const result = this.querySphereRecursive(node.left, center, radiusSq, callback);
        if (result === false) return false;
      }
      if (distSqRight <= radiusSq) {
        return this.querySphereRecursive(node.right, center, radiusSq, callback);
      }
    } else {
      if (distSqRight <= radiusSq) {
        const result = this.querySphereRecursive(node.right, center, radiusSq, callback);
        if (result === false) return false;
      }
      if (distSqLeft <= radiusSq) {
        return this.querySphereRecursive(node.left, center, radiusSq, callback);
      }
    }
  }

  /**
   * Computes AABB bounds for a node
   */
  private computeNodeBounds(node: KdTreeNode, begin: number, end: number): void {
    const firstBounds = this.semantics.getBounds(this.elements[begin]);
    node.minX = firstBounds.minX;
    node.maxX = firstBounds.maxX;
    node.minY = firstBounds.minY;
    node.maxY = firstBounds.maxY;

    for (let i = begin + 1; i < end; i++) {
      const bounds = this.semantics.getBounds(this.elements[i]);
      node.minX = Math.min(node.minX, bounds.minX);
      node.maxX = Math.max(node.maxX, bounds.maxX);
      node.minY = Math.min(node.minY, bounds.minY);
      node.maxY = Math.max(node.maxY, bounds.maxY);
    }
  }

  /**
   * Computes squared distance from point to AABB
   * Returns 0 if point is inside AABB
   */
  private computeAABBDistanceSq(node: KdTreeNode, point: IVector2): number {
    const dx = Math.max(0, Math.max(node.minX - point.x, point.x - node.maxX));
    const dy = Math.max(0, Math.max(node.minY - point.y, point.y - node.maxY));
    return dx * dx + dy * dy;
  }

  /**
   * Checks if node AABB intersects query bounds
   */
  private nodeIntersectsBounds(node: KdTreeNode, bounds: AABB2D): boolean {
    return node.minX <= bounds.maxX &&
           node.maxX >= bounds.minX &&
           node.minY <= bounds.maxY &&
           node.maxY >= bounds.minY;
  }

  /**
   * Gets center of element bounds
   */
  private getBoundsCenter(element: TElement): Vector2 {
    const bounds = this.semantics.getBounds(element);
    return new Vector2(
      (bounds.minX + bounds.maxX) * 0.5,
      (bounds.minY + bounds.maxY) * 0.5
    );
  }

  /**
   * Computes maximum tree depth
   */
  private computeMaxDepth(nodeIndex: number): number {
    const node = this.nodes[nodeIndex];
    const maxLeafSize = this.config.maxLeafSize ?? KdTree2D.DEFAULT_MAX_LEAF_SIZE;

    if (node.end - node.begin <= maxLeafSize) {
      return 1;
    }

    const leftDepth = this.computeMaxDepth(node.left);
    const rightDepth = this.computeMaxDepth(node.right);
    return 1 + Math.max(leftDepth, rightDepth);
  }

  /**
   * Computes average elements per leaf node
   */
  private computeAverageElementsPerLeaf(): number {
    if (this.elements.length === 0) return 0;

    let totalLeaves = 0;
    let totalElements = 0;

    const traverse = (nodeIndex: number) => {
      const node = this.nodes[nodeIndex];
      const maxLeafSize = this.config.maxLeafSize ?? KdTree2D.DEFAULT_MAX_LEAF_SIZE;

      if (node.end - node.begin <= maxLeafSize) {
        totalLeaves++;
        totalElements += node.end - node.begin;
      } else {
        traverse(node.left);
        traverse(node.right);
      }
    };

    traverse(0);
    return totalElements / totalLeaves;
  }
}
