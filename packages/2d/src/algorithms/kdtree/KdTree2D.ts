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
 * KdTree 节点
 *
 * KdTree 的内部节点结构。
 * 存储 AABB 和叶子节点中的元素范围或子节点索引。
 */
class KdTreeNode {
  /** 元素数组中的起始索引 */
  begin: number = 0;

  /** 元素数组中的结束索引（不包含） */
  end: number = 0;

  /** 左子节点索引 */
  left: number = -1;

  /** 右子节点索引 */
  right: number = -1;

  /** AABB 的最小 X 坐标 */
  minX: number = 0;

  /** AABB 的最小 Y 坐标 */
  minY: number = 0;

  /** AABB 的最大 X 坐标 */
  maxX: number = 0;

  /** AABB 的最大 Y 坐标 */
  maxY: number = 0;
}

/**
 * KdTree2D 配置
 */
export interface KdTree2DConfig {
  /**
   * 叶子节点分裂前的最大元素数量
   * 默认值：10
   *
   * 较低的值：更深的树，更快的查询，更慢的构建
   * 较高的值：更浅的树，更慢的查询，更快的构建
   */
  maxLeafSize?: number;
}

/**
 * 通用 2D K-d 树实现
 *
 * **性能特性：**
 * - 构建：O(n log n)
 * - 查询（球体/边界）：O(log n + k)，其中 k = 结果数量
 * - 查询（k-NN）：O(log n + k)
 * - 内存：O(n)
 *
 * **最适合：**
 * - 静态或半静态场景（不频繁重建）
 * - K 最近邻查询
 * - 结果数量合理的范围查询
 * - RVO2 风格的邻居查找
 *
 * **避免使用：**
 * - 元素每帧都移动（改用 HashGrid2D）
 * - 非常大的结果集（四叉树可能更好）
 * - 元素频繁插入/删除
 *
 * @template TElement - 元素类型（完全任意）
 *
 * @example
 * ```typescript
 * const semantics = new CircleSemantics<Agent>();
 * const kdTree = new KdTree2D(semantics, { maxLeafSize: 10 });
 *
 * // 插入元素
 * agents.forEach(agent => kdTree.insert(agent));
 *
 * // 插入后必须重建（静态结构）
 * kdTree.rebuild();
 *
 * // 查询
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
   * 创建一个新的 KdTree2D
   * @param semantics - 用于提取空间信息的元素语义
   * @param config - 可选配置
   */
  constructor(
    private readonly semantics: IElementSemantics<TElement, AABB2D>,
    private readonly config: KdTree2DConfig = {}
  ) {}

  // === ISpatialIndex2D 实现 ===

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
    // KdTree 是静态结构 - 更新需要重建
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

    // 通过与最后一个元素交换来删除
    const lastIndex = this.elements.length - 1;
    if (index !== lastIndex) {
      const lastElement = this.elements[lastIndex];
      this.elements[index] = lastElement;

      // 更新交换元素的句柄映射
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

    // 预分配节点数组（最坏情况：2n 个节点）
    const maxNodes = 2 * this.elements.length;
    this.nodes = new Array(maxNodes);
    for (let i = 0; i < maxNodes; i++) {
      this.nodes[i] = new KdTreeNode();
    }

    // 递归重建树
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
      // 应用过滤器
      if (filter && !filter.test(element)) {
        return;
      }

      // 应用验证
      if (this.semantics.isValid && !this.semantics.isValid(element)) {
        return;
      }

      // 检查元素的边界是否真的与查询边界相交
      const elementBounds = this.semantics.getBounds(element);
      if (!bounds.intersects(elementBounds)) {
        return;
      }

      count++;
      const result = callback(element);
      if (result === false) {
        return false; // 提前终止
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

    // KdTree 节点 AABB 已包含元素半径（通过 semantics.getBounds），
    // 所以搜索时只需要查询半径
    this.querySphereRecursive(0, center, radiusSq, (element) => {
      // 应用过滤器
      if (filter && !filter.test(element)) {
        return;
      }

      // 应用验证
      if (this.semantics.isValid && !this.semantics.isValid(element)) {
        return;
      }

      // 计算精确距离
      const position = this.semantics.getPosition?.(element)
        ?? this.getBoundsCenter(element);
      const distSq = Vector2.squaredDistance(center, position);

      // 使用合并半径检测相交
      const elementRadius = this.semantics.getRadius(element);
      const combinedRadius = radius + elementRadius;

      if (distSq <= combinedRadius * combinedRadius) {
        count++;
        const result = callback(element, distSq);
        if (result === false) {
          return false; // 提前终止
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

    // 使用最大堆维护 k 个最近的元素
    const heap = new BinaryMinHeap<{ element: TElement; distSq: number }>(
      (a, b) => b.distSq - a.distSq // 最大堆（最大距离在顶部）
    );

    let currentMaxDistSq = maxDistance * maxDistance;

    this.querySphereRecursive(0, point, currentMaxDistSq, (element) => {
      // 应用过滤器
      if (filter && !filter.test(element)) return;

      // 应用验证
      if (this.semantics.isValid && !this.semantics.isValid(element)) return;

      // 计算距离
      const position = this.semantics.getPosition?.(element)
        ?? this.getBoundsCenter(element);
      const distSq = Vector2.squaredDistance(point, position);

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

    // 提取结果并按距离排序（最近的优先）
    const results = heap.toArray().sort((a, b) => a.distSq - b.distSq);

    // 对每个结果调用回调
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

    // 为射线创建边界框
    const rayEnd = ray.getPoint(maxDistance);
    const rayBounds = AABB2D.fromPoints([ray.origin, rayEnd]);

    let count = 0;

    this.queryBoundsRecursive(0, rayBounds, (element) => {
      // 应用过滤器
      if (filter && !filter.test(element)) return;

      // 应用验证
      if (this.semantics.isValid && !this.semantics.isValid(element)) return;

      // 获取元素边界并检查射线相交
      const elementBounds = this.semantics.getBounds(element);
      const hit = ray.intersectAABB(elementBounds);

      if (hit && hit.distance <= maxDistance) {
        count++;
        const result = callback(element, hit.distance * hit.distance);
        if (result === false) {
          return false; // 提前终止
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

  querySector(
    origin: IVector2,
    direction: IVector2,
    radius: number,
    halfAngle: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const cosHalfAngle = Math.cos(halfAngle);
    let count = 0;

    // 使用 querySphere 进行粗筛，然后进行角度检测
    this.querySphere(origin, radius, (element, distSq) => {
      const pos = this.semantics.getPosition?.(element)
        ?? this.getBoundsCenter(element);
      const dx = pos.x - origin.x;
      const dy = pos.y - origin.y;
      const len = Math.sqrt(dx * dx + dy * dy);

      // 在原点的元素始终包含
      if (len < 0.0001) {
        count++;
        return callback(element, 0);
      }

      // 角度检查：计算方向向量与元素方向的点积
      const dot = (dx * direction.x + dy * direction.y) / len;

      if (dot >= cosHalfAngle) {
        count++;
        return callback(element, distSq);
      }
    }, filter);

    return count;
  }

  queryOrientedBox(
    center: IVector2,
    halfWidth: number,
    halfHeight: number,
    rotation: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);
    let count = 0;

    // 使用包围圆进行粗筛
    const boundingRadius = Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight);

    this.querySphere(center, boundingRadius, (element, distSq) => {
      const pos = this.semantics.getPosition?.(element)
        ?? this.getBoundsCenter(element);

      // 变换到局部空间
      const dx = pos.x - center.x;
      const dy = pos.y - center.y;
      const localX = dx * cos + dy * sin;
      const localY = -dx * sin + dy * cos;

      // 在局部空间中进行 AABB 检测
      if (Math.abs(localX) <= halfWidth && Math.abs(localY) <= halfHeight) {
        count++;
        return callback(element, distSq);
      }
    }, filter);

    return count;
  }

  // === 私有方法 ===

  /**
   * 递归构建 KdTree
   * @param begin - 元素数组中的起始索引
   * @param end - 元素数组中的结束索引（不包含）
   * @param nodeIndex - 当前节点索引
   * @param maxLeafSize - 最大叶子大小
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

    // 计算节点 AABB
    this.computeNodeBounds(node, begin, end);

    // 叶子节点检查
    if (end - begin <= maxLeafSize) {
      return;
    }

    // 选择分割轴（最大范围）
    const isVertical = (node.maxX - node.minX) > (node.maxY - node.minY);
    const splitValue = isVertical
      ? (node.maxX + node.minX) * 0.5
      : (node.maxY + node.minY) * 0.5;

    // 按分割值划分元素（三路划分）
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
        // 交换元素
        const temp = this.elements[left];
        this.elements[left] = this.elements[right - 1];
        this.elements[right - 1] = temp;

        // 更新句柄映射
        const handleLeft = this.elementToHandle.get(this.elements[left])!;
        const handleRight = this.elementToHandle.get(this.elements[right - 1])!;
        this.handleToIndex.set(handleLeft, left);
        this.handleToIndex.set(handleRight, right - 1);

        left++;
        right--;
      }
    }

    // 处理退化情况（所有元素在一侧）
    let leftSize = left - begin;
    if (leftSize === 0) {
      leftSize = 1;
      left++;
      right++;
    }

    // 递归构建子节点
    node.left = nodeIndex + 1;
    node.right = nodeIndex + 2 * leftSize;

    this.buildRecursive(begin, left, node.left, maxLeafSize);
    this.buildRecursive(left, end, node.right, maxLeafSize);
  }

  /**
   * 递归查询边界
   */
  private queryBoundsRecursive(
    nodeIndex: number,
    bounds: AABB2D,
    callback: QueryCallback<TElement>
  ): void | boolean {
    const node = this.nodes[nodeIndex];
    const maxLeafSize = this.config.maxLeafSize ?? KdTree2D.DEFAULT_MAX_LEAF_SIZE;

    // 检查节点 AABB 是否与查询边界相交
    if (!this.nodeIntersectsBounds(node, bounds)) {
      return;
    }

    if (node.end - node.begin <= maxLeafSize) {
      // 叶子节点 - 测试所有元素
      for (let i = node.begin; i < node.end; i++) {
        const result = callback(this.elements[i]);
        if (result === false) return false;
      }
      return;
    }

    // 内部节点 - 递归
    const resultLeft = this.queryBoundsRecursive(node.left, bounds, callback);
    if (resultLeft === false) return false;

    return this.queryBoundsRecursive(node.right, bounds, callback);
  }

  /**
   * 递归查询球体
   */
  private querySphereRecursive(
    nodeIndex: number,
    center: IVector2,
    radiusSq: number,
    callback: QueryCallback<TElement>
  ): void | boolean {
    const node = this.nodes[nodeIndex];
    const maxLeafSize = this.config.maxLeafSize ?? KdTree2D.DEFAULT_MAX_LEAF_SIZE;

    // 计算 AABB 到球心的距离
    const distSq = this.computeAABBDistanceSq(node, center);
    if (distSq > radiusSq) {
      return; // 节点 AABB 距离球体太远
    }

    if (node.end - node.begin <= maxLeafSize) {
      // 叶子节点 - 测试所有元素
      for (let i = node.begin; i < node.end; i++) {
        const result = callback(this.elements[i]);
        if (result === false) return false;
      }
      return;
    }

    // 内部节点 - 优先访问更近的子节点以获得更好的剪枝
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
   * 计算节点的 AABB 边界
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
   * 计算点到 AABB 的平方距离
   * 如果点在 AABB 内则返回 0
   */
  private computeAABBDistanceSq(node: KdTreeNode, point: IVector2): number {
    const dx = Math.max(0, Math.max(node.minX - point.x, point.x - node.maxX));
    const dy = Math.max(0, Math.max(node.minY - point.y, point.y - node.maxY));
    return dx * dx + dy * dy;
  }

  /**
   * 检查节点 AABB 是否与查询边界相交
   */
  private nodeIntersectsBounds(node: KdTreeNode, bounds: AABB2D): boolean {
    return node.minX <= bounds.maxX &&
           node.maxX >= bounds.minX &&
           node.minY <= bounds.maxY &&
           node.maxY >= bounds.minY;
  }

  /**
   * 获取元素边界的中心
   */
  private getBoundsCenter(element: TElement): Vector2 {
    const bounds = this.semantics.getBounds(element);
    return new Vector2(
      (bounds.minX + bounds.maxX) * 0.5,
      (bounds.minY + bounds.maxY) * 0.5
    );
  }

  /**
   * 计算树的最大深度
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
   * 计算每个叶子节点的平均元素数量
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
