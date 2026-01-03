import { IVec2Like, Vec2 } from '../../../../core/src/primitives/Vector2';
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
import { ISplitStrategy, SplitPlane } from '../../../../core/src/interfaces/ISplitStrategy';
import { IVisibilityIndex } from '../../../../core/src/interfaces/IVisibilityIndex';
import { BinaryMinHeap } from '../kdtree/BinaryMinHeap';

/**
 * BSP 树节点
 */
export class BspTreeNode {
  /** 元素数组中的起始索引 */
  begin: number = 0;
  /** 元素数组中的结束索引 (不包含) */
  end: number = 0;
  /** 左子节点索引 (-1 表示无) */
  left: number = -1;
  /** 右子节点索引 (-1 表示无) */
  right: number = -1;
  /** 分割平面 */
  splitPlane: SplitPlane | null = null;
  /** AABB 边界 - 内联存储避免对象分配 */
  minX: number = 0;
  minY: number = 0;
  maxX: number = 0;
  maxY: number = 0;
}

/**
 * BinarySpaceTree2D 配置
 */
export interface BinarySpaceTree2DConfig {
  /** 叶子节点最大元素数 (默认: 10) */
  maxLeafSize?: number;
  /** 最大树深度 (默认: 20) */
  maxDepth?: number;
}

/**
 * 统一的二叉空间树实现
 *
 * 通过策略模式支持不同的分割方式：
 * - AxisAlignedSplit: KD-Tree 轴对齐分割 (用于点/圆)
 * - LineSplit: BSP-Tree 线段分割 (用于障碍物/墙壁)
 *
 * **主要特性：**
 * - 实现 ISpatialIndex2D 接口
 * - 实现 IVisibilityIndex 接口 (可见性查询)
 * - 零 GC 优化
 * - 支持 K 最近邻查询
 * - 支持射线检测
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * // KD-Tree 模式 (点/圆)
 * const kdTree = new BinarySpaceTree2D(
 *   new CircleSemantics(),
 *   new AxisAlignedSplit(semantics)
 * );
 *
 * // BSP-Tree 模式 (线段/障碍物)
 * const bspTree = new BinarySpaceTree2D(
 *   new LineSegmentSemantics(),
 *   new LineSplit(semantics, elementFactory)
 * );
 * ```
 */
export class BinarySpaceTree2D<TElement>
  implements ISpatialIndex2D<TElement>, IVisibilityIndex {

  private static readonly DEFAULT_MAX_LEAF_SIZE = 10;
  private static readonly DEFAULT_MAX_DEPTH = 20;

  // 数据存储
  private elements: TElement[] = [];
  private nodes: BspTreeNode[] = [];

  // 句柄管理
  private elementToHandle = new Map<TElement, SpatialHandle>();
  private handleToIndex = new Map<SpatialHandle, number>();
  private handleCounter: SpatialHandle = 0;

  // 状态
  private needsRebuild = false;
  private nodeCount = 0;

  /**
   * 创建一个新的 BinarySpaceTree2D
   *
   * @param semantics - 元素语义，定义如何从元素提取空间信息
   * @param splitStrategy - 分割策略，定义如何分割空间
   * @param config - 可选配置
   */
  constructor(
    private readonly semantics: IElementSemantics<TElement, AABB2D>,
    private readonly splitStrategy: ISplitStrategy<TElement, AABB2D>,
    private readonly config: BinarySpaceTree2DConfig = {}
  ) { }

  // ========================================
  // ISpatialIndex2D 实现 - 元素管理
  // ========================================

  /**
   * 插入元素
   */
  insert(element: TElement): SpatialHandle {
    const handle = this.handleCounter++;
    const index = this.elements.length;
    this.elements.push(element);
    this.elementToHandle.set(element, handle);
    this.handleToIndex.set(handle, index);
    this.needsRebuild = true;
    return handle;
  }

  /**
   * 批量插入元素
   */
  insertBatch(elements: readonly TElement[]): SpatialHandle[] {
    const handles: SpatialHandle[] = new Array(elements.length);
    for (let i = 0; i < elements.length; i++) {
      handles[i] = this.insert(elements[i]);
    }
    return handles;
  }

  /**
   * 更新元素
   */
  update(handle: SpatialHandle, element: TElement): void {
    const index = this.handleToIndex.get(handle);
    if (index === undefined) return;

    const oldElement = this.elements[index];
    if (oldElement !== element) {
      this.elementToHandle.delete(oldElement);
      this.elementToHandle.set(element, handle);
    }
    this.elements[index] = element;
    this.needsRebuild = true;
  }

  /**
   * 删除元素
   */
  remove(handle: SpatialHandle): boolean {
    const index = this.handleToIndex.get(handle);
    if (index === undefined) return false;

    const element = this.elements[index];
    this.elementToHandle.delete(element);
    this.handleToIndex.delete(handle);

    // 用最后一个元素填充空位
    const lastIndex = this.elements.length - 1;
    if (index < lastIndex) {
      const lastElement = this.elements[lastIndex];
      this.elements[index] = lastElement;
      const lastHandle = this.elementToHandle.get(lastElement);
      if (lastHandle !== undefined) {
        this.handleToIndex.set(lastHandle, index);
      }
    }

    this.elements.pop();
    this.needsRebuild = true;
    return true;
  }

  /**
   * 批量删除元素
   */
  removeBatch(handles: readonly SpatialHandle[]): number {
    let count = 0;
    for (const handle of handles) {
      if (this.remove(handle)) count++;
    }
    return count;
  }

  /**
   * 清空所有元素
   */
  clear(): void {
    this.elements = [];
    this.nodes = [];
    this.elementToHandle.clear();
    this.handleToIndex.clear();
    this.needsRebuild = false;
    this.nodeCount = 0;
  }

  /**
   * 重建树
   */
  rebuild(): void {
    if (this.elements.length === 0) {
      this.nodes = [];
      this.needsRebuild = false;
      this.nodeCount = 0;
      return;
    }

    // 预分配节点
    const maxNodes = 2 * this.elements.length + 1;
    if (this.nodes.length < maxNodes) {
      this.nodes = new Array(maxNodes);
      for (let i = 0; i < maxNodes; i++) {
        this.nodes[i] = new BspTreeNode();
      }
    }

    this.nodeCount = 1;

    const maxLeafSize = this.config.maxLeafSize ?? BinarySpaceTree2D.DEFAULT_MAX_LEAF_SIZE;
    const maxDepth = this.config.maxDepth ?? BinarySpaceTree2D.DEFAULT_MAX_DEPTH;

    this.buildRecursive(0, this.elements.length, 0, maxLeafSize, maxDepth, 0);
    this.needsRebuild = false;
  }

  /**
   * 递归构建树
   */
  private buildRecursive(
    begin: number,
    end: number,
    nodeIndex: number,
    maxLeafSize: number,
    maxDepth: number,
    depth: number
  ): void {
    const node = this.nodes[nodeIndex];
    node.begin = begin;
    node.end = end;
    node.left = -1;
    node.right = -1;
    node.splitPlane = null;

    // 计算节点边界
    this.computeNodeBounds(node, begin, end);

    // 叶子节点检查
    if (end - begin <= maxLeafSize || depth >= maxDepth) {
      return;
    }

    const bounds = new AABB2D(node.minX, node.minY, node.maxX, node.maxY);

    // 使用策略选择分割平面
    const elementsSlice = this.elements.slice(begin, end);
    const splitPlane = this.splitStrategy.selectSplitPlane(elementsSlice, bounds, depth);

    if (!splitPlane) {
      return; // 无法分割，作为叶子节点
    }

    node.splitPlane = splitPlane;

    // 使用策略执行分割
    const splitResult = this.splitStrategy.split(elementsSlice, splitPlane);

    // 处理新创建的元素 (如果有)
    if (splitResult.newElements && splitResult.newElements.length > 0) {
      for (const newElement of splitResult.newElements) {
        const handle = this.handleCounter++;
        const index = this.elements.length;
        this.elements.push(newElement);
        this.elementToHandle.set(newElement, handle);
        this.handleToIndex.set(handle, index);
      }
    }

    const leftCount = splitResult.leftElements.length;
    const rightCount = splitResult.rightElements.length;

    // 检查是否成功分割
    if (leftCount === 0 || rightCount === 0) {
      return; // 分割失败，作为叶子节点
    }

    // 将分割结果写回元素数组
    let writeIndex = begin;
    for (const elem of splitResult.leftElements) {
      this.elements[writeIndex++] = elem;
    }
    for (const elem of splitResult.rightElements) {
      this.elements[writeIndex++] = elem;
    }

    // 更新句柄映射
    for (let i = begin; i < end; i++) {
      const handle = this.elementToHandle.get(this.elements[i]);
      if (handle !== undefined) {
        this.handleToIndex.set(handle, i);
      }
    }

    // 递归构建子节点
    const splitPoint = begin + leftCount;
    node.left = this.nodeCount++;
    node.right = this.nodeCount++;

    this.buildRecursive(begin, splitPoint, node.left, maxLeafSize, maxDepth, depth + 1);
    this.buildRecursive(splitPoint, end, node.right, maxLeafSize, maxDepth, depth + 1);
  }

  // ========================================
  // ISpatialIndex2D 实现 - 查询
  // ========================================

  /**
   * 查询 AABB 范围内的元素
   */
  queryBounds(
    bounds: AABB2D,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0) return 0;

    return this.queryBoundsRecursive(0, bounds, callback, filter);
  }

  private queryBoundsRecursive(
    nodeIndex: number,
    bounds: AABB2D,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const node = this.nodes[nodeIndex];
    let count = 0;

    // AABB 相交测试
    if (!this.nodeIntersectsBounds(node, bounds)) {
      return 0;
    }

    const maxLeafSize = this.config.maxLeafSize ?? BinarySpaceTree2D.DEFAULT_MAX_LEAF_SIZE;

    // 叶子节点
    if (node.end - node.begin <= maxLeafSize || node.left === -1) {
      for (let i = node.begin; i < node.end; i++) {
        const element = this.elements[i];
        if (filter && !filter.test(element)) continue;
        if (this.semantics.isValid && !this.semantics.isValid(element)) continue;

        const elemBounds = this.semantics.getBounds(element);
        if (bounds.intersects(elemBounds)) {
          const result = callback(element);
          count++;
          if (result === false) return count;
        }
      }
      return count;
    }

    // 内部节点
    if (node.left !== -1) {
      count += this.queryBoundsRecursive(node.left, bounds, callback, filter);
    }
    if (node.right !== -1) {
      count += this.queryBoundsRecursive(node.right, bounds, callback, filter);
    }

    return count;
  }

  /**
   * 查询球形范围内的元素
   */
  querySphere(
    center: IVec2Like,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0) return 0;

    const radiusSq = radius * radius;
    return this.querySphereRecursive(0, center, radius, radiusSq, callback, filter);
  }

  private querySphereRecursive(
    nodeIndex: number,
    center: IVec2Like,
    radius: number,
    radiusSq: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const node = this.nodes[nodeIndex];
    let count = 0;

    // AABB 到球心距离测试
    const distSq = this.computeAABBDistanceSq(node, center);
    if (distSq > radiusSq) {
      return 0;
    }

    const maxLeafSize = this.config.maxLeafSize ?? BinarySpaceTree2D.DEFAULT_MAX_LEAF_SIZE;

    // 叶子节点
    if (node.end - node.begin <= maxLeafSize || node.left === -1) {
      for (let i = node.begin; i < node.end; i++) {
        const element = this.elements[i];
        if (filter && !filter.test(element)) continue;
        if (this.semantics.isValid && !this.semantics.isValid(element)) continue;

        const pos = this.semantics.getPosition?.(element) ?? this.getBoundsCenter(element);
        const d = Vec2.squaredDistance(center, pos);

        // 使用合并半径检测：元素半径 + 查询半径
        const elementRadius = this.semantics.getRadius(element);
        const combinedRadius = radius + elementRadius;
        if (d <= combinedRadius * combinedRadius) {
          const result = callback(element, d);
          count++;
          if (result === false) return count;
        }
      }
      return count;
    }

    // 内部节点 - 使用分割平面确定遍历顺序
    if (node.splitPlane) {
      const signedDist = this.splitStrategy.signedDistance(center, node.splitPlane);

      if (signedDist < 0) {
        // 点在左侧，先遍历左子树
        if (node.left !== -1) {
          count += this.querySphereRecursive(node.left, center, radius, radiusSq, callback, filter);
        }
        // 如果点到分割面的距离小于半径，也遍历右子树
        const planeDist = this.splitStrategy.distanceSq?.(center, node.splitPlane) ?? (signedDist * signedDist);
        if (planeDist <= radiusSq && node.right !== -1) {
          count += this.querySphereRecursive(node.right, center, radius, radiusSq, callback, filter);
        }
      } else {
        // 点在右侧，先遍历右子树
        if (node.right !== -1) {
          count += this.querySphereRecursive(node.right, center, radius, radiusSq, callback, filter);
        }
        const planeDist = this.splitStrategy.distanceSq?.(center, node.splitPlane) ?? (signedDist * signedDist);
        if (planeDist <= radiusSq && node.left !== -1) {
          count += this.querySphereRecursive(node.left, center, radius, radiusSq, callback, filter);
        }
      }
    } else {
      // 无分割平面，遍历两侧
      if (node.left !== -1) {
        count += this.querySphereRecursive(node.left, center, radius, radiusSq, callback, filter);
      }
      if (node.right !== -1) {
        count += this.querySphereRecursive(node.right, center, radius, radiusSq, callback, filter);
      }
    }

    return count;
  }

  /**
   * 查询 K 最近邻
   */
  queryKNearest(
    point: IVec2Like,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0 || k <= 0) return 0;

    const heap = new BinaryMinHeap<{ element: TElement; distSq: number }>(
      (a, b) => b.distSq - a.distSq // 最大堆 (距离最远的在顶部)
    );

    let maxDistSq = maxDistance * maxDistance;
    this.queryKNearestRecursive(0, point, k, maxDistSq, heap, filter);

    // 按距离排序输出
    const results = heap.toSortedArray();
    let count = 0;
    for (const result of results) {
      const r = callback(result.element, result.distSq);
      count++;
      if (r === false) break;
    }

    return count;
  }

  private queryKNearestRecursive(
    nodeIndex: number,
    point: IVec2Like,
    k: number,
    maxDistSq: number,
    heap: BinaryMinHeap<{ element: TElement; distSq: number }>,
    filter?: IFilter<TElement>
  ): void {
    const node = this.nodes[nodeIndex];

    // AABB 距离剪枝
    const distSq = this.computeAABBDistanceSq(node, point);
    if (distSq > maxDistSq && heap.size() >= k) {
      return;
    }

    const maxLeafSize = this.config.maxLeafSize ?? BinarySpaceTree2D.DEFAULT_MAX_LEAF_SIZE;

    // 叶子节点
    if (node.end - node.begin <= maxLeafSize || node.left === -1) {
      for (let i = node.begin; i < node.end; i++) {
        const element = this.elements[i];
        if (filter && !filter.test(element)) continue;
        if (this.semantics.isValid && !this.semantics.isValid(element)) continue;

        const pos = this.semantics.getPosition?.(element) ?? this.getBoundsCenter(element);
        const d = Vec2.squaredDistance(point, pos);

        if (d <= maxDistSq) {
          if (heap.size() < k) {
            heap.push({ element, distSq: d });
          } else if (d < heap.peek()!.distSq) {
            heap.pop();
            heap.push({ element, distSq: d });
          }
        }
      }
      return;
    }

    // 内部节点 - 优先遍历更近的子树
    if (node.splitPlane) {
      const signedDist = this.splitStrategy.signedDistance(point, node.splitPlane);
      const firstChild = signedDist < 0 ? node.left : node.right;
      const secondChild = signedDist < 0 ? node.right : node.left;

      if (firstChild !== -1) {
        this.queryKNearestRecursive(firstChild, point, k, maxDistSq, heap, filter);
      }

      // 更新最大距离
      if (heap.size() >= k) {
        maxDistSq = heap.peek()!.distSq;
      }

      // 检查是否需要遍历另一侧
      const planeDist = this.splitStrategy.distanceSq?.(point, node.splitPlane) ?? (signedDist * signedDist);
      if (planeDist <= maxDistSq && secondChild !== -1) {
        this.queryKNearestRecursive(secondChild, point, k, maxDistSq, heap, filter);
      }
    } else {
      if (node.left !== -1) {
        this.queryKNearestRecursive(node.left, point, k, maxDistSq, heap, filter);
      }
      if (node.right !== -1) {
        this.queryKNearestRecursive(node.right, point, k, maxDistSq, heap, filter);
      }
    }
  }

  /**
   * 射线检测
   */
  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0) return 0;

    // 简化实现：使用球形查询沿射线方向
    // TODO: 实现更高效的射线-树遍历
    const results: { element: TElement; distSq: number }[] = [];

    this.querySphere(ray.origin, maxDistance, (element, distSq) => {
      results.push({ element, distSq: distSq ?? 0 });
    }, filter);

    // 按距离排序
    results.sort((a, b) => a.distSq - b.distSq);

    let count = 0;
    for (const result of results) {
      const r = callback(result.element, result.distSq);
      count++;
      if (r === false) break;
    }

    return count;
  }

  /**
   * 查询扇形区域内的元素
   */
  querySector(
    origin: IVec2Like,
    direction: IVec2Like,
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

  /**
   * 查询旋转矩形区域内的元素
   */
  queryOrientedBox(
    center: IVec2Like,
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

  // ========================================
  // IVisibilityIndex 实现
  // ========================================

  /**
   * 查询两点之间的可见性
   *
   * 检查两点之间是否有障碍物阻挡。
   * 主要用于 BSP-Tree (线段分割) 模式。
   */
  queryVisibility(q1: IVec2Like, q2: IVec2Like, radius: number): boolean {
    if (this.needsRebuild) this.rebuild();
    if (this.elements.length === 0) return true;

    return this.queryVisibilityRecursive(q1, q2, radius, 0);
  }

  private queryVisibilityRecursive(
    q1: IVec2Like,
    q2: IVec2Like,
    radius: number,
    nodeIndex: number
  ): boolean {
    const node = this.nodes[nodeIndex];

    // 叶子节点 - 无障碍物
    if (node.left === -1) {
      return true;
    }

    if (!node.splitPlane) {
      return true;
    }

    // 计算两点相对于分割面的位置
    const dist1 = this.splitStrategy.signedDistance(q1, node.splitPlane);
    const dist2 = this.splitStrategy.signedDistance(q2, node.splitPlane);

    const radiusSq = radius * radius;

    if (dist1 >= 0 && dist2 >= 0) {
      // 两点都在右侧
      return this.queryVisibilityRecursive(q1, q2, radius, node.right) &&
        (dist1 * dist1 >= radiusSq && dist2 * dist2 >= radiusSq ||
          this.queryVisibilityRecursive(q1, q2, radius, node.left));
    }

    if (dist1 <= 0 && dist2 <= 0) {
      // 两点都在左侧
      return this.queryVisibilityRecursive(q1, q2, radius, node.left) &&
        (dist1 * dist1 >= radiusSq && dist2 * dist2 >= radiusSq ||
          this.queryVisibilityRecursive(q1, q2, radius, node.right));
    }

    if (dist1 >= 0 && dist2 <= 0) {
      // q1 在右侧，q2 在左侧 - 可以看穿
      return this.queryVisibilityRecursive(q1, q2, radius, node.left) &&
        this.queryVisibilityRecursive(q1, q2, radius, node.right);
    }

    // q1 在左侧，q2 在右侧
    // 检查分割线段是否阻挡视线
    if (node.splitPlane.type === 'line' && node.splitPlane.lineStart && node.splitPlane.lineEnd) {
      const invLengthQ = 1.0 / Vec2.squaredDistance(q1, q2);
      const point1LeftOfQ = this.leftOf(q1, q2, node.splitPlane.lineStart);
      const point2LeftOfQ = this.leftOf(q1, q2, node.splitPlane.lineEnd);

      if (point1LeftOfQ * point2LeftOfQ >= 0 &&
        point1LeftOfQ * point1LeftOfQ * invLengthQ > radiusSq &&
        point2LeftOfQ * point2LeftOfQ * invLengthQ > radiusSq) {
        return this.queryVisibilityRecursive(q1, q2, radius, node.left) &&
          this.queryVisibilityRecursive(q1, q2, radius, node.right);
      }

      return false; // 被阻挡
    }

    return this.queryVisibilityRecursive(q1, q2, radius, node.left) &&
      this.queryVisibilityRecursive(q1, q2, radius, node.right);
  }

  // ========================================
  // 辅助方法
  // ========================================

  private computeNodeBounds(node: BspTreeNode, begin: number, end: number): void {
    if (begin >= end) {
      node.minX = node.maxX = node.minY = node.maxY = 0;
      return;
    }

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

  private computeAABBDistanceSq(node: BspTreeNode, point: IVec2Like): number {
    const dx = Math.max(0, Math.max(node.minX - point.x, point.x - node.maxX));
    const dy = Math.max(0, Math.max(node.minY - point.y, point.y - node.maxY));
    return dx * dx + dy * dy;
  }

  private nodeIntersectsBounds(node: BspTreeNode, bounds: AABB2D): boolean {
    return node.minX <= bounds.maxX && node.maxX >= bounds.minX &&
      node.minY <= bounds.maxY && node.maxY >= bounds.minY;
  }

  private getBoundsCenter(element: TElement): IVec2Like {
    const bounds = this.semantics.getBounds(element);
    return {
      x: (bounds.minX + bounds.maxX) * 0.5,
      y: (bounds.minY + bounds.maxY) * 0.5
    };
  }

  private leftOf(a: IVec2Like, b: IVec2Like, c: IVec2Like): number {
    return (a.x - c.x) * (b.y - a.y) - (a.y - c.y) * (b.x - a.x);
  }

  // ========================================
  // 统计信息
  // ========================================

  getStats(): SpatialIndexStats {
    return {
      elementCount: this.elements.length,
      nodeCount: this.nodeCount,
      maxDepth: this.elements.length > 0 ? this.computeMaxDepth(0, 0) : 0,
      averageElementsPerLeaf: this.computeAverageElementsPerLeaf()
    };
  }

  private computeMaxDepth(nodeIndex: number, currentDepth: number): number {
    const node = this.nodes[nodeIndex];
    const maxLeafSize = this.config.maxLeafSize ?? BinarySpaceTree2D.DEFAULT_MAX_LEAF_SIZE;

    if (node.end - node.begin <= maxLeafSize || node.left === -1) {
      return currentDepth + 1;
    }

    const leftDepth = this.computeMaxDepth(node.left, currentDepth + 1);
    const rightDepth = this.computeMaxDepth(node.right, currentDepth + 1);
    return Math.max(leftDepth, rightDepth);
  }

  private computeAverageElementsPerLeaf(): number {
    if (this.elements.length === 0) return 0;

    let totalLeaves = 0;
    let totalElements = 0;

    const traverse = (nodeIndex: number) => {
      const node = this.nodes[nodeIndex];
      const maxLeafSize = this.config.maxLeafSize ?? BinarySpaceTree2D.DEFAULT_MAX_LEAF_SIZE;

      if (node.end - node.begin <= maxLeafSize || node.left === -1) {
        totalLeaves++;
        totalElements += node.end - node.begin;
      } else {
        traverse(node.left);
        traverse(node.right);
      }
    };

    traverse(0);
    return totalLeaves > 0 ? totalElements / totalLeaves : 0;
  }

  // ========================================
  // 访问器
  // ========================================

  /**
   * 获取元素数量
   */
  getElementCount(): number {
    return this.elements.length;
  }

  /**
   * 检查是否需要重建
   */
  needsUpdate(): boolean {
    return this.needsRebuild;
  }
}
