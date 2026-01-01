import { IVector2 } from '../../../../core/src/primitives/Vector2';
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
import { BinaryMinHeap } from '../kdtree/BinaryMinHeap';

/**
 * 优化版 2D 哈希网格配置
 */
export interface HashGrid2DOptimizedConfig {
  /**
   * 每个单元格的世界单位大小
   * 默认值：10
   *
   * 指南：
   * - cellSize ≈ 2 × 平均查询半径（最优）
   * - cellSize ≈ 2 × 最大元素半径（良好默认值）
   */
  cellSize?: number;

  /**
   * 初始容量（预分配的元素槽位数）
   * 默认值：1024
   */
  initialCapacity?: number;
}

/**
 * 无效索引常量
 */
const INVALID_INDEX = -1;

/**
 * 优化版 2D 空间哈希网格实现
 *
 * 参考设计：
 * - Unity DOTS: NativeMultiHashMap + SoA 布局
 * - Unreal Engine: Hierarchical Spatial Hash Grid
 * - HSHG: O(1) 插入/删除的侵入式链表
 * - Game Programming Patterns: 对象池
 *
 * **性能特征：**
 * - 插入：O(1) - 对象池 + 头插法
 * - 更新（无跨格）：O(1) - 增量检测
 * - 更新（跨格）：O(k) - k = 单元格数
 * - 删除：O(1) - 空闲链表
 * - 查询：O(cells × density) - 查询 ID 去重
 * - K-Nearest：O(n log k) - 堆优化
 * - 内存分配：运行时零分配
 *
 * @template TElement - 元素类型
 */
export class HashGrid2DOptimized<TElement> implements ISpatialIndex2D<TElement> {
  // ==================== 常量 ====================
  private static readonly DEFAULT_CELL_SIZE = 10;
  private static readonly DEFAULT_INITIAL_CAPACITY = 1024;

  // ==================== 配置 ====================
  private readonly cellSize: number;
  private readonly invCellSize: number;

  // ==================== SoA 数据布局 ====================
  // 所有数组保持相同长度，通过索引关联

  /** 元素引用数组 */
  private elements: TElement[];

  /** 句柄数组（与 elements 并行） */
  private handles: SpatialHandle[];

  /** X 坐标（Float32Array 用于 cache 友好） */
  private posX: Float32Array;

  /** Y 坐标 */
  private posY: Float32Array;

  /** 元素半径 */
  private radius: Float32Array;

  /** 单元格内链表：下一个元素索引（-1 表示链表尾） */
  private nextInCell: Int32Array;

  /** 单元格内链表：上一个元素索引（-1 表示链表头，用于 O(1) 删除） */
  private prevInCell: Int32Array;

  /** 当前所在单元格哈希值 */
  private cellHash: Int32Array;

  /** 缓存的单元格 X 坐标 */
  private cachedCellX: Int32Array;

  /** 缓存的单元格 Y 坐标 */
  private cachedCellY: Int32Array;

  /** 最后访问的查询 ID（用于去重） */
  private lastQueryId: Uint32Array;

  // ==================== 稀疏单元格存储 ====================
  /** 单元格头指针：hash -> 第一个元素索引 */
  private readonly cellHeads: Map<number, number>;

  // ==================== 对象池 ====================
  /** 空闲槽位链表头 */
  private freeListHead: number = INVALID_INDEX;

  /** 当前容量 */
  private capacity: number;

  /** 实际元素数量 */
  private elementCount: number = 0;

  // ==================== 句柄管理 ====================
  /** 下一个句柄值 */
  private nextHandle: SpatialHandle = 1;

  /** 句柄到索引的映射 */
  private readonly handleToIndex: Map<SpatialHandle, number>;

  // ==================== 查询优化 ====================
  /** 当前查询 ID */
  private queryId: number = 0;

  /** K-Nearest 查询用的堆（可复用） */
  private knnHeap: BinaryMinHeap<{ index: number; distSq: number }> | null = null;

  // ==================== 语义 ====================
  private readonly semantics: IElementSemantics<TElement, AABB2D>;

  /**
   * 创建优化版 HashGrid2D
   */
  constructor(
    semantics: IElementSemantics<TElement, AABB2D>,
    config?: HashGrid2DOptimizedConfig
  ) {
    this.semantics = semantics;
    this.cellSize = config?.cellSize ?? HashGrid2DOptimized.DEFAULT_CELL_SIZE;
    this.invCellSize = 1 / this.cellSize;

    this.capacity = config?.initialCapacity ?? HashGrid2DOptimized.DEFAULT_INITIAL_CAPACITY;

    // 初始化 SoA 数组
    this.elements = new Array(this.capacity);
    this.handles = new Array(this.capacity);
    this.posX = new Float32Array(this.capacity);
    this.posY = new Float32Array(this.capacity);
    this.radius = new Float32Array(this.capacity);
    this.nextInCell = new Int32Array(this.capacity).fill(INVALID_INDEX);
    this.prevInCell = new Int32Array(this.capacity).fill(INVALID_INDEX);
    this.cellHash = new Int32Array(this.capacity);
    this.cachedCellX = new Int32Array(this.capacity);
    this.cachedCellY = new Int32Array(this.capacity);
    this.lastQueryId = new Uint32Array(this.capacity);

    // 初始化稀疏存储
    this.cellHeads = new Map();
    this.handleToIndex = new Map();
  }

  // ==================== 哈希函数 ====================

  /**
   * 计算单元格哈希值
   * 使用大质数异或获得良好分布
   */
  private computeHash(cellX: number, cellY: number): number {
    const x = cellX | 0;
    const y = cellY | 0;
    return ((x * 73856093) ^ (y * 19349663)) | 0;
  }

  /**
   * 从元素获取位置
   */
  private getElementPosition(element: TElement): IVector2 {
    if (this.semantics.getPosition) {
      return this.semantics.getPosition(element);
    }
    const bounds = this.semantics.getBounds(element);
    return {
      x: (bounds.minX + bounds.maxX) * 0.5,
      y: (bounds.minY + bounds.maxY) * 0.5
    };
  }

  // ==================== 容量管理 ====================

  /**
   * 确保有足够容量
   */
  private ensureCapacity(requiredIndex: number): void {
    if (requiredIndex < this.capacity) return;

    const newCapacity = Math.max(this.capacity * 2, requiredIndex + 1);

    // 扩展所有数组
    const newElements = new Array(newCapacity);
    const newHandles = new Array(newCapacity);
    const newPosX = new Float32Array(newCapacity);
    const newPosY = new Float32Array(newCapacity);
    const newRadius = new Float32Array(newCapacity);
    const newNextInCell = new Int32Array(newCapacity).fill(INVALID_INDEX);
    const newPrevInCell = new Int32Array(newCapacity).fill(INVALID_INDEX);
    const newCellHash = new Int32Array(newCapacity);
    const newCachedCellX = new Int32Array(newCapacity);
    const newCachedCellY = new Int32Array(newCapacity);
    const newLastQueryId = new Uint32Array(newCapacity);

    // 复制旧数据
    for (let i = 0; i < this.capacity; i++) {
      newElements[i] = this.elements[i];
      newHandles[i] = this.handles[i];
    }
    newPosX.set(this.posX);
    newPosY.set(this.posY);
    newRadius.set(this.radius);
    newNextInCell.set(this.nextInCell);
    newPrevInCell.set(this.prevInCell);
    newCellHash.set(this.cellHash);
    newCachedCellX.set(this.cachedCellX);
    newCachedCellY.set(this.cachedCellY);
    newLastQueryId.set(this.lastQueryId);

    // 替换数组
    this.elements = newElements;
    this.handles = newHandles;
    this.posX = newPosX;
    this.posY = newPosY;
    this.radius = newRadius;
    this.nextInCell = newNextInCell;
    this.prevInCell = newPrevInCell;
    this.cellHash = newCellHash;
    this.cachedCellX = newCachedCellX;
    this.cachedCellY = newCachedCellY;
    this.lastQueryId = newLastQueryId;

    this.capacity = newCapacity;
  }

  // ==================== 对象池操作 ====================

  /**
   * 从对象池获取空闲槽位
   */
  private acquireSlot(): number {
    if (this.freeListHead !== INVALID_INDEX) {
      // 从空闲链表取出
      const index = this.freeListHead;
      this.freeListHead = this.nextInCell[index];
      return index;
    }

    // 分配新槽位
    const index = this.elementCount;
    this.ensureCapacity(index);
    return index;
  }

  /**
   * 将槽位归还对象池
   */
  private releaseSlot(index: number): void {
    // 清理槽位数据
    this.elements[index] = undefined as any;
    this.handles[index] = 0;

    // 加入空闲链表
    this.nextInCell[index] = this.freeListHead;
    this.prevInCell[index] = INVALID_INDEX;
    this.freeListHead = index;
  }

  // ==================== 单元格链表操作 ====================

  /**
   * 将元素添加到单元格（头插法）
   */
  private addToCell(hash: number, index: number): void {
    const oldHead = this.cellHeads.get(hash) ?? INVALID_INDEX;

    // 更新新元素的链表指针
    this.nextInCell[index] = oldHead;
    this.prevInCell[index] = INVALID_INDEX;

    // 更新旧头的 prev 指针
    if (oldHead !== INVALID_INDEX) {
      this.prevInCell[oldHead] = index;
    }

    // 更新单元格头
    this.cellHeads.set(hash, index);
    this.cellHash[index] = hash;
  }

  /**
   * 从单元格移除元素（O(1) 双向链表删除）
   */
  private removeFromCell(index: number): void {
    const hash = this.cellHash[index];
    const prev = this.prevInCell[index];
    const next = this.nextInCell[index];

    if (prev === INVALID_INDEX) {
      // 是链表头
      if (next === INVALID_INDEX) {
        // 单元格变空，删除
        this.cellHeads.delete(hash);
      } else {
        // 更新头指针
        this.cellHeads.set(hash, next);
        this.prevInCell[next] = INVALID_INDEX;
      }
    } else {
      // 不是链表头
      this.nextInCell[prev] = next;
      if (next !== INVALID_INDEX) {
        this.prevInCell[next] = prev;
      }
    }

    // 清理指针
    this.nextInCell[index] = INVALID_INDEX;
    this.prevInCell[index] = INVALID_INDEX;
  }

  // ==================== ISpatialIndex2D 实现 ====================

  insert(element: TElement): SpatialHandle {
    const handle = this.nextHandle++;
    const index = this.acquireSlot();

    // 获取元素空间信息
    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);

    // 计算单元格坐标
    const cellX = Math.floor(pos.x * this.invCellSize);
    const cellY = Math.floor(pos.y * this.invCellSize);
    const hash = this.computeHash(cellX, cellY);

    // 存储数据（SoA 布局）
    this.elements[index] = element;
    this.handles[index] = handle;
    this.posX[index] = pos.x;
    this.posY[index] = pos.y;
    this.radius[index] = r;
    this.cachedCellX[index] = cellX;
    this.cachedCellY[index] = cellY;
    this.lastQueryId[index] = 0;

    // 添加到单元格链表
    this.addToCell(hash, index);

    // 更新映射
    this.handleToIndex.set(handle, index);
    this.elementCount++;

    return handle;
  }

  insertBatch(elements: readonly TElement[]): SpatialHandle[] {
    const handles: SpatialHandle[] = new Array(elements.length);
    for (let i = 0; i < elements.length; i++) {
      handles[i] = this.insert(elements[i]);
    }
    return handles;
  }

  update(handle: SpatialHandle, element: TElement): void {
    const index = this.handleToIndex.get(handle);
    if (index === undefined) return;

    // 获取新位置
    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);

    // 计算新单元格坐标
    const newCellX = Math.floor(pos.x * this.invCellSize);
    const newCellY = Math.floor(pos.y * this.invCellSize);

    // 快速路径：检查是否跨越单元格边界
    if (newCellX === this.cachedCellX[index] && newCellY === this.cachedCellY[index]) {
      // 没有跨格，只更新位置数据
      this.elements[index] = element;
      this.posX[index] = pos.x;
      this.posY[index] = pos.y;
      this.radius[index] = r;
      return;
    }

    // 慢速路径：跨格移动，需要重新分配单元格
    this.removeFromCell(index);

    // 更新数据
    this.elements[index] = element;
    this.posX[index] = pos.x;
    this.posY[index] = pos.y;
    this.radius[index] = r;
    this.cachedCellX[index] = newCellX;
    this.cachedCellY[index] = newCellY;

    // 添加到新单元格
    const newHash = this.computeHash(newCellX, newCellY);
    this.addToCell(newHash, index);
  }

  remove(handle: SpatialHandle): boolean {
    const index = this.handleToIndex.get(handle);
    if (index === undefined) return false;

    // 从单元格链表移除
    this.removeFromCell(index);

    // 从映射移除
    this.handleToIndex.delete(handle);

    // 归还槽位到对象池
    this.releaseSlot(index);
    this.elementCount--;

    return true;
  }

  removeBatch(handles: readonly SpatialHandle[]): number {
    let count = 0;
    for (const handle of handles) {
      if (this.remove(handle)) count++;
    }
    return count;
  }

  clear(): void {
    this.cellHeads.clear();
    this.handleToIndex.clear();
    this.elementCount = 0;
    this.freeListHead = INVALID_INDEX;

    // 重置数组（不释放内存）
    this.nextInCell.fill(INVALID_INDEX);
    this.prevInCell.fill(INVALID_INDEX);
  }

  rebuild(): void {
    // HashGrid 是动态结构，无需重建
  }

  // ==================== 查询方法 ====================

  querySphere(
    center: IVector2,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    let count = 0;

    // 递增查询 ID（用于去重）
    const currentQueryId = ++this.queryId;

    // 处理查询 ID 溢出
    if (this.queryId > 0xFFFFFFFE) {
      this.queryId = 1;
      this.lastQueryId.fill(0);
    }

    // 计算单元格范围
    const minCellX = Math.floor((center.x - radius) * this.invCellSize);
    const maxCellX = Math.floor((center.x + radius) * this.invCellSize);
    const minCellY = Math.floor((center.y - radius) * this.invCellSize);
    const maxCellY = Math.floor((center.y + radius) * this.invCellSize);

    // 遍历所有可能的单元格
    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        let index = this.cellHeads.get(hash) ?? INVALID_INDEX;

        // 遍历单元格内链表
        while (index !== INVALID_INDEX) {
          // 去重检查（O(1) 整数比较）
          if (this.lastQueryId[index] !== currentQueryId) {
            this.lastQueryId[index] = currentQueryId;

            const element = this.elements[index];

            // 过滤器检查
            if (filter && !filter.test(element)) {
              index = this.nextInCell[index];
              continue;
            }

            // 有效性检查
            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              index = this.nextInCell[index];
              continue;
            }

            // 距离检查（使用缓存的位置数据）
            const dx = this.posX[index] - center.x;
            const dy = this.posY[index] - center.y;
            const distSq = dx * dx + dy * dy;

            // 合并半径检测
            const elementRadius = this.radius[index];
            const combinedRadius = radius + elementRadius;

            if (distSq <= combinedRadius * combinedRadius) {
              const result = callback(element, distSq);
              count++;

              if (result === false) return count;
            }
          }

          index = this.nextInCell[index];
        }
      }
    }

    return count;
  }

  queryBounds(
    bounds: AABB2D,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    let count = 0;

    const currentQueryId = ++this.queryId;
    if (this.queryId > 0xFFFFFFFE) {
      this.queryId = 1;
      this.lastQueryId.fill(0);
    }

    const minCellX = Math.floor(bounds.minX * this.invCellSize);
    const maxCellX = Math.floor(bounds.maxX * this.invCellSize);
    const minCellY = Math.floor(bounds.minY * this.invCellSize);
    const maxCellY = Math.floor(bounds.maxY * this.invCellSize);

    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        let index = this.cellHeads.get(hash) ?? INVALID_INDEX;

        while (index !== INVALID_INDEX) {
          if (this.lastQueryId[index] !== currentQueryId) {
            this.lastQueryId[index] = currentQueryId;

            const element = this.elements[index];

            if (filter && !filter.test(element)) {
              index = this.nextInCell[index];
              continue;
            }

            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              index = this.nextInCell[index];
              continue;
            }

            // AABB 相交测试
            const px = this.posX[index];
            const py = this.posY[index];
            const r = this.radius[index];

            if (px + r >= bounds.minX && px - r <= bounds.maxX &&
                py + r >= bounds.minY && py - r <= bounds.maxY) {
              const result = callback(element, 0);
              count++;

              if (result === false) return count;
            }
          }

          index = this.nextInCell[index];
        }
      }
    }

    return count;
  }

  queryKNearest(
    point: IVector2,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (k <= 0) return 0;

    // 复用堆实例（最大堆：距离最大的在顶部）
    if (!this.knnHeap) {
      this.knnHeap = new BinaryMinHeap((a, b) => b.distSq - a.distSq);
    }
    this.knnHeap.clear();

    let currentMaxDistSq = maxDistance * maxDistance;
    const currentQueryId = ++this.queryId;

    if (this.queryId > 0xFFFFFFFE) {
      this.queryId = 1;
      this.lastQueryId.fill(0);
    }

    const minCellX = Math.floor((point.x - maxDistance) * this.invCellSize);
    const maxCellX = Math.floor((point.x + maxDistance) * this.invCellSize);
    const minCellY = Math.floor((point.y - maxDistance) * this.invCellSize);
    const maxCellY = Math.floor((point.y + maxDistance) * this.invCellSize);

    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        let index = this.cellHeads.get(hash) ?? INVALID_INDEX;

        while (index !== INVALID_INDEX) {
          if (this.lastQueryId[index] !== currentQueryId) {
            this.lastQueryId[index] = currentQueryId;

            const element = this.elements[index];

            if (filter && !filter.test(element)) {
              index = this.nextInCell[index];
              continue;
            }

            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              index = this.nextInCell[index];
              continue;
            }

            const dx = this.posX[index] - point.x;
            const dy = this.posY[index] - point.y;
            const distSq = dx * dx + dy * dy;

            // 合并半径
            const elementRadius = this.radius[index];
            const combinedRadius = maxDistance + elementRadius;

            if (distSq <= combinedRadius * combinedRadius) {
              if (this.knnHeap.size() < k) {
                this.knnHeap.push({ index, distSq });
                if (this.knnHeap.size() === k) {
                  currentMaxDistSq = this.knnHeap.peek()!.distSq;
                }
              } else if (distSq < currentMaxDistSq) {
                this.knnHeap.pop();
                this.knnHeap.push({ index, distSq });
                currentMaxDistSq = this.knnHeap.peek()!.distSq;
              }
            }
          }

          index = this.nextInCell[index];
        }
      }
    }

    // 按距离排序输出
    const results = this.knnHeap.toSortedArray();
    let resultCount = 0;

    for (const { index, distSq } of results) {
      const result = callback(this.elements[index], distSq);
      resultCount++;
      if (result === false) break;
    }

    return resultCount;
  }

  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const results: Array<{ element: TElement; t: number }> = [];

    const dirX = ray.direction.x;
    const dirY = ray.direction.y;

    if (Math.abs(dirX) < 1e-10 && Math.abs(dirY) < 1e-10) {
      return 0;
    }

    // DDA 算法遍历单元格
    let cellX = Math.floor(ray.origin.x * this.invCellSize);
    let cellY = Math.floor(ray.origin.y * this.invCellSize);

    const stepX = dirX >= 0 ? 1 : -1;
    const stepY = dirY >= 0 ? 1 : -1;

    const tDeltaX = Math.abs(dirX) > 1e-10 ? Math.abs(this.cellSize / dirX) : Infinity;
    const tDeltaY = Math.abs(dirY) > 1e-10 ? Math.abs(this.cellSize / dirY) : Infinity;

    let tMaxX: number;
    let tMaxY: number;

    if (Math.abs(dirX) > 1e-10) {
      const nextBoundaryX = (cellX + (stepX > 0 ? 1 : 0)) * this.cellSize;
      tMaxX = (nextBoundaryX - ray.origin.x) / dirX;
    } else {
      tMaxX = Infinity;
    }

    if (Math.abs(dirY) > 1e-10) {
      const nextBoundaryY = (cellY + (stepY > 0 ? 1 : 0)) * this.cellSize;
      tMaxY = (nextBoundaryY - ray.origin.y) / dirY;
    } else {
      tMaxY = Infinity;
    }

    let t = 0;
    const currentQueryId = ++this.queryId;

    if (this.queryId > 0xFFFFFFFE) {
      this.queryId = 1;
      this.lastQueryId.fill(0);
    }

    while (t <= maxDistance) {
      const hash = this.computeHash(cellX, cellY);
      let index = this.cellHeads.get(hash) ?? INVALID_INDEX;

      while (index !== INVALID_INDEX) {
        if (this.lastQueryId[index] !== currentQueryId) {
          this.lastQueryId[index] = currentQueryId;

          const element = this.elements[index];

          if (filter && !filter.test(element)) {
            index = this.nextInCell[index];
            continue;
          }

          if (this.semantics.isValid && !this.semantics.isValid(element)) {
            index = this.nextInCell[index];
            continue;
          }

          // 射线-圆相交
          const hitT = this.rayCircleIntersect(ray, index);
          if (hitT !== null && hitT >= 0 && hitT <= maxDistance) {
            results.push({ element, t: hitT });
          }
        }

        index = this.nextInCell[index];
      }

      if (tMaxX < tMaxY) {
        t = tMaxX;
        tMaxX += tDeltaX;
        cellX += stepX;
      } else {
        t = tMaxY;
        tMaxY += tDeltaY;
        cellY += stepY;
      }
    }

    // 按命中距离排序
    results.sort((a, b) => a.t - b.t);

    let count = 0;
    for (const { element, t: hitT } of results) {
      const result = callback(element, hitT * hitT);
      count++;
      if (result === false) break;
    }

    return count;
  }

  /**
   * 射线-圆相交测试
   */
  private rayCircleIntersect(ray: Ray2D, index: number): number | null {
    const px = this.posX[index];
    const py = this.posY[index];
    const r = this.radius[index];

    const ocX = px - ray.origin.x;
    const ocY = py - ray.origin.y;

    const tca = ocX * ray.direction.x + ocY * ray.direction.y;
    const d2 = ocX * ocX + ocY * ocY - tca * tca;
    const r2 = r * r;

    if (d2 > r2) return null;

    const thc = Math.sqrt(r2 - d2);
    let t0 = tca - thc;
    let t1 = tca + thc;

    if (t0 > t1) {
      const tmp = t0;
      t0 = t1;
      t1 = tmp;
    }

    if (t0 < 0) {
      t0 = t1;
      if (t0 < 0) return null;
    }

    return t0;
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

    // 直接实现，避免 O(n) 的反向查找
    const currentQueryId = ++this.queryId;
    if (this.queryId > 0xFFFFFFFE) {
      this.queryId = 1;
      this.lastQueryId.fill(0);
    }

    const minCellX = Math.floor((origin.x - radius) * this.invCellSize);
    const maxCellX = Math.floor((origin.x + radius) * this.invCellSize);
    const minCellY = Math.floor((origin.y - radius) * this.invCellSize);
    const maxCellY = Math.floor((origin.y + radius) * this.invCellSize);

    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        let index = this.cellHeads.get(hash) ?? INVALID_INDEX;

        while (index !== INVALID_INDEX) {
          if (this.lastQueryId[index] !== currentQueryId) {
            this.lastQueryId[index] = currentQueryId;

            const element = this.elements[index];

            if (filter && !filter.test(element)) {
              index = this.nextInCell[index];
              continue;
            }

            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              index = this.nextInCell[index];
              continue;
            }

            const px = this.posX[index];
            const py = this.posY[index];
            const dx = px - origin.x;
            const dy = py - origin.y;
            const distSq = dx * dx + dy * dy;

            const elementRadius = this.radius[index];
            const combinedRadius = radius + elementRadius;

            if (distSq <= combinedRadius * combinedRadius) {
              const len = Math.sqrt(distSq);

              // 距离为 0 的情况，认为在扇形内
              if (len < 0.0001) {
                const result = callback(element, 0);
                count++;
                if (result === false) return count;
              } else {
                // 检查角度
                const dot = (dx * direction.x + dy * direction.y) / len;
                if (dot >= cosHalfAngle) {
                  const result = callback(element, distSq);
                  count++;
                  if (result === false) return count;
                }
              }
            }
          }

          index = this.nextInCell[index];
        }
      }
    }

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

    const boundingRadius = Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight);

    // 直接实现，避免 O(n) 的反向查找
    const currentQueryId = ++this.queryId;
    if (this.queryId > 0xFFFFFFFE) {
      this.queryId = 1;
      this.lastQueryId.fill(0);
    }

    const minCellX = Math.floor((center.x - boundingRadius) * this.invCellSize);
    const maxCellX = Math.floor((center.x + boundingRadius) * this.invCellSize);
    const minCellY = Math.floor((center.y - boundingRadius) * this.invCellSize);
    const maxCellY = Math.floor((center.y + boundingRadius) * this.invCellSize);

    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        let index = this.cellHeads.get(hash) ?? INVALID_INDEX;

        while (index !== INVALID_INDEX) {
          if (this.lastQueryId[index] !== currentQueryId) {
            this.lastQueryId[index] = currentQueryId;

            const element = this.elements[index];

            if (filter && !filter.test(element)) {
              index = this.nextInCell[index];
              continue;
            }

            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              index = this.nextInCell[index];
              continue;
            }

            const px = this.posX[index];
            const py = this.posY[index];
            const dx = px - center.x;
            const dy = py - center.y;

            // 转换到 OBB 局部坐标系
            const localX = dx * cos + dy * sin;
            const localY = -dx * sin + dy * cos;

            // 考虑元素半径的 OBB 检测
            const elementRadius = this.radius[index];
            if (Math.abs(localX) <= halfWidth + elementRadius &&
                Math.abs(localY) <= halfHeight + elementRadius) {
              const distSq = dx * dx + dy * dy;
              const result = callback(element, distSq);
              count++;
              if (result === false) return count;
            }
          }

          index = this.nextInCell[index];
        }
      }
    }

    return count;
  }

  // ==================== 统计信息 ====================

  getStats(): SpatialIndexStats {
    let maxElementsInCell = 0;
    let totalElementsInCells = 0;

    this.cellHeads.forEach((headIndex) => {
      let count = 0;
      let index = headIndex;
      while (index !== INVALID_INDEX) {
        count++;
        index = this.nextInCell[index];
      }
      totalElementsInCells += count;
      maxElementsInCell = Math.max(maxElementsInCell, count);
    });

    const cellCount = this.cellHeads.size;
    const averageElementsPerCell = cellCount > 0 ? totalElementsInCells / cellCount : 0;

    return {
      elementCount: this.elementCount,
      nodeCount: cellCount,
      maxDepth: 1,
      averageElementsPerLeaf: averageElementsPerCell,
      memoryUsage: this.estimateMemoryUsage()
    };
  }

  /**
   * 估算内存使用量
   */
  private estimateMemoryUsage(): number {
    // TypedArray 内存
    const typedArrayBytes =
      this.posX.byteLength +
      this.posY.byteLength +
      this.radius.byteLength +
      this.nextInCell.byteLength +
      this.prevInCell.byteLength +
      this.cellHash.byteLength +
      this.cachedCellX.byteLength +
      this.cachedCellY.byteLength +
      this.lastQueryId.byteLength;

    // 普通数组（估算）
    const arrayBytes = this.capacity * 16 * 2; // elements + handles

    // Map 开销
    const mapBytes = (this.cellHeads.size + this.handleToIndex.size) * 24;

    return typedArrayBytes + arrayBytes + mapBytes;
  }

  /**
   * 获取单元格大小
   */
  getCellSize(): number {
    return this.cellSize;
  }

  /**
   * 获取所有元素
   */
  getAllElements(): TElement[] {
    const result: TElement[] = [];
    this.handleToIndex.forEach((index) => {
      result.push(this.elements[index]);
    });
    return result;
  }

  // ==================== 静态工具方法 ====================

  /**
   * 计算 RVO 场景的最优 cellSize
   *
   * 对于 RVO 避障算法，查询半径计算公式：
   *   queryRadius = timeHorizon × maxSpeed + agentRadius
   *
   * 最优 cellSize 应使每次查询只需检查 1-4 个单元格：
   *   optimalCellSize ≈ 2 × queryRadius
   *
   * @param timeHorizon - RVO 时间视野（秒）
   * @param maxSpeed - 最大速度（单位/秒）
   * @param agentRadius - Agent 半径
   * @returns 推荐的 cellSize
   *
   * @example
   * ```typescript
   * // MassAgentExample 参数
   * const cellSize = HashGrid2DOptimized.calculateRVOCellSize(0.5, 90, 4);
   * // 返回 98 (queryRadius=49, cellSize=2×49=98)
   * ```
   */
  static calculateRVOCellSize(
    timeHorizon: number,
    maxSpeed: number,
    agentRadius: number
  ): number {
    const queryRadius = timeHorizon * maxSpeed + agentRadius;
    // 最优 cellSize ≈ 2 × queryRadius
    // 这样每次查询最多检查 2×2 = 4 个单元格
    return Math.ceil(queryRadius * 2);
  }

  /**
   * 根据典型查询半径计算最优 cellSize
   *
   * 当 cellSize ≈ 2 × queryRadius 时，每次查询只需检查 1-4 个单元格。
   * 这是空间哈希的理论最优配置。
   *
   * @param typicalQueryRadius - 典型的查询半径
   * @returns 推荐的 cellSize
   */
  static calculateOptimalCellSize(typicalQueryRadius: number): number {
    return Math.ceil(typicalQueryRadius * 2);
  }

  /**
   * 估算给定配置下每次查询需要检查的单元格数量
   *
   * @param cellSize - 单元格大小
   * @param queryRadius - 查询半径
   * @returns 预估的单元格数量（最坏情况）
   */
  static estimateCellsPerQuery(cellSize: number, queryRadius: number): number {
    // 每个方向的单元格数 = ceil(2 × queryRadius / cellSize) + 1
    const cellsPerDim = Math.ceil((2 * queryRadius) / cellSize) + 1;
    return cellsPerDim * cellsPerDim;
  }
}
