import { IVec2Like } from '../../../../core/src/primitives/Vector2';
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

/**
 * Ultra 性能 2D 哈希网格配置
 */
export interface HashGrid2DUltraConfig {
  /**
   * 每个单元格的世界单位大小
   * 重要：应该 >= 典型查询半径，建议 1.0-1.5 倍查询半径
   */
  cellSize?: number;

  /**
   * 网格列数
   */
  gridCols?: number;

  /**
   * 网格行数
   */
  gridRows?: number;

  /**
   * 网格原点 X
   */
  originX?: number;

  /**
   * 网格原点 Y
   */
  originY?: number;

  /**
   * 初始容量
   */
  initialCapacity?: number;
}

/**
 * Ultra 高性能 2D 空间哈希网格
 *
 * ## 设计理念（参考 Unity DOTS 和 Unreal Engine）
 *
 * ### 为什么 KDTree 每帧 rebuild 还能比 HashGrid 快？
 *
 * 1. **空间局部性（Spatial Locality）**
 *    - KDTree rebuild 时按空间位置对元素排序
 *    - 查询时遍历的元素在内存中连续
 *    - CPU cache 命中率极高
 *
 * 2. **树结构的剪枝能力**
 *    - KDTree 可以快速剪枝不相关的空间区域
 *    - 只访问 O(log n) 个节点
 *
 * 3. **JavaScript/V8 的特性**
 *    - Map.get() 比直接数组访问慢 5-10x
 *    - 函数调用（callback）有不可忽略的开销
 *    - TypedArray 操作接近原生性能
 *
 * ### 本实现的核心优化
 *
 * 1. **完全基于 TypedArray**
 *    - 零 Map 操作
 *    - 固定大小网格，直接数组索引
 *
 * 2. **每帧排序 + 批量更新**
 *    - 借鉴 KDTree 的排序思想
 *    - 按单元格对元素排序，实现空间局部性
 *    - 使用计数排序 O(n)，比 KDTree 的 O(n log n) 更快
 *
 * 3. **内联距离计算**
 *    - 避免函数调用开销
 *    - 使用局部变量缓存常用值
 *
 * 4. **优化的单元格迭代**
 *    - cellSize 应该 >= 查询半径
 *    - 这样每次查询只需检查 1-4 个单元格
 */
export class HashGrid2DUltra<TElement> implements ISpatialIndex2D<TElement> {
  // ==================== 配置 ====================
  private readonly cellSize: number;
  private readonly invCellSize: number;
  private readonly gridCols: number;
  private readonly gridRows: number;
  private readonly originX: number;
  private readonly originY: number;
  private readonly totalCells: number;

  // ==================== 原始元素数据 ====================
  private elements: TElement[];
  private handles: SpatialHandle[];
  private posX: Float32Array;
  private posY: Float32Array;
  private radius: Float32Array;
  private cellIndices: Uint32Array;

  // ==================== 排序后的视图 ====================
  // 每帧重建，提供 cache 友好的访问顺序
  private sortedOrder: Uint32Array;      // sortedOrder[i] = 原始索引
  private cellOffsets: Uint32Array;      // cellOffsets[cell] = 该单元格在 sortedOrder 中的起始位置
  private cellCounts: Uint16Array;       // cellCounts[cell] = 该单元格的元素数量

  // ==================== 排序后的数据副本 ====================
  // 按单元格顺序存储，实现真正的 cache 友好访问
  private sortedPosX: Float32Array;
  private sortedPosY: Float32Array;
  private sortedRadius: Float32Array;
  private sortedElements: TElement[];

  // ==================== 状态管理 ====================
  private nextHandle: SpatialHandle = 1;
  private handleToSlot: Uint32Array;     // handle -> slot 的直接映射
  private maxHandle: number;             // 当前最大 handle 值
  private elementCount: number = 0;
  private capacity: number;
  private needsSort: boolean = true;

  // 预分配的临时数组，避免每帧分配
  private tempCounts: Uint16Array;

  private readonly semantics: IElementSemantics<TElement, AABB2D>;

  constructor(
    semantics: IElementSemantics<TElement, AABB2D>,
    config?: HashGrid2DUltraConfig
  ) {
    this.semantics = semantics;

    // 默认 cellSize 应该接近典型查询半径
    this.cellSize = config?.cellSize ?? 50;
    this.invCellSize = 1 / this.cellSize;
    this.gridCols = config?.gridCols ?? 24;  // 24 * 50 = 1200 单位
    this.gridRows = config?.gridRows ?? 24;
    this.originX = config?.originX ?? -600;
    this.originY = config?.originY ?? -600;
    this.totalCells = this.gridCols * this.gridRows;

    // 初始化容量
    this.capacity = config?.initialCapacity ?? 2048;
    this.maxHandle = this.capacity * 2;

    // 原始数据
    this.elements = new Array(this.capacity);
    this.handles = new Array(this.capacity);
    this.posX = new Float32Array(this.capacity);
    this.posY = new Float32Array(this.capacity);
    this.radius = new Float32Array(this.capacity);
    this.cellIndices = new Uint32Array(this.capacity);

    // 排序视图
    this.sortedOrder = new Uint32Array(this.capacity);
    this.cellOffsets = new Uint32Array(this.totalCells + 1);
    this.cellCounts = new Uint16Array(this.totalCells);

    // 排序后的数据副本 - 按单元格顺序存储
    this.sortedPosX = new Float32Array(this.capacity);
    this.sortedPosY = new Float32Array(this.capacity);
    this.sortedRadius = new Float32Array(this.capacity);
    this.sortedElements = new Array(this.capacity);

    // handle 映射（直接数组，避免 Map）
    this.handleToSlot = new Uint32Array(this.maxHandle);
    this.handleToSlot.fill(0xFFFFFFFF);  // 无效标记

    // 预分配临时计数数组
    this.tempCounts = new Uint16Array(this.totalCells);
  }

  /**
   * 计算单元格索引
   */
  private getCellIndex(x: number, y: number): number {
    const col = Math.floor((x - this.originX) * this.invCellSize);
    const row = Math.floor((y - this.originY) * this.invCellSize);
    const clampedCol = Math.max(0, Math.min(this.gridCols - 1, col));
    const clampedRow = Math.max(0, Math.min(this.gridRows - 1, row));
    return clampedRow * this.gridCols + clampedCol;
  }

  /**
   * 获取元素位置
   */
  private getElementPosition(element: TElement): IVec2Like {
    if (this.semantics.getPosition) {
      return this.semantics.getPosition(element);
    }
    const bounds = this.semantics.getBounds(element);
    return {
      x: (bounds.minX + bounds.maxX) * 0.5,
      y: (bounds.minY + bounds.maxY) * 0.5
    };
  }

  /**
   * 确保容量足够
   */
  private ensureCapacity(required: number): void {
    if (required <= this.capacity) return;

    const newCapacity = Math.max(this.capacity * 2, required);

    // 扩展原始数据数组
    const newElements = new Array(newCapacity);
    const newHandles = new Array(newCapacity);
    const newPosX = new Float32Array(newCapacity);
    const newPosY = new Float32Array(newCapacity);
    const newRadius = new Float32Array(newCapacity);
    const newCellIndices = new Uint32Array(newCapacity);
    const newSortedOrder = new Uint32Array(newCapacity);

    // 扩展排序后的数据数组
    const newSortedPosX = new Float32Array(newCapacity);
    const newSortedPosY = new Float32Array(newCapacity);
    const newSortedRadius = new Float32Array(newCapacity);
    const newSortedElements = new Array(newCapacity);

    for (let i = 0; i < this.elementCount; i++) {
      newElements[i] = this.elements[i];
      newHandles[i] = this.handles[i];
    }
    newPosX.set(this.posX.subarray(0, this.elementCount));
    newPosY.set(this.posY.subarray(0, this.elementCount));
    newRadius.set(this.radius.subarray(0, this.elementCount));
    newCellIndices.set(this.cellIndices.subarray(0, this.elementCount));

    this.elements = newElements;
    this.handles = newHandles;
    this.posX = newPosX;
    this.posY = newPosY;
    this.radius = newRadius;
    this.cellIndices = newCellIndices;
    this.sortedOrder = newSortedOrder;
    this.sortedPosX = newSortedPosX;
    this.sortedPosY = newSortedPosY;
    this.sortedRadius = newSortedRadius;
    this.sortedElements = newSortedElements;
    this.capacity = newCapacity;
  }

  /**
   * 确保 handle 映射容量
   */
  private ensureHandleCapacity(handle: SpatialHandle): void {
    if (handle < this.maxHandle) return;

    const newMaxHandle = Math.max(this.maxHandle * 2, handle + 1);
    const newHandleToSlot = new Uint32Array(newMaxHandle);
    newHandleToSlot.fill(0xFFFFFFFF);
    newHandleToSlot.set(this.handleToSlot);
    this.handleToSlot = newHandleToSlot;
    this.maxHandle = newMaxHandle;
  }

  // ==================== ISpatialIndex2D 实现 ====================

  insert(element: TElement): SpatialHandle {
    const handle = this.nextHandle++;
    const slot = this.elementCount++;
    this.ensureCapacity(this.elementCount);
    this.ensureHandleCapacity(handle);

    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);
    const cellIdx = this.getCellIndex(pos.x, pos.y);

    this.elements[slot] = element;
    this.handles[slot] = handle;
    this.posX[slot] = pos.x;
    this.posY[slot] = pos.y;
    this.radius[slot] = r;
    this.cellIndices[slot] = cellIdx;

    this.handleToSlot[handle] = slot;
    this.needsSort = true;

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
    if (handle >= this.maxHandle) return;
    const slot = this.handleToSlot[handle];
    if (slot === 0xFFFFFFFF) return;

    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);
    const newCellIdx = this.getCellIndex(pos.x, pos.y);

    this.elements[slot] = element;
    this.posX[slot] = pos.x;
    this.posY[slot] = pos.y;
    this.radius[slot] = r;

    if (this.cellIndices[slot] !== newCellIdx) {
      this.cellIndices[slot] = newCellIdx;
      this.needsSort = true;
    }
  }

  remove(handle: SpatialHandle): boolean {
    if (handle >= this.maxHandle) return false;
    const slot = this.handleToSlot[handle];
    if (slot === 0xFFFFFFFF) return false;

    // 将最后一个元素移到被删除的位置
    const lastSlot = this.elementCount - 1;
    if (slot !== lastSlot) {
      this.elements[slot] = this.elements[lastSlot];
      this.handles[slot] = this.handles[lastSlot];
      this.posX[slot] = this.posX[lastSlot];
      this.posY[slot] = this.posY[lastSlot];
      this.radius[slot] = this.radius[lastSlot];
      this.cellIndices[slot] = this.cellIndices[lastSlot];

      const movedHandle = this.handles[slot];
      this.handleToSlot[movedHandle] = slot;
    }

    this.elements[lastSlot] = undefined as any;
    this.handleToSlot[handle] = 0xFFFFFFFF;
    this.elementCount--;
    this.needsSort = true;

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
    this.elementCount = 0;
    this.handleToSlot.fill(0xFFFFFFFF);
    this.cellOffsets.fill(0);
    this.cellCounts.fill(0);
    this.needsSort = false;
  }

  /**
   * 重建排序索引
   * 核心优化：O(n) 计数排序，比 KDTree 的 O(n log n) 快
   */
  rebuild(): void {
    if (this.elementCount === 0) {
      this.needsSort = false;
      return;
    }

    // 1. 统计每个单元格的元素数量
    this.cellCounts.fill(0);
    for (let i = 0; i < this.elementCount; i++) {
      const cellIdx = this.cellIndices[i];
      this.cellCounts[cellIdx]++;
    }

    // 2. 计算前缀和得到偏移量
    this.cellOffsets[0] = 0;
    for (let i = 0; i < this.totalCells; i++) {
      this.cellOffsets[i + 1] = this.cellOffsets[i] + this.cellCounts[i];
    }

    // 3. 使用预分配的临时计数器构建排序索引，并复制数据
    this.tempCounts.fill(0);

    // 关键优化：将数据按单元格顺序复制到排序数组
    // 这样查询时访问的是连续内存，实现真正的 cache 友好
    for (let i = 0; i < this.elementCount; i++) {
      const cellIdx = this.cellIndices[i];
      const sortedPos = this.cellOffsets[cellIdx] + this.tempCounts[cellIdx];

      this.sortedOrder[sortedPos] = i;
      // 复制数据到排序后的位置
      this.sortedPosX[sortedPos] = this.posX[i];
      this.sortedPosY[sortedPos] = this.posY[i];
      this.sortedRadius[sortedPos] = this.radius[i];
      this.sortedElements[sortedPos] = this.elements[i];

      this.tempCounts[cellIdx]++;
    }

    this.needsSort = false;
  }

  // ==================== 查询方法 ====================

  /**
   * 球形范围查询
   * 核心优化：
   * 1. 大 cellSize → 少单元格检查
   * 2. 排序后的遍历 → cache 友好
   * 3. 内联计算 → 避免函数调用
   */
  querySphere(
    center: IVec2Like,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    // 惰性排序
    if (this.needsSort) {
      this.rebuild();
    }

    if (this.elementCount === 0) return 0;

    let count = 0;

    // 计算单元格范围
    const minCol = Math.max(0, Math.floor((center.x - radius - this.originX) * this.invCellSize));
    const maxCol = Math.min(this.gridCols - 1, Math.floor((center.x + radius - this.originX) * this.invCellSize));
    const minRow = Math.max(0, Math.floor((center.y - radius - this.originY) * this.invCellSize));
    const maxRow = Math.min(this.gridRows - 1, Math.floor((center.y + radius - this.originY) * this.invCellSize));

    // 缓存常用值到局部变量（V8 优化）
    const gridCols = this.gridCols;
    const cellOffsets = this.cellOffsets;
    // 使用排序后的数组 - 连续内存访问，真正的 cache 友好
    const sortedPosX = this.sortedPosX;
    const sortedPosY = this.sortedPosY;
    const sortedRadius = this.sortedRadius;
    const sortedElements = this.sortedElements;
    const centerX = center.x;
    const centerY = center.y;
    const radiusSq = radius * radius;

    // 遍历相关单元格
    for (let row = minRow; row <= maxRow; row++) {
      const rowOffset = row * gridCols;

      for (let col = minCol; col <= maxCol; col++) {
        const cellIdx = rowOffset + col;

        // 获取该单元格的元素范围
        const start = cellOffsets[cellIdx];
        const end = cellOffsets[cellIdx + 1];

        // 遍历该单元格的所有元素（连续内存访问！）
        for (let i = start; i < end; i++) {
          // 直接从排序后的数组读取 - 顺序内存访问
          const px = sortedPosX[i];
          const py = sortedPosY[i];

          // 内联距离计算
          const dx = px - centerX;
          const dy = py - centerY;
          const distSq = dx * dx + dy * dy;

          const elementRadius = sortedRadius[i];
          const combinedRadius = radius + elementRadius;

          if (distSq <= combinedRadius * combinedRadius) {
            const element = sortedElements[i];

            // 有效性检查（与 KDTree 一致）
            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              continue;
            }

            // 过滤器检查（延迟到距离检查之后）
            if (filter && !filter.test(element)) {
              continue;
            }

            const result = callback(element, distSq);
            count++;
            if (result === false) return count;
          }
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
    if (this.needsSort) {
      this.rebuild();
    }

    if (this.elementCount === 0) return 0;

    let count = 0;

    const minCol = Math.max(0, Math.floor((bounds.minX - this.originX) * this.invCellSize));
    const maxCol = Math.min(this.gridCols - 1, Math.floor((bounds.maxX - this.originX) * this.invCellSize));
    const minRow = Math.max(0, Math.floor((bounds.minY - this.originY) * this.invCellSize));
    const maxRow = Math.min(this.gridRows - 1, Math.floor((bounds.maxY - this.originY) * this.invCellSize));

    // 使用排序后的数组 - 连续内存访问
    const sortedPosX = this.sortedPosX;
    const sortedPosY = this.sortedPosY;
    const sortedRadius = this.sortedRadius;
    const sortedElements = this.sortedElements;
    const cellOffsets = this.cellOffsets;
    const gridCols = this.gridCols;

    for (let row = minRow; row <= maxRow; row++) {
      const rowOffset = row * gridCols;

      for (let col = minCol; col <= maxCol; col++) {
        const cellIdx = rowOffset + col;
        const start = cellOffsets[cellIdx];
        const end = cellOffsets[cellIdx + 1];

        for (let i = start; i < end; i++) {
          const px = sortedPosX[i];
          const py = sortedPosY[i];
          const r = sortedRadius[i];

          if (px + r >= bounds.minX && px - r <= bounds.maxX &&
              py + r >= bounds.minY && py - r <= bounds.maxY) {
            const element = sortedElements[i];

            // 有效性检查
            if (this.semantics.isValid && !this.semantics.isValid(element)) continue;

            if (filter && !filter.test(element)) continue;

            const dx = px - (bounds.minX + bounds.maxX) * 0.5;
            const dy = py - (bounds.minY + bounds.maxY) * 0.5;
            const distSq = dx * dx + dy * dy;

            const result = callback(element, distSq);
            count++;
            if (result === false) return count;
          }
        }
      }
    }

    return count;
  }

  queryRay(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const endX = ray.origin.x + ray.direction.x * maxDistance;
    const endY = ray.origin.y + ray.direction.y * maxDistance;

    const bounds = new AABB2D(
      Math.min(ray.origin.x, endX),
      Math.min(ray.origin.y, endY),
      Math.max(ray.origin.x, endX),
      Math.max(ray.origin.y, endY)
    );

    return this.queryBounds(bounds, callback, filter);
  }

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

    this.querySphere(origin, radius, (element, distSq) => {
      if (distSq < 0.0001) {
        count++;
        return callback(element, 0);
      }

      const pos = this.getElementPosition(element);
      const dx = pos.x - origin.x;
      const dy = pos.y - origin.y;
      const len = Math.sqrt(distSq);
      const dot = (dx * direction.x + dy * direction.y) / len;

      if (dot >= cosHalfAngle) {
        count++;
        return callback(element, distSq);
      }
    }, filter);

    return count;
  }

  queryOrientedBox(
    center: IVec2Like,
    halfWidth: number,
    halfHeight: number,
    rotation: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const diagonal = Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
    return this.querySphere(center, diagonal, callback, filter);
  }

  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    return this.queryRay(ray, maxDistance, callback, filter);
  }

  queryKNearest(
    center: IVec2Like,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (k <= 0 || this.elementCount === 0) return 0;

    const maxDistSq = maxDistance * maxDistance;
    const candidates: { element: TElement; distSq: number }[] = [];

    // 简单实现：收集所有候选并排序
    this.querySphere(center, maxDistance, (element, distSq) => {
      if (distSq <= maxDistSq) {
        candidates.push({ element, distSq });
      }
    }, filter);

    candidates.sort((a, b) => a.distSq - b.distSq);

    let count = 0;
    for (let i = 0; i < Math.min(k, candidates.length); i++) {
      const result = callback(candidates[i].element, candidates[i].distSq);
      count++;
      if (result === false) break;
    }

    return count;
  }

  getStats(): SpatialIndexStats {
    let nonEmptyCells = 0;
    for (let i = 0; i < this.totalCells; i++) {
      if (this.cellCounts[i] > 0) {
        nonEmptyCells++;
      }
    }

    return {
      elementCount: this.elementCount,
      nodeCount: nonEmptyCells,
      maxDepth: 1,
      averageElementsPerLeaf: nonEmptyCells > 0 ? this.elementCount / nonEmptyCells : 0,
      memoryUsage: this.estimateMemoryUsage()
    };
  }

  private estimateMemoryUsage(): number {
    return (
      this.posX.byteLength +
      this.posY.byteLength +
      this.radius.byteLength +
      this.cellIndices.byteLength +
      this.sortedOrder.byteLength +
      this.cellOffsets.byteLength +
      this.cellCounts.byteLength +
      this.handleToSlot.byteLength +
      this.capacity * 16 * 2  // elements + handles
    );
  }

  getCellSize(): number {
    return this.cellSize;
  }

  getAllElements(): TElement[] {
    return this.elements.slice(0, this.elementCount);
  }

  // ==================== 静态辅助方法 ====================

  /**
   * 计算 RVO 场景的最优 cellSize
   *
   * 对于 RVO，查询半径 = timeHorizon × maxSpeed + agentRadius
   * cellSize 应该 >= 查询半径，这样每次查询只需检查 1-4 个单元格
   */
  static calculateOptimalCellSize(
    timeHorizon: number,
    maxSpeed: number,
    agentRadius: number
  ): number {
    const queryRadius = timeHorizon * maxSpeed + agentRadius;
    // cellSize 略大于查询半径，确保大部分查询只需 1-4 个单元格
    return Math.ceil(queryRadius * 1.1);
  }

  /**
   * 计算覆盖给定区域所需的网格尺寸
   */
  static calculateGridSize(
    worldSize: number,
    cellSize: number
  ): number {
    return Math.ceil(worldSize / cellSize) + 2;  // +2 作为边界缓冲
  }
}
