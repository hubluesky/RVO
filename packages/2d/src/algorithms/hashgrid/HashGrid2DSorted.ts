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

/**
 * 高性能 2D 哈希网格配置（排序版本）
 */
export interface HashGrid2DSortedConfig {
  /**
   * 每个单元格的世界单位大小
   * 默认值：50（应该接近或大于查询半径）
   */
  cellSize?: number;

  /**
   * 网格列数（X方向单元格数量）
   * 默认值：32
   */
  gridCols?: number;

  /**
   * 网格行数（Y方向单元格数量）
   * 默认值：32
   */
  gridRows?: number;

  /**
   * 网格原点 X 坐标（左下角）
   * 默认值：-500
   */
  originX?: number;

  /**
   * 网格原点 Y 坐标（左下角）
   * 默认值：-500
   */
  originY?: number;

  /**
   * 初始容量
   * 默认值：2048
   */
  initialCapacity?: number;
}

/**
 * 高性能 2D 空间哈希网格（排序版本）
 *
 * ## 核心优化思路
 *
 * KDTree 每帧 rebuild 依然比 HashGrid 快的原因：
 * 1. KDTree rebuild 时会按空间位置排序元素
 * 2. 查询时遍历的元素在内存中是连续的
 * 3. CPU cache 命中率极高
 *
 * 传统 HashGrid 的问题：
 * 1. 元素按插入顺序存储，不是按空间位置
 * 2. 同一单元格的元素在内存中分散
 * 3. 链表遍历导致随机内存访问
 * 4. 大量 cache miss
 *
 * ## 本实现的解决方案
 *
 * 1. **按单元格排序存储**
 *    - 元素按 cellIndex 排序存储在连续数组中
 *    - 同一单元格的元素在内存中相邻
 *    - 查询时顺序访问，cache 友好
 *
 * 2. **Offset/Count 替代链表**
 *    - 每个单元格存储 (offset, count)
 *    - 直接切片访问，无需链表遍历
 *
 * 3. **惰性重排**
 *    - 标记 dirty 但不立即重排
 *    - 查询时按需重排
 *    - 一帧内多次更新只排序一次
 */
export class HashGrid2DSorted<TElement> implements ISpatialIndex2D<TElement> {
  // ==================== 配置 ====================
  private readonly cellSize: number;
  private readonly invCellSize: number;
  private readonly gridCols: number;
  private readonly gridRows: number;
  private readonly originX: number;
  private readonly originY: number;
  private readonly totalCells: number;

  // ==================== 单元格信息 ====================
  /** 每个单元格的起始偏移量 [totalCells + 1] (最后一个是哨兵) */
  private cellOffsets: Uint32Array;
  /** 每个单元格的元素数量 [totalCells] */
  private cellCounts: Uint32Array;

  // ==================== 元素存储（按单元格排序） ====================
  private elements: TElement[];
  private handles: SpatialHandle[];
  private posX: Float32Array;
  private posY: Float32Array;
  private radius: Float32Array;
  private cellIndices: Uint32Array;  // 每个元素所属的单元格索引

  // ==================== 句柄管理 ====================
  private nextHandle: SpatialHandle = 1;
  private readonly handleToSlot: Map<SpatialHandle, number>;
  private elementCount: number = 0;
  private capacity: number;

  // ==================== 排序状态 ====================
  private isDirty: boolean = false;
  private sortedIndices: Uint32Array;  // 排序后的索引映射

  private readonly semantics: IElementSemantics<TElement, AABB2D>;

  constructor(
    semantics: IElementSemantics<TElement, AABB2D>,
    config?: HashGrid2DSortedConfig
  ) {
    this.semantics = semantics;
    this.cellSize = config?.cellSize ?? 50;
    this.invCellSize = 1 / this.cellSize;
    this.gridCols = config?.gridCols ?? 32;
    this.gridRows = config?.gridRows ?? 32;
    this.originX = config?.originX ?? -500;
    this.originY = config?.originY ?? -500;
    this.totalCells = this.gridCols * this.gridRows;

    // 单元格信息
    this.cellOffsets = new Uint32Array(this.totalCells + 1);
    this.cellCounts = new Uint32Array(this.totalCells);

    // 元素存储
    this.capacity = config?.initialCapacity ?? 2048;
    this.elements = new Array(this.capacity);
    this.handles = new Array(this.capacity);
    this.posX = new Float32Array(this.capacity);
    this.posY = new Float32Array(this.capacity);
    this.radius = new Float32Array(this.capacity);
    this.cellIndices = new Uint32Array(this.capacity);
    this.sortedIndices = new Uint32Array(this.capacity);

    this.handleToSlot = new Map();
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

  /**
   * 确保容量足够
   */
  private ensureCapacity(required: number): void {
    if (required <= this.capacity) return;

    const newCapacity = Math.max(this.capacity * 2, required);

    const newElements = new Array(newCapacity);
    const newHandles = new Array(newCapacity);
    const newPosX = new Float32Array(newCapacity);
    const newPosY = new Float32Array(newCapacity);
    const newRadius = new Float32Array(newCapacity);
    const newCellIndices = new Uint32Array(newCapacity);
    const newSortedIndices = new Uint32Array(newCapacity);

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
    this.sortedIndices = newSortedIndices;

    this.capacity = newCapacity;
  }

  // ==================== ISpatialIndex2D 实现 ====================

  insert(element: TElement): SpatialHandle {
    const handle = this.nextHandle++;
    const slot = this.elementCount++;
    this.ensureCapacity(this.elementCount);

    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);
    const cellIdx = this.getCellIndex(pos.x, pos.y);

    this.elements[slot] = element;
    this.handles[slot] = handle;
    this.posX[slot] = pos.x;
    this.posY[slot] = pos.y;
    this.radius[slot] = r;
    this.cellIndices[slot] = cellIdx;

    this.handleToSlot.set(handle, slot);
    this.isDirty = true;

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
    const slot = this.handleToSlot.get(handle);
    if (slot === undefined) return;

    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);
    const newCellIdx = this.getCellIndex(pos.x, pos.y);

    this.elements[slot] = element;
    this.posX[slot] = pos.x;
    this.posY[slot] = pos.y;
    this.radius[slot] = r;

    if (this.cellIndices[slot] !== newCellIdx) {
      this.cellIndices[slot] = newCellIdx;
      this.isDirty = true;
    }
  }

  remove(handle: SpatialHandle): boolean {
    const slot = this.handleToSlot.get(handle);
    if (slot === undefined) return false;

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
      this.handleToSlot.set(movedHandle, slot);
    }

    this.elements[lastSlot] = undefined as any;
    this.handleToSlot.delete(handle);
    this.elementCount--;
    this.isDirty = true;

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
    this.handleToSlot.clear();
    this.cellOffsets.fill(0);
    this.cellCounts.fill(0);
    this.isDirty = false;
  }

  /**
   * 重建排序索引
   * 这是性能的关键：按单元格对元素进行排序
   */
  rebuild(): void {
    if (this.elementCount === 0) {
      this.isDirty = false;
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

    // 3. 使用计数排序构建排序索引
    // 临时计数器
    const tempCounts = new Uint32Array(this.totalCells);

    for (let i = 0; i < this.elementCount; i++) {
      const cellIdx = this.cellIndices[i];
      const sortedPos = this.cellOffsets[cellIdx] + tempCounts[cellIdx];
      this.sortedIndices[sortedPos] = i;
      tempCounts[cellIdx]++;
    }

    this.isDirty = false;
  }

  // ==================== 查询方法 ====================

  querySphere(
    center: IVector2,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    // 惰性重建
    if (this.isDirty) {
      this.rebuild();
    }

    if (this.elementCount === 0) return 0;

    let count = 0;

    // 计算单元格范围
    const minCol = Math.max(0, Math.floor((center.x - radius - this.originX) * this.invCellSize));
    const maxCol = Math.min(this.gridCols - 1, Math.floor((center.x + radius - this.originX) * this.invCellSize));
    const minRow = Math.max(0, Math.floor((center.y - radius - this.originY) * this.invCellSize));
    const maxRow = Math.min(this.gridRows - 1, Math.floor((center.y + radius - this.originY) * this.invCellSize));

    // 预缓存
    const gridCols = this.gridCols;
    const cellOffsets = this.cellOffsets;
    const sortedIndices = this.sortedIndices;
    const elements = this.elements;
    const posX = this.posX;
    const posY = this.posY;
    const radiusArr = this.radius;
    const centerX = center.x;
    const centerY = center.y;

    // 遍历所有相关单元格
    for (let row = minRow; row <= maxRow; row++) {
      const rowOffset = row * gridCols;
      for (let col = minCol; col <= maxCol; col++) {
        const cellIdx = rowOffset + col;

        // 获取该单元格的元素范围
        const start = cellOffsets[cellIdx];
        const end = cellOffsets[cellIdx + 1];

        // 顺序遍历该单元格的所有元素（内存连续！）
        for (let i = start; i < end; i++) {
          const originalIndex = sortedIndices[i];
          const element = elements[originalIndex];

          // 过滤器检查
          if (filter && !filter.test(element)) {
            continue;
          }

          // 距离检查
          const dx = posX[originalIndex] - centerX;
          const dy = posY[originalIndex] - centerY;
          const distSq = dx * dx + dy * dy;

          const elementRadius = radiusArr[originalIndex];
          const combinedRadius = radius + elementRadius;

          if (distSq <= combinedRadius * combinedRadius) {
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
    if (this.isDirty) {
      this.rebuild();
    }

    if (this.elementCount === 0) return 0;

    let count = 0;

    const minCol = Math.max(0, Math.floor((bounds.minX - this.originX) * this.invCellSize));
    const maxCol = Math.min(this.gridCols - 1, Math.floor((bounds.maxX - this.originX) * this.invCellSize));
    const minRow = Math.max(0, Math.floor((bounds.minY - this.originY) * this.invCellSize));
    const maxRow = Math.min(this.gridRows - 1, Math.floor((bounds.maxY - this.originY) * this.invCellSize));

    for (let row = minRow; row <= maxRow; row++) {
      const rowOffset = row * this.gridCols;
      for (let col = minCol; col <= maxCol; col++) {
        const cellIdx = rowOffset + col;

        const start = this.cellOffsets[cellIdx];
        const end = this.cellOffsets[cellIdx + 1];

        for (let i = start; i < end; i++) {
          const originalIndex = this.sortedIndices[i];
          const element = this.elements[originalIndex];

          if (filter && !filter.test(element)) continue;

          const px = this.posX[originalIndex];
          const py = this.posY[originalIndex];
          const r = this.radius[originalIndex];

          if (px + r >= bounds.minX && px - r <= bounds.maxX &&
              py + r >= bounds.minY && py - r <= bounds.maxY) {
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
    origin: IVector2,
    direction: IVector2,
    radius: number,
    halfAngle: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    const cosHalfAngle = Math.cos(halfAngle);
    let count = 0;

    this.querySphere(origin, radius, (element, distSq) => {
      const slot = this.handleToSlot.get(this.getHandleByElement(element));
      if (slot === undefined) return;

      const dx = this.posX[slot] - origin.x;
      const dy = this.posY[slot] - origin.y;
      const len = Math.sqrt(dx * dx + dy * dy);

      if (len < 0.0001) {
        count++;
        return callback(element, 0);
      }

      const dot = (dx * direction.x + dy * direction.y) / len;
      if (dot >= cosHalfAngle) {
        count++;
        return callback(element, distSq);
      }
    }, filter);

    return count;
  }

  private getHandleByElement(element: TElement): SpatialHandle {
    for (let i = 0; i < this.elementCount; i++) {
      if (this.elements[i] === element) {
        return this.handles[i];
      }
    }
    return 0;
  }

  queryOrientedBox(
    center: IVector2,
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
    center: IVector2,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (k <= 0 || this.elementCount === 0) return 0;

    const maxDistSq = maxDistance * maxDistance;
    const candidates: { element: TElement; distSq: number }[] = [];

    for (let i = 0; i < this.elementCount; i++) {
      const element = this.elements[i];
      if (filter && !filter.test(element)) continue;

      const dx = this.posX[i] - center.x;
      const dy = this.posY[i] - center.y;
      const distSq = dx * dx + dy * dy;

      if (distSq <= maxDistSq) {
        candidates.push({ element, distSq });
      }
    }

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
    const typedArrayBytes =
      this.cellOffsets.byteLength +
      this.cellCounts.byteLength +
      this.posX.byteLength +
      this.posY.byteLength +
      this.radius.byteLength +
      this.cellIndices.byteLength +
      this.sortedIndices.byteLength;

    const arrayBytes = this.capacity * 16 * 2;
    const mapBytes = this.handleToSlot.size * 24;

    return typedArrayBytes + arrayBytes + mapBytes;
  }

  getCellSize(): number {
    return this.cellSize;
  }

  getAllElements(): TElement[] {
    return this.elements.slice(0, this.elementCount);
  }
}
