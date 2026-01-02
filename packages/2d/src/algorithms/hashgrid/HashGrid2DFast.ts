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
 * 高性能 2D 哈希网格配置
 */
export interface HashGrid2DFastConfig {
  /**
   * 每个单元格的世界单位大小
   */
  cellSize?: number;

  /**
   * 网格列数（X方向单元格数量）
   * 默认值：64
   */
  gridCols?: number;

  /**
   * 网格行数（Y方向单元格数量）
   * 默认值：64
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

const INVALID_INDEX = -1;

/**
 * 高性能 2D 空间哈希网格
 *
 * 核心优化：
 * - 使用 Int32Array 替代 Map 进行单元格头查找（~10x 更快）
 * - 固定网格大小，直接数组索引
 * - 纯 TypedArray 操作，极佳 cache 局部性
 * - 零运行时内存分配
 */
export class HashGrid2DFast<TElement> implements ISpatialIndex2D<TElement> {
  // ==================== 配置 ====================
  private readonly cellSize: number;
  private readonly invCellSize: number;
  private readonly gridCols: number;
  private readonly gridRows: number;
  private readonly originX: number;
  private readonly originY: number;

  // ==================== 单元格存储（固定大小数组） ====================
  /** 单元格头指针数组 [gridCols * gridRows] - 直接索引，无 Map 开销 */
  private readonly cellHeads: Int32Array;

  // ==================== 元素数据（SoA 布局） ====================
  private elements: TElement[];
  private handles: SpatialHandle[];
  private posX: Float32Array;
  private posY: Float32Array;
  private radius: Float32Array;
  private nextInCell: Int32Array;
  private prevInCell: Int32Array;
  private cellIndex: Int32Array;  // 存储元素所在的单元格索引
  private lastQueryId: Uint32Array;

  // ==================== 对象池 ====================
  private freeListHead: number = INVALID_INDEX;
  private capacity: number;
  private elementCount: number = 0;

  // ==================== 句柄管理 ====================
  private nextHandle: SpatialHandle = 1;
  private readonly handleToIndex: Map<SpatialHandle, number>;

  // ==================== 查询优化 ====================
  private queryId: number = 0;

  private readonly semantics: IElementSemantics<TElement, AABB2D>;

  constructor(
    semantics: IElementSemantics<TElement, AABB2D>,
    config?: HashGrid2DFastConfig
  ) {
    this.semantics = semantics;
    this.cellSize = config?.cellSize ?? 25;
    this.invCellSize = 1 / this.cellSize;
    this.gridCols = config?.gridCols ?? 64;
    this.gridRows = config?.gridRows ?? 64;
    this.originX = config?.originX ?? -500;
    this.originY = config?.originY ?? -500;

    // 分配单元格头数组（核心优化：固定大小，直接索引）
    const totalCells = this.gridCols * this.gridRows;
    this.cellHeads = new Int32Array(totalCells);
    this.cellHeads.fill(INVALID_INDEX);

    // 初始化元素存储
    this.capacity = config?.initialCapacity ?? 2048;
    this.elements = new Array(this.capacity);
    this.handles = new Array(this.capacity);
    this.posX = new Float32Array(this.capacity);
    this.posY = new Float32Array(this.capacity);
    this.radius = new Float32Array(this.capacity);
    this.nextInCell = new Int32Array(this.capacity);
    this.prevInCell = new Int32Array(this.capacity);
    this.cellIndex = new Int32Array(this.capacity);
    this.lastQueryId = new Uint32Array(this.capacity);

    this.nextInCell.fill(INVALID_INDEX);
    this.prevInCell.fill(INVALID_INDEX);
    this.cellIndex.fill(INVALID_INDEX);

    this.handleToIndex = new Map();
  }

  /**
   * 计算单元格索引（直接数组索引，无哈希）
   */
  private getCellIndex(x: number, y: number): number {
    // 将世界坐标转换为网格坐标
    const col = Math.floor((x - this.originX) * this.invCellSize);
    const row = Math.floor((y - this.originY) * this.invCellSize);

    // 边界检查并 clamp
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
  private ensureCapacity(requiredIndex: number): void {
    if (requiredIndex < this.capacity) return;

    const newCapacity = Math.max(this.capacity * 2, requiredIndex + 1);

    // 扩展所有数组
    const newElements = new Array(newCapacity);
    const newHandles = new Array(newCapacity);
    const newPosX = new Float32Array(newCapacity);
    const newPosY = new Float32Array(newCapacity);
    const newRadius = new Float32Array(newCapacity);
    const newNextInCell = new Int32Array(newCapacity);
    const newPrevInCell = new Int32Array(newCapacity);
    const newCellIndex = new Int32Array(newCapacity);
    const newLastQueryId = new Uint32Array(newCapacity);

    // 复制现有数据
    for (let i = 0; i < this.capacity; i++) {
      newElements[i] = this.elements[i];
      newHandles[i] = this.handles[i];
    }
    newPosX.set(this.posX);
    newPosY.set(this.posY);
    newRadius.set(this.radius);
    newNextInCell.set(this.nextInCell);
    newPrevInCell.set(this.prevInCell);
    newCellIndex.set(this.cellIndex);
    newLastQueryId.set(this.lastQueryId);

    // 初始化新空间
    newNextInCell.fill(INVALID_INDEX, this.capacity);
    newPrevInCell.fill(INVALID_INDEX, this.capacity);
    newCellIndex.fill(INVALID_INDEX, this.capacity);

    this.elements = newElements;
    this.handles = newHandles;
    this.posX = newPosX;
    this.posY = newPosY;
    this.radius = newRadius;
    this.nextInCell = newNextInCell;
    this.prevInCell = newPrevInCell;
    this.cellIndex = newCellIndex;
    this.lastQueryId = newLastQueryId;

    this.capacity = newCapacity;
  }

  /**
   * 获取空闲槽位
   */
  private acquireSlot(): number {
    if (this.freeListHead !== INVALID_INDEX) {
      const index = this.freeListHead;
      this.freeListHead = this.nextInCell[index];
      return index;
    }
    const index = this.elementCount;
    this.ensureCapacity(index);
    return index;
  }

  /**
   * 释放槽位
   */
  private releaseSlot(index: number): void {
    this.elements[index] = undefined as any;
    this.handles[index] = 0;
    this.nextInCell[index] = this.freeListHead;
    this.prevInCell[index] = INVALID_INDEX;
    this.freeListHead = index;
  }

  /**
   * 将元素添加到单元格（头插法）
   */
  private addToCell(cellIdx: number, elementIdx: number): void {
    const oldHead = this.cellHeads[cellIdx];

    this.nextInCell[elementIdx] = oldHead;
    this.prevInCell[elementIdx] = INVALID_INDEX;

    if (oldHead !== INVALID_INDEX) {
      this.prevInCell[oldHead] = elementIdx;
    }

    this.cellHeads[cellIdx] = elementIdx;
    this.cellIndex[elementIdx] = cellIdx;
  }

  /**
   * 从单元格移除元素
   */
  private removeFromCell(elementIdx: number): void {
    const cellIdx = this.cellIndex[elementIdx];
    if (cellIdx === INVALID_INDEX) return;

    const prev = this.prevInCell[elementIdx];
    const next = this.nextInCell[elementIdx];

    if (prev === INVALID_INDEX) {
      // 是链表头
      if (next === INVALID_INDEX) {
        this.cellHeads[cellIdx] = INVALID_INDEX;
      } else {
        this.cellHeads[cellIdx] = next;
        this.prevInCell[next] = INVALID_INDEX;
      }
    } else {
      this.nextInCell[prev] = next;
      if (next !== INVALID_INDEX) {
        this.prevInCell[next] = prev;
      }
    }

    this.nextInCell[elementIdx] = INVALID_INDEX;
    this.prevInCell[elementIdx] = INVALID_INDEX;
    this.cellIndex[elementIdx] = INVALID_INDEX;
  }

  // ==================== ISpatialIndex2D 实现 ====================

  insert(element: TElement): SpatialHandle {
    const handle = this.nextHandle++;
    const index = this.acquireSlot();

    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);
    const cellIdx = this.getCellIndex(pos.x, pos.y);

    this.elements[index] = element;
    this.handles[index] = handle;
    this.posX[index] = pos.x;
    this.posY[index] = pos.y;
    this.radius[index] = r;
    this.lastQueryId[index] = 0;

    this.addToCell(cellIdx, index);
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

    const pos = this.getElementPosition(element);
    const r = this.semantics.getRadius(element);
    const newCellIdx = this.getCellIndex(pos.x, pos.y);
    const oldCellIdx = this.cellIndex[index];

    // 更新位置数据
    this.elements[index] = element;
    this.posX[index] = pos.x;
    this.posY[index] = pos.y;
    this.radius[index] = r;

    // 检查是否需要切换单元格
    if (newCellIdx !== oldCellIdx) {
      this.removeFromCell(index);
      this.addToCell(newCellIdx, index);
    }
  }

  remove(handle: SpatialHandle): boolean {
    const index = this.handleToIndex.get(handle);
    if (index === undefined) return false;

    this.removeFromCell(index);
    this.handleToIndex.delete(handle);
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
    this.cellHeads.fill(INVALID_INDEX);
    this.handleToIndex.clear();
    this.elementCount = 0;
    this.freeListHead = INVALID_INDEX;
    this.nextInCell.fill(INVALID_INDEX);
    this.prevInCell.fill(INVALID_INDEX);
    this.cellIndex.fill(INVALID_INDEX);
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

    // 递增查询 ID
    const currentQueryId = ++this.queryId;
    if (this.queryId > 0xFFFFFFFE) {
      this.queryId = 1;
      this.lastQueryId.fill(0);
    }

    // 计算单元格范围（直接使用网格坐标）
    const minCol = Math.max(0, Math.floor((center.x - radius - this.originX) * this.invCellSize));
    const maxCol = Math.min(this.gridCols - 1, Math.floor((center.x + radius - this.originX) * this.invCellSize));
    const minRow = Math.max(0, Math.floor((center.y - radius - this.originY) * this.invCellSize));
    const maxRow = Math.min(this.gridRows - 1, Math.floor((center.y + radius - this.originY) * this.invCellSize));

    // 预计算
    const gridCols = this.gridCols;
    const cellHeads = this.cellHeads;
    const nextInCell = this.nextInCell;
    const lastQueryId = this.lastQueryId;
    const elements = this.elements;
    const posX = this.posX;
    const posY = this.posY;
    const radiusArr = this.radius;
    const centerX = center.x;
    const centerY = center.y;

    // 遍历所有单元格（直接数组索引，无 Map 开销）
    for (let row = minRow; row <= maxRow; row++) {
      const rowOffset = row * gridCols;
      for (let col = minCol; col <= maxCol; col++) {
        const cellIdx = rowOffset + col;
        let index = cellHeads[cellIdx];

        // 遍历单元格内链表
        while (index !== INVALID_INDEX) {
          // 去重检查
          if (lastQueryId[index] !== currentQueryId) {
            lastQueryId[index] = currentQueryId;

            const element = elements[index];

            // 过滤器检查
            if (filter && !filter.test(element)) {
              index = nextInCell[index];
              continue;
            }

            // 有效性检查
            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              index = nextInCell[index];
              continue;
            }

            // 距离检查
            const dx = posX[index] - centerX;
            const dy = posY[index] - centerY;
            const distSq = dx * dx + dy * dy;

            const elementRadius = radiusArr[index];
            const combinedRadius = radius + elementRadius;

            if (distSq <= combinedRadius * combinedRadius) {
              const result = callback(element, distSq);
              count++;
              if (result === false) return count;
            }
          }

          index = nextInCell[index];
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

    const minCol = Math.max(0, Math.floor((bounds.minX - this.originX) * this.invCellSize));
    const maxCol = Math.min(this.gridCols - 1, Math.floor((bounds.maxX - this.originX) * this.invCellSize));
    const minRow = Math.max(0, Math.floor((bounds.minY - this.originY) * this.invCellSize));
    const maxRow = Math.min(this.gridRows - 1, Math.floor((bounds.maxY - this.originY) * this.invCellSize));

    for (let row = minRow; row <= maxRow; row++) {
      const rowOffset = row * this.gridCols;
      for (let col = minCol; col <= maxCol; col++) {
        const cellIdx = rowOffset + col;
        let index = this.cellHeads[cellIdx];

        while (index !== INVALID_INDEX) {
          if (this.lastQueryId[index] !== currentQueryId) {
            this.lastQueryId[index] = currentQueryId;

            const element = this.elements[index];

            if (filter && !filter.test(element)) {
              index = this.nextInCell[index];
              continue;
            }

            // 有效性检查
            if (this.semantics.isValid && !this.semantics.isValid(element)) {
              index = this.nextInCell[index];
              continue;
            }

            const px = this.posX[index];
            const py = this.posY[index];
            const r = this.radius[index];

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

          index = this.nextInCell[index];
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
    // 使用 AABB 近似射线范围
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
      const index = this.handleToIndex.get(this.getHandleByElement(element));
      if (index === undefined) return;

      const dx = this.posX[index] - origin.x;
      const dy = this.posY[index] - origin.y;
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
    for (const [handle, index] of this.handleToIndex) {
      if (this.elements[index] === element) {
        return handle;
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
    // 使用 AABB 包围盒近似
    const diagonal = Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
    return this.querySphere(center, diagonal, callback, filter);
  }

  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    // 使用 queryRay 实现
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

    // 收集所有元素及距离
    const candidates: { element: TElement; distSq: number }[] = [];

    this.handleToIndex.forEach((index) => {
      const element = this.elements[index];

      if (filter && !filter.test(element)) return;

      // 有效性检查
      if (this.semantics.isValid && !this.semantics.isValid(element)) return;

      const dx = this.posX[index] - center.x;
      const dy = this.posY[index] - center.y;
      const distSq = dx * dx + dy * dy;

      // 距离过滤
      if (distSq <= maxDistSq) {
        candidates.push({ element, distSq });
      }
    });

    // 排序并返回前 k 个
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
    let totalElements = 0;
    let nonEmptyCells = 0;

    for (let i = 0; i < this.cellHeads.length; i++) {
      if (this.cellHeads[i] !== INVALID_INDEX) {
        nonEmptyCells++;
        let idx = this.cellHeads[i];
        while (idx !== INVALID_INDEX) {
          totalElements++;
          idx = this.nextInCell[idx];
        }
      }
    }

    return {
      elementCount: this.elementCount,
      nodeCount: nonEmptyCells,
      maxDepth: 1,
      averageElementsPerLeaf: nonEmptyCells > 0 ? totalElements / nonEmptyCells : 0,
      memoryUsage: this.estimateMemoryUsage()
    };
  }

  private estimateMemoryUsage(): number {
    const typedArrayBytes =
      this.cellHeads.byteLength +
      this.posX.byteLength +
      this.posY.byteLength +
      this.radius.byteLength +
      this.nextInCell.byteLength +
      this.prevInCell.byteLength +
      this.cellIndex.byteLength +
      this.lastQueryId.byteLength;

    const arrayBytes = this.capacity * 16 * 2;
    const mapBytes = this.handleToIndex.size * 24;

    return typedArrayBytes + arrayBytes + mapBytes;
  }

  getCellSize(): number {
    return this.cellSize;
  }

  getAllElements(): TElement[] {
    const result: TElement[] = [];
    this.handleToIndex.forEach((index) => {
      result.push(this.elements[index]);
    });
    return result;
  }
}
