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
 * 哈希网格单元格
 *
 * 存储落在此单元格空间区域内的元素。
 */
interface HashGridCell<TElement> {
  /** 此单元格中的元素 */
  elements: TElement[];
  /** 元素的句柄（并行数组） */
  handles: SpatialHandle[];
}

/**
 * 元素跟踪信息
 */
interface ElementEntry {
  /** 元素引用 */
  element: any;
  /** 包含此元素的所有单元格的哈希值 */
  cellHashes: number[];
}

/**
 * 2D哈希网格配置
 */
export interface HashGrid2DConfig {
  /**
   * 每个单元格的世界单位大小
   * 默认值：10
   *
   * 指南：
   * - cellSize ≈ 2 × 平均查询半径（最优）
   * - cellSize ≈ 2 × 最大元素半径（良好默认值）
   * - 太小：元素跨越多个单元格，更慢
   * - 太大：每个单元格元素过多，更慢
   */
  cellSize?: number;

  /**
   * 单元格映射的初始容量
   * 默认值：256
   */
  initialCellCapacity?: number;
}

/**
 * 通用2D空间哈希网格实现
 *
 * **性能特征：**
 * - 插入：O(1)
 * - 更新：O(1) - 仅在需要时在单元格间移动
 * - 删除：O(1)
 * - 查询（球形/边界）：O(单元格数 × 每单元格元素数)
 * - 内存：O(n + 活跃单元格数)
 *
 * **最适合：**
 * - 每帧都有元素移动的动态场景
 * - RVO2风格的频繁更新邻居查找
 * - 粒子系统
 * - 频繁移动的游戏对象
 *
 * **避免在以下情况使用：**
 * - 非常大的查询半径（会退化为检查大量单元格）
 * - K最近邻是主要查询类型（KdTree可能更好）
 * - 静态场景（KdTree一次构建更高效）
 *
 * @template TElement - 元素类型（完全任意）
 *
 * @example
 * ```typescript
 * const semantics = new CircleSemantics<Agent>();
 * const grid = new HashGrid2D(semantics, { cellSize: 10 });
 *
 * // 插入元素 - 无需重建！
 * agents.forEach(agent => grid.insert(agent));
 *
 * // 更新位置 - O(1)
 * grid.update(handle, agent);
 *
 * // 查询 - 自动使用网格
 * grid.querySphere(position, radius, (agent) => {
 *   console.log('Found:', agent.id);
 * });
 * ```
 */
export class HashGrid2D<TElement> implements ISpatialIndex2D<TElement> {
  private static readonly DEFAULT_CELL_SIZE = 10;
  private static readonly DEFAULT_INITIAL_CAPACITY = 256;

  // 单元格大小配置
  private readonly cellSize: number;
  private readonly invCellSize: number; // 1/cellSize 用于更快的除法

  // 稀疏单元格存储：哈希值 -> 单元格
  private readonly cells: Map<number, HashGridCell<TElement>>;

  // 元素跟踪：句柄 -> 条目
  private readonly handleToEntry: Map<SpatialHandle, ElementEntry>;

  // 句柄生成
  private nextHandle: SpatialHandle = 1;

  // 用于提取边界/位置的元素语义
  private readonly semantics: IElementSemantics<TElement, AABB2D>;

  // 统计信息
  private elementCount: number = 0;

  // 用于零分配查询的可重用对象
  private readonly reusableResults: Array<{ element: TElement; distSq: number }> = [];

  /**
   * 创建新的HashGrid2D空间索引
   *
   * @param semantics - 用于提取空间数据的元素语义
   * @param config - 可选配置
   */
  constructor(
    semantics: IElementSemantics<TElement, AABB2D>,
    config?: HashGrid2DConfig
  ) {
    this.semantics = semantics;
    this.cellSize = config?.cellSize ?? HashGrid2D.DEFAULT_CELL_SIZE;
    this.invCellSize = 1 / this.cellSize;
    this.cells = new Map();
    this.handleToEntry = new Map();
  }

  /**
   * 计算单元格坐标的空间哈希值
   *
   * 使用质数乘法以获得更好的分布。
   * 此哈希函数正确处理负坐标。
   */
  private computeHash(cellX: number, cellY: number): number {
    // 使用大质数以获得良好的分布
    // 使用位运算处理负坐标
    const x = cellX | 0; // 转换为int32
    const y = cellY | 0;
    return ((x * 73856093) ^ (y * 19349663)) | 0;
  }

  /**
   * 从元素获取世界位置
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
   * 将世界位置转换为单元格坐标
   */
  private worldToCell(x: number, y: number): { cellX: number; cellY: number } {
    return {
      cellX: Math.floor(x * this.invCellSize),
      cellY: Math.floor(y * this.invCellSize)
    };
  }

  /**
   * 获取或创建给定哈希值的单元格
   */
  private getOrCreateCell(hash: number): HashGridCell<TElement> {
    let cell = this.cells.get(hash);
    if (!cell) {
      cell = { elements: [], handles: [] };
      this.cells.set(hash, cell);
    }
    return cell;
  }

  // === ISpatialIndex2D 接口实现 ===

  insert(element: TElement): SpatialHandle {
    const handle = this.nextHandle++;
    const cellHashes: number[] = [];

    // 获取元素的 AABB 边界（包含半径）
    const pos = this.getElementPosition(element);
    const radius = this.semantics.getRadius(element);
    const minX = pos.x - radius;
    const maxX = pos.x + radius;
    const minY = pos.y - radius;
    const maxY = pos.y + radius;

    // 计算覆盖的单元格范围
    const minCellX = Math.floor(minX * this.invCellSize);
    const maxCellX = Math.floor(maxX * this.invCellSize);
    const minCellY = Math.floor(minY * this.invCellSize);
    const maxCellY = Math.floor(maxY * this.invCellSize);

    // 将元素添加到所有覆盖的单元格
    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        const cell = this.getOrCreateCell(hash);
        cell.elements.push(element);
        cell.handles.push(handle);
        cellHashes.push(hash);
      }
    }

    this.handleToEntry.set(handle, {
      element,
      cellHashes
    });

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
    const entry = this.handleToEntry.get(handle);
    if (!entry) return;

    // 从所有旧单元格移除
    this.removeFromAllCells(handle, entry.cellHashes);

    // 更新元素引用
    entry.element = element;
    entry.cellHashes.length = 0;

    // 获取新的 AABB 边界
    const pos = this.getElementPosition(element);
    const radius = this.semantics.getRadius(element);
    const minX = pos.x - radius;
    const maxX = pos.x + radius;
    const minY = pos.y - radius;
    const maxY = pos.y + radius;

    // 计算新的单元格范围
    const minCellX = Math.floor(minX * this.invCellSize);
    const maxCellX = Math.floor(maxX * this.invCellSize);
    const minCellY = Math.floor(minY * this.invCellSize);
    const maxCellY = Math.floor(maxY * this.invCellSize);

    // 添加到所有新单元格
    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        const cell = this.getOrCreateCell(hash);
        cell.elements.push(element);
        cell.handles.push(handle);
        entry.cellHashes.push(hash);
      }
    }
  }

  /**
   * 从所有单元格移除元素（内部方法）
   */
  private removeFromAllCells(handle: SpatialHandle, cellHashes: number[]): void {
    for (const hash of cellHashes) {
      const cell = this.cells.get(hash);
      if (!cell) continue;

      // 找到并移除元素
      const index = cell.handles.indexOf(handle);
      if (index === -1) continue;

      const lastIndex = cell.elements.length - 1;
      if (index < lastIndex) {
        cell.elements[index] = cell.elements[lastIndex];
        cell.handles[index] = cell.handles[lastIndex];
      }
      cell.elements.pop();
      cell.handles.pop();

      // 移除空单元格
      if (cell.elements.length === 0) {
        this.cells.delete(hash);
      }
    }
  }

  remove(handle: SpatialHandle): boolean {
    const entry = this.handleToEntry.get(handle);
    if (!entry) return false;

    this.removeFromAllCells(handle, entry.cellHashes);
    this.handleToEntry.delete(handle);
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
    this.cells.clear();
    this.handleToEntry.clear();
    this.elementCount = 0;
    // 不重置nextHandle以避免句柄重用问题
  }

  /**
   * 对于HashGrid重建是空操作（动态结构）
   */
  rebuild(): void {
    // HashGrid是动态结构，无需重建
    // 此方法存在是为了ISpatialIndex2D兼容性
  }

  // === 空间查询 ===

  queryBounds(
    bounds: AABB2D,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    let count = 0;

    // 计算单元格范围
    const minCellX = Math.floor(bounds.minX * this.invCellSize);
    const maxCellX = Math.floor(bounds.maxX * this.invCellSize);
    const minCellY = Math.floor(bounds.minY * this.invCellSize);
    const maxCellY = Math.floor(bounds.maxY * this.invCellSize);

    // 遍历所有可能重叠的单元格
    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        const cell = this.cells.get(hash);
        if (!cell) continue;

        // 检查单元格中的每个元素
        for (let i = 0; i < cell.elements.length; i++) {
          const element = cell.elements[i];

          // 应用过滤器
          if (filter && !filter.test(element)) continue;

          // 检查有效性
          if (this.semantics.isValid && !this.semantics.isValid(element)) continue;

          // 获取元素边界并测试重叠
          const elementBounds = this.semantics.getBounds(element);
          if (!this.boundsOverlap(bounds, elementBounds)) continue;

          const result = callback(element, 0);
          count++;

          // 如果回调返回false则提前退出
          if (result === false) return count;
        }
      }
    }

    return count;
  }

  // 用于去重的已访问句柄集合（可重用）
  private visitedHandles = new Set<SpatialHandle>();

  querySphere(
    center: IVec2Like,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    let count = 0;

    // 计算单元格范围（只需要查询半径，因为元素已按 AABB 插入多个单元格）
    const minCellX = Math.floor((center.x - radius) * this.invCellSize);
    const maxCellX = Math.floor((center.x + radius) * this.invCellSize);
    const minCellY = Math.floor((center.y - radius) * this.invCellSize);
    const maxCellY = Math.floor((center.y + radius) * this.invCellSize);

    // 清空已访问集合
    this.visitedHandles.clear();

    // 遍历所有可能重叠的单元格
    for (let cy = minCellY; cy <= maxCellY; cy++) {
      for (let cx = minCellX; cx <= maxCellX; cx++) {
        const hash = this.computeHash(cx, cy);
        const cell = this.cells.get(hash);
        if (!cell) continue;

        // 检查单元格中的每个元素
        for (let i = 0; i < cell.elements.length; i++) {
          const handle = cell.handles[i];

          // 跳过已访问的元素（元素可能在多个单元格中）
          if (this.visitedHandles.has(handle)) continue;
          this.visitedHandles.add(handle);

          const element = cell.elements[i];

          // 应用过滤器
          if (filter && !filter.test(element)) continue;

          // 检查有效性
          if (this.semantics.isValid && !this.semantics.isValid(element)) continue;

          // 计算距离
          const pos = this.getElementPosition(element);
          const dx = pos.x - center.x;
          const dy = pos.y - center.y;
          const distSq = dx * dx + dy * dy;

          // 使用合并半径检测相交
          const elementRadius = this.semantics.getRadius(element);
          const combinedRadius = radius + elementRadius;

          if (distSq <= combinedRadius * combinedRadius) {
            const result = callback(element, distSq);
            count++;

            // 如果回调返回false则提前退出
            if (result === false) return count;
          }
        }
      }
    }

    return count;
  }

  queryKNearest(
    point: IVec2Like,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    if (k <= 0) return 0;

    // 收集maxDistance内的所有候选者
    this.reusableResults.length = 0;

    this.querySphere(point, maxDistance, (element, distSq) => {
      this.reusableResults.push({ element, distSq: distSq! });
    }, filter);

    // 按距离排序
    this.reusableResults.sort((a, b) => a.distSq - b.distSq);

    // 返回前k个
    const count = Math.min(k, this.reusableResults.length);
    for (let i = 0; i < count; i++) {
      const { element, distSq } = this.reusableResults[i];
      const result = callback(element, distSq);
      if (result === false) return i + 1;
    }

    return count;
  }

  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number {
    // 使用DDA算法沿射线遍历单元格
    const results: Array<{ element: TElement; t: number }> = [];

    const dirX = ray.direction.x;
    const dirY = ray.direction.y;

    // 处理退化射线
    if (Math.abs(dirX) < 1e-10 && Math.abs(dirY) < 1e-10) {
      return 0;
    }

    // 起始单元格
    let cellX = Math.floor(ray.origin.x * this.invCellSize);
    let cellY = Math.floor(ray.origin.y * this.invCellSize);

    // 步进方向
    const stepX = dirX >= 0 ? 1 : -1;
    const stepY = dirY >= 0 ? 1 : -1;

    // 到下一个单元格边界的距离（以t为单位）
    const tDeltaX = Math.abs(dirX) > 1e-10 ? Math.abs(this.cellSize / dirX) : Infinity;
    const tDeltaY = Math.abs(dirY) > 1e-10 ? Math.abs(this.cellSize / dirY) : Infinity;

    // 到第一个边界的初始t值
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
    const visitedCells = new Set<number>();

    // 使用DDA遍历单元格
    while (t <= maxDistance) {
      const hash = this.computeHash(cellX, cellY);

      // 避免重复访问单元格
      if (!visitedCells.has(hash)) {
        visitedCells.add(hash);

        const cell = this.cells.get(hash);
        if (cell) {
          // 检查单元格中的每个元素
          for (let i = 0; i < cell.elements.length; i++) {
            const element = cell.elements[i];

            // 应用过滤器
            if (filter && !filter.test(element)) continue;

            // 检查有效性
            if (this.semantics.isValid && !this.semantics.isValid(element)) continue;

            // 射线-圆相交测试
            const hitT = this.rayCircleIntersect(ray, element);
            if (hitT !== null && hitT >= 0 && hitT <= maxDistance) {
              results.push({ element, t: hitT });
            }
          }
        }
      }

      // 移动到下一个单元格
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

    // 按顺序调用回调
    let count = 0;
    for (const { element, t } of results) {
      const result = callback(element, t * t); // distSq = t^2（对于归一化方向）
      count++;
      if (result === false) break;
    }

    return count;
  }

  /**
   * 射线-圆相交测试
   * 返回t值（沿射线的距离）或null（如果未命中）
   */
  private rayCircleIntersect(ray: Ray2D, element: TElement): number | null {
    const bounds = this.semantics.getBounds(element);
    const pos = this.getElementPosition(element);

    // 将元素近似为圆形，半径 = 边界对角线的一半
    const rx = (bounds.maxX - bounds.minX) * 0.5;
    const ry = (bounds.maxY - bounds.minY) * 0.5;
    const radius = Math.max(rx, ry);

    // 从射线起点到圆心的向量
    const ocX = pos.x - ray.origin.x;
    const ocY = pos.y - ray.origin.y;

    // 将OC投影到射线方向
    const tca = ocX * ray.direction.x + ocY * ray.direction.y;

    // 垂直距离的平方
    const d2 = ocX * ocX + ocY * ocY - tca * tca;
    const r2 = radius * radius;

    if (d2 > r2) return null; // 未命中

    const thc = Math.sqrt(r2 - d2);

    // 入射点
    let t0 = tca - thc;
    let t1 = tca + thc;

    if (t0 > t1) {
      const tmp = t0;
      t0 = t1;
      t1 = tmp;
    }

    if (t0 < 0) {
      t0 = t1; // 如果t0在后面，使用t1
      if (t0 < 0) return null; // 两者都在后面
    }

    return t0;
  }

  /**
   * AABB重叠测试
   */
  private boundsOverlap(a: AABB2D, b: AABB2D): boolean {
    return a.minX <= b.maxX && a.maxX >= b.minX &&
           a.minY <= b.maxY && a.maxY >= b.minY;
  }

  // === 统计信息 ===

  getStats(): SpatialIndexStats {
    let totalElementsInCells = 0;
    let maxElementsInCell = 0;

    this.cells.forEach(cell => {
      totalElementsInCells += cell.elements.length;
      maxElementsInCell = Math.max(maxElementsInCell, cell.elements.length);
    });

    const cellCount = this.cells.size;
    const averageElementsPerCell = cellCount > 0 ? totalElementsInCells / cellCount : 0;

    return {
      elementCount: this.elementCount,
      nodeCount: cellCount,
      maxDepth: 1, // HashGrid是扁平的，深度始终为1
      averageElementsPerLeaf: averageElementsPerCell,
      memoryUsage: this.estimateMemoryUsage()
    };
  }

  /**
   * 估算内存使用量（字节）
   */
  private estimateMemoryUsage(): number {
    // 粗略估算
    const mapOverhead = 48; // Map基础大小
    const perCellOverhead = 80; // 对象 + 数组
    const perElementOverhead = 48; // 条目对象
    const perHandleOverhead = 16; // Map条目

    return mapOverhead +
           this.cells.size * perCellOverhead +
           this.elementCount * (perElementOverhead + perHandleOverhead);
  }

  // === 额外查询方法（用于游戏技能） ===

  /**
   * 查询扇形区域内的元素
   *
   * 适用于锥形攻击、视野锥等。
   *
   * @param origin - 扇形原点
   * @param direction - 归一化方向向量（扇形中心）
   * @param radius - 扇形半径
   * @param halfAngle - 扇形半角（弧度）
   * @param callback - 对每个找到的元素调用
   * @param filter - 可选过滤器
   * @returns 找到的元素数量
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

    this.querySphere(origin, radius, (element, distSq) => {
      const pos = this.getElementPosition(element);
      const dx = pos.x - origin.x;
      const dy = pos.y - origin.y;
      const len = Math.sqrt(dx * dx + dy * dy);

      // 在原点的元素始终在内部
      if (len < 0.0001) {
        const result = callback(element, 0);
        count++;
        return result;
      }

      // 检查角度
      const dot = (dx * direction.x + dy * direction.y) / len;

      if (dot >= cosHalfAngle) {
        const result = callback(element, distSq);
        count++;
        return result;
      }
    }, filter);

    return count;
  }

  /**
   * 查询矩形（有向包围盒）内的元素
   *
   * @param center - 矩形中心
   * @param halfWidth - 矩形半宽
   * @param halfHeight - 矩形半高
   * @param rotation - 旋转角度（弧度）
   * @param callback - 对每个找到的元素调用
   * @param filter - 可选过滤器
   * @returns 找到的元素数量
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
      const pos = this.getElementPosition(element);

      // 将点变换到盒子局部空间
      const dx = pos.x - center.x;
      const dy = pos.y - center.y;
      const localX = dx * cos + dy * sin;
      const localY = -dx * sin + dy * cos;

      // 检查是否在盒子内
      if (Math.abs(localX) <= halfWidth && Math.abs(localY) <= halfHeight) {
        const result = callback(element, distSq);
        count++;
        return result;
      }
    }, filter);

    return count;
  }

  /**
   * 获取此网格使用的单元格大小
   */
  getCellSize(): number {
    return this.cellSize;
  }

  /**
   * 获取所有元素（用于调试/迭代）
   */
  getAllElements(): TElement[] {
    const result: TElement[] = [];
    this.handleToEntry.forEach(entry => {
      result.push(entry.element);
    });
    return result;
  }
}
