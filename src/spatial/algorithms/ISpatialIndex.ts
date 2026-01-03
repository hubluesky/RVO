import { IVec2Like } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { Ray2D } from '../primitives/Ray2D';
import { IFilter } from '../filters/IFilter';

/**
 * 空间句柄
 *
 * 用于跟踪空间索引中已插入元素的不透明标识符。
 * 类似于Godot的BroadPhase ID系统。
 *
 * 使用句柄可以高效地更新或删除元素，无需搜索。
 */
export type SpatialHandle = number;

/**
 * 查询结果回调
 *
 * 在空间查询期间为每个找到的元素调用。
 *
 * @param element - 找到的元素
 * @param distanceSq - 到查询点的平方距离（可选，用于基于距离的查询）
 * @returns 返回false以提前停止查询，返回void/true继续
 *
 * @example
 * ```typescript
 * // 收集所有结果
 * const results: Agent[] = [];
 * index.querySphere(center, radius, (agent) => {
 *   results.push(agent);
 * });
 *
 * // 找到第一个匹配项并停止
 * let found: Agent | null = null;
 * index.querySphere(center, radius, (agent) => {
 *   if (agent.isEnemy) {
 *     found = agent;
 *     return false; // 停止搜索
 *   }
 * });
 * ```
 */
export type QueryCallback<TElement> = (
  element: TElement,
  distanceSq?: number
) => void | boolean;

/**
 * 空间索引统计信息
 *
 * 提供用于调试和优化的内部结构洞察。
 */
export interface SpatialIndexStats {
  /** 索引中的元素总数 */
  elementCount: number;

  /** 内部节点数量（如适用） */
  nodeCount?: number;

  /** 最大树深度（如适用） */
  maxDepth?: number;

  /** 每个叶节点的平均元素数（如适用） */
  averageElementsPerLeaf?: number;

  /** 大约内存使用量（字节，如可用） */
  memoryUsage?: number;
}

/**
 * 通用2D空间索引接口
 *
 * 所有空间索引算法的**核心抽象**。
 *
 * 灵感来自：
 * - Unity Physics：简洁的API，回调模式，NonAlloc变体
 * - Godot BroadPhase：基于句柄的元素跟踪
 * - Unreal Octree：带语义的泛型元素类型
 *
 * 实现：
 * - KdTree2D：静态/半静态场景，k-NN查询优秀
 * - QuadTree2D：动态场景，空间分区
 * - HashGrid2D：高动态场景（粒子），O(1)更新
 * - BVH2D：平衡层级结构，适合射线检测密集场景
 * - SweepAndPrune2D：简单轴扫描，适合小数据集
 *
 * @template TElement - 被索引的元素类型（完全任意）
 *
 * @example
 * ```typescript
 * // 创建带语义的索引
 * const semantics = new CircleSemantics<Agent>();
 * const index = new KdTree2D(semantics);
 *
 * // 插入元素
 * const handle = index.insert(agent);
 *
 * // 查询附近元素
 * index.querySphere(position, radius, (agent) => {
 *   console.log('Found:', agent.id);
 * });
 *
 * // 更新元素
 * index.update(handle, agent);
 *
 * // 删除元素
 * index.remove(handle);
 * ```
 */
export interface ISpatialIndex2D<TElement> {
  // === 元素管理 ===

  /**
   * 向空间索引中插入元素
   *
   * @param element - 要插入的元素
   * @returns 用于后续更新/删除的句柄
   *
   * @example
   * ```typescript
   * const handle = index.insert(agent);
   * agentHandles.set(agent, handle);
   * ```
   */
  insert(element: TElement): SpatialHandle;

  /**
   * 批量插入多个元素
   *
   * **可选** - 实现可以提供此方法以在一次插入多个元素时获得更好的性能。
   *
   * @param elements - 要插入的元素
   * @returns 已插入元素的句柄（与输入顺序相同）
   */
  insertBatch?(elements: readonly TElement[]): SpatialHandle[];

  /**
   * 更新元素的空间信息
   *
   * 对于移动的动态元素，比删除+插入更高效。
   *
   * @param handle - insert()返回的句柄
   * @param element - 更新后的元素（可能是属性已更改的同一对象）
   *
   * @example
   * ```typescript
   * // 代理移动了
   * agent.position = newPosition;
   * index.update(handle, agent);
   * ```
   */
  update(handle: SpatialHandle, element: TElement): void;

  /**
   * 从空间索引中删除元素
   *
   * @param handle - insert()返回的句柄
   * @returns 如果找到并删除了元素返回true，句柄无效返回false
   */
  remove(handle: SpatialHandle): boolean;

  /**
   * 批量删除多个元素
   *
   * **可选** - 实现可以提供此方法以获得更好的性能。
   *
   * @param handles - 要删除的句柄
   * @returns 成功删除的元素数量
   */
  removeBatch?(handles: readonly SpatialHandle[]): number;

  /**
   * 清除索引中的所有元素
   */
  clear(): void;

  /**
   * 重建空间索引
   *
   * **行为因实现而异：**
   * - 静态结构（KdTree）：**必需** - 插入/删除后必须调用
   * - 动态结构（HashGrid, BVH）：可能是空操作或优化提示
   *
   * @example
   * ```typescript
   * // KdTree：需要重建
   * agents.forEach(a => kdTree.insert(a));
   * kdTree.rebuild(); // 必须调用！
   *
   * // HashGrid：重建是空操作
   * agents.forEach(a => hashGrid.insert(a));
   * hashGrid.rebuild(); // 可选，不做任何事
   * ```
   */
  rebuild(): void;

  // === 空间查询 ===

  /**
   * 查询AABB内的所有元素
   *
   * @param bounds - 查询边界框
   * @param callback - 对每个找到的元素调用
   * @param filter - 可选的过滤器用于排除元素
   * @returns 找到的元素数量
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
   * 查询圆形区域内的所有元素
   *
   * Unity风格：Physics.OverlapSphere()
   *
   * @param center - 圆心
   * @param radius - 圆半径
   * @param callback - 对每个找到的元素调用
   * @param filter - 可选的过滤器用于排除元素
   * @returns 找到的元素数量
   *
   * @example
   * ```typescript
   * // 查找10单位内的所有代理
   * index.querySphere(position, 10, (agent, distSq) => {
   *   const dist = Math.sqrt(distSq!);
   *   console.log(`Agent ${agent.id} at distance ${dist}`);
   * });
   * ```
   */
  querySphere(
    center: IVec2Like,
    radius: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  /**
   * 查询到某点的K个最近邻居
   *
   * 回调按距离排序调用元素（最近的优先）。
   * 提供distanceSq参数以避免冗余的sqrt()调用。
   *
   * @param point - 查询点
   * @param k - 要查找的邻居数量
   * @param maxDistance - 最大搜索距离
   * @param callback - 对每个邻居调用（从近到远）
   * @param filter - 可选的过滤器用于排除元素
   * @returns 找到的邻居数量（可能少于k）
   *
   * @example
   * ```typescript
   * // 查找5个最近的代理
   * index.queryKNearest(position, 5, 100, (agent, distSq) => {
   *   console.log(`Neighbor: ${agent.id}, distance: ${Math.sqrt(distSq!)}`);
   * });
   * ```
   */
  queryKNearest(
    point: IVec2Like,
    k: number,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  /**
   * 通过空间索引进行射线检测
   *
   * Unity风格：Physics.RaycastAll()
   *
   * 回调按命中距离顺序调用（从近到远）。
   * 从回调返回false可提前停止射线检测。
   *
   * @param ray - 要投射的射线
   * @param maxDistance - 最大射线距离
   * @param callback - 对每个命中的元素调用
   * @param filter - 可选的过滤器用于排除元素
   * @returns 命中的元素数量
   *
   * @example
   * ```typescript
   * const ray = new Ray2D(origin, direction);
   * index.raycast(ray, 100, (agent, distSq) => {
   *   console.log(`Hit: ${agent.id} at ${Math.sqrt(distSq!)}`);
   *   return true; // 继续到下一个命中
   * });
   * ```
   */
  raycast(
    ray: Ray2D,
    maxDistance: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  /**
   * 查询扇形区域内的所有元素
   *
   * 适用于锥形攻击、视野检测等场景。
   *
   * @param origin - 扇形原点（圆心）
   * @param direction - 扇形中心方向（归一化向量）
   * @param radius - 扇形半径
   * @param halfAngle - 扇形半角（弧度）
   * @param callback - 对每个找到的元素调用
   * @param filter - 可选的过滤器用于排除元素
   * @returns 找到的元素数量
   *
   * @example
   * ```typescript
   * // 查询前方60度锥形范围内的敌人
   * const direction = { x: 1, y: 0 };
   * index.querySector(position, direction, 50, Math.PI / 6, (enemy) => {
   *   console.log('Enemy in sight:', enemy.id);
   * });
   * ```
   */
  querySector?(
    origin: IVec2Like,
    direction: IVec2Like,
    radius: number,
    halfAngle: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  /**
   * 查询旋转矩形（有向包围盒）区域内的所有元素
   *
   * 适用于非轴对齐的矩形区域检测。
   *
   * @param center - 矩形中心
   * @param halfWidth - 矩形半宽
   * @param halfHeight - 矩形半高
   * @param rotation - 旋转角度（弧度）
   * @param callback - 对每个找到的元素调用
   * @param filter - 可选的过滤器用于排除元素
   * @returns 找到的元素数量
   *
   * @example
   * ```typescript
   * // 查询旋转45度的矩形区域
   * index.queryOrientedBox(center, 50, 30, Math.PI / 4, (agent) => {
   *   console.log('Agent in box:', agent.id);
   * });
   * ```
   */
  queryOrientedBox?(
    center: IVec2Like,
    halfWidth: number,
    halfHeight: number,
    rotation: number,
    callback: QueryCallback<TElement>,
    filter?: IFilter<TElement>
  ): number;

  // === 内省 ===

  /**
   * 获取空间索引的统计信息
   *
   * 用于调试和性能调优。
   *
   * @returns 统计对象
   */
  getStats(): SpatialIndexStats;
}
