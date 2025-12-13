import { Agent } from '../Agent';
import { Simulator } from '../Simulator';
import { KdTree2D } from '../../packages/2d/src/algorithms/kdtree/KdTree2D';
import { HashGrid2D } from '../../packages/2d/src/algorithms/hashgrid/HashGrid2D';
import { SpatialHandle, ISpatialIndex2D } from '../../packages/core/src/interfaces/ISpatialIndex';
import { IVector2 } from '../../packages/core/src/primitives/Vector2';
import { AABB2D } from '../../packages/core/src/primitives/AABB2D';
import { IElementSemantics } from '../../packages/core/src/interfaces/IElementSemantics';
import { IFilter } from '../../packages/core/src/interfaces/IFilter';

/**
 * 空间索引类型
 */
export type SpatialIndexType = 'hashgrid' | 'kdtree';

/**
 * 用于零内存分配性能的可变AABB2D
 *
 * RVO2需要可变对象以避免GC压力。
 * 此类扩展AABB2D并提供可变访问。
 */
class MutableAABB2D extends AABB2D {
  /**
   * 更新所有边界值
   *
   * 使用类型断言绕过只读限制。
   * 这是安全的，因为我们控制此对象的生命周期。
   */
  update(minX: number, minY: number, maxX: number, maxY: number): void {
    (this as any).minX = minX;
    (this as any).minY = minY;
    (this as any).maxX = maxX;
    (this as any).maxY = maxY;
  }
}

/**
 * 直接代理语义
 *
 * **零内存分配**语义，直接访问Agent属性
 * 无需创建包装对象。
 *
 * 这是专门针对RVO2 Agent的性能优化实现。
 */
class DirectAgentSemantics implements IElementSemantics<Agent, AABB2D> {
  // 可重用的可变AABB对象，用于避免内存分配
  private readonly reusableAABB = new MutableAABB2D(0, 0, 0, 0);

  /**
   * 直接从Agent提取AABB边界
   *
   * **零内存分配**：每次重用相同的MutableAABB2D对象
   */
  getBounds(agent: Agent): AABB2D {
    const pos = agent.position;
    const r = agent.radius;
    this.reusableAABB.update(pos.x - r, pos.y - r, pos.x + r, pos.y + r);
    return this.reusableAABB;
  }

  /**
   * 直接返回Agent位置
   *
   * RVO2的Vector2已经与IVector2接口兼容
   * （两者都有只读的x和y属性），因此我们可以直接返回它
   * 无需创建适配器对象。
   */
  getPosition(agent: Agent): IVector2 {
    return agent.position as IVector2;
  }

  /**
   * 检查代理是否有效（未冻结）
   */
  isValid(agent: Agent): boolean {
    return !agent.isFreeze;
  }
}

/**
 * 可重用的复合代理过滤器
 *
 * **零内存分配**：对所有查询重用相同的过滤器对象。
 * 在每次查询前更新过滤器参数，而不是创建新实例。
 */
class ReusableCompositeAgentFilter implements IFilter<Agent> {
  private excludedAgent: Agent | null = null;
  private queryLayer: number = 0;
  private layerMasks: readonly number[] = [];

  /**
   * 更新过滤器参数（重用相同的过滤器对象）
   */
  update(excludedAgent: Agent, queryLayer: number, layerMasks: readonly number[]): void {
    this.excludedAgent = excludedAgent;
    this.queryLayer = queryLayer;
    this.layerMasks = layerMasks;
  }

  test(agent: Agent): boolean {
    // 排除自身
    if (agent === this.excludedAgent) {
      return false;
    }

    // 层级检查
    const mask = this.layerMasks[this.queryLayer];
    return (mask & (1 << agent.layer)) !== 0;
  }
}

/**
 * RVO空间索引适配器配置
 */
export interface RVOSpatialIndexConfig {
  /**
   * 空间索引类型
   * - 'hashgrid': 动态场景最优，O(1)更新（默认，推荐）
   * - 'kdtree': 静态场景，每帧需要重建
   */
  type?: SpatialIndexType;

  /**
   * HashGrid的单元格大小
   * 建议：2 × 平均邻居搜索半径
   * 默认：10
   */
  cellSize?: number;

  /**
   * KdTree的最大叶子节点大小
   * 默认：10
   */
  maxLeafSize?: number;
}

/**
 * RVO空间索引适配器
 *
 * 与RVO2的Simulator进行**性能优化**集成。
 *
 * 关键优化：
 * - ✅ 零包装对象分配（使用DirectAgentSemantics）
 * - ✅ 直接Agent访问（无中间数据结构）
 * - ✅ 可重用过滤器对象（每次查询零过滤器分配）
 * - ✅ 可重用AABB对象（每次插入零AABB分配）
 * - ✅ 向后兼容的API
 * - ✅ HashGrid支持增量更新（无需每帧重建）
 *
 * **性能对比**：
 * | 操作       | KdTree           | HashGrid         |
 * |-----------|------------------|------------------|
 * | 每帧更新   | O(n log n) 重建  | O(n) 增量更新    |
 * | 邻居查询   | O(log n + k)     | O(cells + k)     |
 * | GC压力     | 零               | 零               |
 *
 * @example
 * ```typescript
 * // 在Simulator构造函数中（使用HashGrid）
 * this.agentSpatialIndex = new RVOSpatialIndexAdapter(this, {
 *   type: 'hashgrid',
 *   cellSize: 10
 * });
 *
 * // 在doStep()中
 * this.agentSpatialIndex.buildAgentTree(); // HashGrid下是增量更新
 *
 * // 在Agent.computeNeighbors()中
 * rangeSq = spatialIndex.computeAgentNeighbors(this, rangeSq);
 * ```
 */
export class RVOSpatialIndexAdapter {
  private agentIndex: ISpatialIndex2D<Agent>;
  private agentHandles = new Map<Agent, SpatialHandle>();
  private readonly semantics: DirectAgentSemantics;
  private readonly reusableFilter = new ReusableCompositeAgentFilter();
  private readonly indexType: SpatialIndexType;
  private isFirstBuild: boolean = true;

  constructor(
    private readonly simulator: Simulator,
    config?: RVOSpatialIndexConfig
  ) {
    // 使用直接代理语义 - 零包装分配
    this.semantics = new DirectAgentSemantics();
    this.indexType = config?.type ?? 'hashgrid';

    // 根据配置创建空间索引
    if (this.indexType === 'hashgrid') {
      this.agentIndex = new HashGrid2D(this.semantics, {
        cellSize: config?.cellSize ?? 10
      });
    } else {
      this.agentIndex = new KdTree2D(this.semantics, {
        maxLeafSize: config?.maxLeafSize ?? 10
      });
    }
  }

  /**
   * 构建/更新代理树
   *
   * 替代AgentKdTree.buildAgentTree()
   *
   * **HashGrid模式**：增量更新 O(n) - 只更新位置变化的代理
   * **KdTree模式**：完全重建 O(n log n)
   *
   * 在每帧查询前调用此方法。
   */
  buildAgentTree(): void {
    if (this.indexType === 'hashgrid') {
      this.buildAgentTreeHashGrid();
    } else {
      this.buildAgentTreeKdTree();
    }
  }

  /**
   * HashGrid模式：增量更新
   */
  private buildAgentTreeHashGrid(): void {
    if (this.isFirstBuild) {
      // 首次构建：插入所有代理
      this.simulator.forEachAgent((agentNo) => {
        const agent = this.simulator.getAgent(agentNo);
        if (agent && !agent.isFreeze) {
          const handle = this.agentIndex.insert(agent);
          this.agentHandles.set(agent, handle);
        }
      });
      this.isFirstBuild = false;
    } else {
      // 增量更新：只更新代理位置
      this.simulator.forEachAgent((agentNo) => {
        const agent = this.simulator.getAgent(agentNo);
        if (!agent) return;

        const handle = this.agentHandles.get(agent);

        if (agent.isFreeze) {
          // 冻结的代理从索引中移除
          if (handle !== undefined) {
            this.agentIndex.remove(handle);
            this.agentHandles.delete(agent);
          }
        } else if (handle !== undefined) {
          // 更新代理位置
          this.agentIndex.update(handle, agent);
        } else {
          // 新激活的代理
          const newHandle = this.agentIndex.insert(agent);
          this.agentHandles.set(agent, newHandle);
        }
      });
    }
  }

  /**
   * KdTree模式：完全重建
   */
  private buildAgentTreeKdTree(): void {
    // 清除之前的数据
    this.agentIndex.clear();
    this.agentHandles.clear();

    // 直接插入所有代理（无包装对象！）
    this.simulator.forEachAgent((agentNo) => {
      const agent = this.simulator.getAgent(agentNo);
      if (agent && !agent.isFreeze) {
        const handle = this.agentIndex.insert(agent);
        this.agentHandles.set(agent, handle);
      }
    });

    // 重建树（KdTree需要）
    this.agentIndex.rebuild();
    this.isFirstBuild = false;
  }

  /**
   * 添加新代理到空间索引
   *
   * 用于在模拟运行时动态添加代理
   */
  addAgent(agent: Agent): void {
    if (agent.isFreeze) return;
    if (this.agentHandles.has(agent)) return;

    const handle = this.agentIndex.insert(agent);
    this.agentHandles.set(agent, handle);

    // KdTree需要重建，但可以延迟到下一次buildAgentTree
    // HashGrid不需要任何额外操作
  }

  /**
   * 计算代理邻居
   *
   * 替代AgentKdTree.computeAgentNeighbors()
   *
   * **性能**：零分配 - 重用过滤器对象
   *
   * @param agent - 要查找邻居的代理
   * @param rangeSq - 平方搜索范围
   * @returns 邻居插入后更新的rangeSq
   */
  computeAgentNeighbors(agent: Agent, rangeSq: number): number {
    const radius = Math.sqrt(rangeSq);
    let actualRangeSq = rangeSq;

    // 重用过滤器对象（零分配！）
    this.reusableFilter.update(agent, agent.layer, this.simulator.layerMasks);

    // 查询球体
    this.agentIndex.querySphere(
      agent.position as IVector2,
      radius,
      (neighbor, distSq) => {
        // 调用代理的insertAgentNeighbor方法
        // 此方法处理优先队列并返回更新的rangeSq
        actualRangeSq = agent.insertAgentNeighbor(neighbor, actualRangeSq);
      },
      this.reusableFilter
    );

    return actualRangeSq;
  }

  /**
   * 查询附近代理
   *
   * 替代AgentKdTree.queryNearAgent()
   *
   * @param point - 查询点
   * @param radius - 搜索半径
   * @param callback - 对每个找到的代理的回调
   */
  queryNearAgent(
    point: IVector2,
    radius: number,
    callback: (agentId: number) => void
  ): void {
    this.agentIndex.querySphere(
      point,
      radius,
      (agent) => {
        callback(agent.id);
      }
    );
  }

  /**
   * 从空间索引中删除代理
   *
   * 替代AgentKdTree.delAgent()
   *
   * @param agent - 要移除的代理
   */
  delAgent(agent: Agent): void {
    const handle = this.agentHandles.get(agent);
    if (handle !== undefined) {
      this.agentIndex.remove(handle);
      this.agentHandles.delete(agent);
    }
  }

  /**
   * 获取空间索引的统计信息
   *
   * 用于调试和性能分析。
   */
  getStats() {
    return this.agentIndex.getStats();
  }

  /**
   * 获取使用的空间索引类型
   */
  getIndexType(): SpatialIndexType {
    return this.indexType;
  }

  // === 技能检测查询方法 ===

  /**
   * 圆形范围查询
   *
   * 适用于：AOE技能、范围检测
   *
   * @param center - 圆心位置
   * @param radius - 搜索半径
   * @param callback - 对每个找到的代理的回调，返回false停止查询
   * @param layerMask - 可选的层级掩码，用于过滤特定层级
   * @returns 找到的代理数量
   */
  queryCircle(
    center: IVector2,
    radius: number,
    callback: (agent: Agent, distance: number) => void | boolean,
    layerMask?: number
  ): number {
    return this.agentIndex.querySphere(
      center,
      radius,
      (agent, distSq) => {
        if (layerMask !== undefined && !(layerMask & (1 << agent.layer))) {
          return; // 层级不匹配，跳过
        }
        return callback(agent, Math.sqrt(distSq ?? 0));
      }
    );
  }

  /**
   * 扇形范围查询
   *
   * 适用于：锥形技能、扇形攻击、视野检测
   *
   * @param origin - 扇形原点
   * @param direction - 扇形朝向（归一化向量）
   * @param radius - 扇形半径
   * @param halfAngle - 扇形半角（弧度），例如 Math.PI/6 表示60度扇形
   * @param callback - 对每个找到的代理的回调
   * @param layerMask - 可选的层级掩码
   * @returns 找到的代理数量
   */
  querySector(
    origin: IVector2,
    direction: IVector2,
    radius: number,
    halfAngle: number,
    callback: (agent: Agent, distance: number) => void | boolean,
    layerMask?: number
  ): number {
    const cosHalfAngle = Math.cos(halfAngle);
    let count = 0;

    this.agentIndex.querySphere(origin, radius, (agent, distSq) => {
      // 层级过滤
      if (layerMask !== undefined && !(layerMask & (1 << agent.layer))) {
        return;
      }

      const pos = agent.position;
      const dx = pos.x - origin.x;
      const dy = pos.y - origin.y;
      const len = Math.sqrt(dx * dx + dy * dy);

      // 原点处的代理直接包含
      if (len < 0.0001) {
        count++;
        return callback(agent, 0);
      }

      // 计算与方向的夹角
      const dot = (dx * direction.x + dy * direction.y) / len;

      if (dot >= cosHalfAngle) {
        count++;
        return callback(agent, len);
      }
    });

    return count;
  }

  /**
   * 矩形范围查询
   *
   * 适用于：矩形技能、直线冲击波
   *
   * @param center - 矩形中心
   * @param halfWidth - 矩形半宽
   * @param halfHeight - 矩形半高
   * @param rotation - 旋转角度（弧度）
   * @param callback - 对每个找到的代理的回调
   * @param layerMask - 可选的层级掩码
   * @returns 找到的代理数量
   */
  queryRectangle(
    center: IVector2,
    halfWidth: number,
    halfHeight: number,
    rotation: number,
    callback: (agent: Agent, distance: number) => void | boolean,
    layerMask?: number
  ): number {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);
    const boundingRadius = Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
    let count = 0;

    this.agentIndex.querySphere(center, boundingRadius, (agent, distSq) => {
      // 层级过滤
      if (layerMask !== undefined && !(layerMask & (1 << agent.layer))) {
        return;
      }

      const pos = agent.position;

      // 转换到局部坐标系
      const dx = pos.x - center.x;
      const dy = pos.y - center.y;
      const localX = dx * cos + dy * sin;
      const localY = -dx * sin + dy * cos;

      // 检查是否在矩形内
      if (Math.abs(localX) <= halfWidth && Math.abs(localY) <= halfHeight) {
        count++;
        return callback(agent, Math.sqrt(distSq ?? 0));
      }
    });

    return count;
  }

  /**
   * 射线查询
   *
   * 适用于：直线技能、弹道检测、视线检测
   *
   * @param origin - 射线起点
   * @param direction - 射线方向（归一化向量）
   * @param maxDistance - 最大检测距离
   * @param callback - 对每个命中的代理的回调（按距离排序）
   * @param layerMask - 可选的层级掩码
   * @returns 命中的代理数量
   */
  queryRay(
    origin: IVector2,
    direction: IVector2,
    maxDistance: number,
    callback: (agent: Agent, distance: number) => void | boolean,
    layerMask?: number
  ): number {
    // 使用AABB包围盒近似射线查询区域
    const endX = origin.x + direction.x * maxDistance;
    const endY = origin.y + direction.y * maxDistance;

    const minX = Math.min(origin.x, endX);
    const maxX = Math.max(origin.x, endX);
    const minY = Math.min(origin.y, endY);
    const maxY = Math.max(origin.y, endY);

    const candidates: Array<{ agent: Agent; t: number }> = [];

    // 先收集AABB范围内的候选
    const bounds = new AABB2D(minX, minY, maxX, maxY);
    this.agentIndex.queryBounds(bounds, (agent) => {
      // 层级过滤
      if (layerMask !== undefined && !(layerMask & (1 << agent.layer))) {
        return;
      }

      // 射线-圆相交测试
      const pos = agent.position;
      const radius = agent.radius;

      const ocX = pos.x - origin.x;
      const ocY = pos.y - origin.y;
      const tca = ocX * direction.x + ocY * direction.y;

      // 在射线后方
      if (tca < -radius) return;

      const d2 = ocX * ocX + ocY * ocY - tca * tca;
      const r2 = radius * radius;

      if (d2 > r2) return; // 未命中

      const thc = Math.sqrt(r2 - d2);
      let t = tca - thc;

      if (t < 0) t = tca + thc;
      if (t < 0 || t > maxDistance) return;

      candidates.push({ agent, t });
    });

    // 按距离排序
    candidates.sort((a, b) => a.t - b.t);

    // 调用回调
    let count = 0;
    for (const { agent, t } of candidates) {
      count++;
      const result = callback(agent, t);
      if (result === false) break;
    }

    return count;
  }

  /**
   * 获取K个最近的代理
   *
   * 适用于：寻找最近目标、AI决策
   *
   * @param point - 查询点
   * @param k - 需要的代理数量
   * @param maxDistance - 最大搜索距离
   * @param callback - 对每个找到的代理的回调（按距离从近到远）
   * @param layerMask - 可选的层级掩码
   * @returns 找到的代理数量
   */
  queryKNearest(
    point: IVector2,
    k: number,
    maxDistance: number,
    callback: (agent: Agent, distance: number) => void | boolean,
    layerMask?: number
  ): number {
    const filter = layerMask !== undefined
      ? { test: (agent: Agent) => (layerMask & (1 << agent.layer)) !== 0 }
      : undefined;

    return this.agentIndex.queryKNearest(
      point,
      k,
      maxDistance,
      (agent, distSq) => callback(agent, Math.sqrt(distSq ?? 0)),
      filter
    );
  }

  /**
   * 重置适配器状态
   *
   * 清除所有数据，下次buildAgentTree时重新构建
   */
  reset(): void {
    this.agentIndex.clear();
    this.agentHandles.clear();
    this.isFirstBuild = true;
  }
}
