import { IVec2Like } from '../primitives/Vector2';

/**
 * 元素语义接口
 *
 * **关键抽象** - 启用与框架无关的空间索引
 *
 * 定义如何从任意元素类型中提取空间信息。
 * 灵感来自Unreal Engine的FOctreeSemantics模式。
 *
 * 此接口将空间索引与元素类型完全解耦，
 * 允许相同的空间算法与代理、游戏对象、
 * 粒子或任何其他空间索引数据一起工作。
 *
 * @template TElement - 被索引的元素类型（完全任意）
 * @template TBounds - 边界体积类型（AABB2D, Circle2D等）
 *
 * @example
 * ```typescript
 * // 对于带位置和半径的RVO2代理
 * class AgentSemantics implements IElementSemantics<Agent, AABB2D> {
 *   getBounds(agent: Agent): AABB2D {
 *     return AABB2D.fromCircle(agent.position, agent.radius);
 *   }
 *   getPosition(agent: Agent): IVector2 {
 *     return agent.position;
 *   }
 * }
 *
 * // 对于任意游戏对象
 * class GameObjectSemantics implements IElementSemantics<GameObject, AABB2D> {
 *   getBounds(obj: GameObject): AABB2D {
 *     return obj.bounds;
 *   }
 * }
 * ```
 */
export interface IElementSemantics<TElement, TBounds> {
  /**
   * 从元素中提取边界体积
   *
   * **性能关键** - 此方法在空间查询和树构建期间频繁调用！
   *
   * 建议：
   * - 尽可能返回预计算或缓存的边界
   * - 避免在此方法内分配内存
   * - 保持计算轻量级
   *
   * @param element - 要提取边界的元素
   * @returns 元素的边界体积
   */
  getBounds(element: TElement): TBounds;

  /**
   * 从元素中提取位置（中心点）
   *
   * **可选** - 如果未实现，空间索引将使用getBounds()返回的边界体积的中心。
   *
   * 在以下情况实现此方法：
   * - 元素有明确的位置属性
   * - 计算位置比计算边界中心更便宜
   * - 你需要精确的位置用于k最近邻查询
   *
   * @param element - 要提取位置的元素
   * @returns 元素的中心位置，或undefined以使用边界中心
   */
  getPosition?(element: TElement): IVec2Like;

  /**
   * 检查元素是否仍然有效
   *
   * **可选** - 用于处理仍在空间索引中但已删除或失效的元素。
   *
   * 在以下情况实现此方法：
   * - 元素可以标记为已删除而不从索引中移除
   * - 元素可能在查询期间变为无效
   * - 你有验证机制（例如，弱引用）
   *
   * @param element - 要验证的元素
   * @returns 如果元素有效返回true，应跳过返回false
   */
  isValid?(element: TElement): boolean;

  /**
   * 获取元素的碰撞半径
   *
   * 用于精确的圆形查询检测。querySphere 将使用此半径
   * 判断元素是否与查询圆相交，而非仅检查中心点。
   *
   * 对于非圆形元素，返回包围圆的半径。
   *
   * @param element - 要提取半径的元素
   * @returns 元素的碰撞半径
   */
  getRadius(element: TElement): number;
}
