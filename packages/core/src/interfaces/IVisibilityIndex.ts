import { IVec2Like } from '../primitives/Vector2';

/**
 * 可见性查询接口
 *
 * 用于检测两点之间是否有障碍物阻挡。
 * 这是 BSP-Tree (线段分割) 特有的功能。
 *
 * @example
 * ```typescript
 * // 检查玩家是否能看到敌人
 * const canSee = obstacleIndex.queryVisibility(
 *   player.position,
 *   enemy.position,
 *   0  // 无半径
 * );
 *
 * // 检查是否有足够空间通过
 * const canPass = obstacleIndex.queryVisibility(
 *   start,
 *   end,
 *   agentRadius  // 考虑代理半径
 * );
 * ```
 */
export interface IVisibilityIndex {
  /**
   * 查询两点之间的可见性
   *
   * @param q1 - 第一个点
   * @param q2 - 第二个点
   * @param radius - 查询半径 (线段与障碍物的最小距离)
   * @returns 如果两点之间没有障碍物阻挡返回 true
   */
  queryVisibility(q1: IVec2Like, q2: IVec2Like, radius: number): boolean;
}

/**
 * 检查一个对象是否实现了 IVisibilityIndex 接口
 *
 * @param obj - 要检查的对象
 * @returns 如果对象实现了 IVisibilityIndex 返回 true
 */
export function isVisibilityIndex(obj: unknown): obj is IVisibilityIndex {
  return (
    typeof obj === 'object' &&
    obj !== null &&
    'queryVisibility' in obj &&
    typeof (obj as IVisibilityIndex).queryVisibility === 'function'
  );
}
