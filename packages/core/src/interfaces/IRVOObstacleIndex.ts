import { IVec2Like } from '../primitives/Vector2';
import { IVisibilityIndex } from './IVisibilityIndex';

/**
 * RVO 障碍物索引接口
 *
 * 扩展 IVisibilityIndex，添加障碍物邻居查询功能。
 * 用于 RVO 的 ORCA 计算。
 *
 * @template TObstacle - 障碍物类型
 *
 * @example
 * ```typescript
 * // 查询周围障碍物
 * obstacleIndex.queryObstacleNeighbors(
 *   agent.position,
 *   rangeSq,
 *   (obstacle, distSq) => {
 *     // 处理障碍物
 *   }
 * );
 *
 * // 可见性查询
 * const visible = obstacleIndex.queryVisibility(p1, p2, radius);
 * ```
 */
export interface IRVOObstacleIndex<TObstacle> extends IVisibilityIndex {
  /**
   * 查询指定位置周围的障碍物邻居
   *
   * @param position - 查询位置
   * @param rangeSq - 查询范围的平方
   * @param callback - 障碍物邻居回调
   */
  queryObstacleNeighbors(
    position: IVec2Like,
    rangeSq: number,
    callback: (obstacle: TObstacle, distSq: number) => void
  ): void;
}

/**
 * 检查一个对象是否实现了 IRVOObstacleIndex 接口
 *
 * @param obj - 要检查的对象
 * @returns 如果对象实现了 IRVOObstacleIndex 返回 true
 */
export function isRVOObstacleIndex<T>(obj: unknown): obj is IRVOObstacleIndex<T> {
  return (
    typeof obj === 'object' &&
    obj !== null &&
    'queryVisibility' in obj &&
    typeof (obj as IRVOObstacleIndex<T>).queryVisibility === 'function' &&
    'queryObstacleNeighbors' in obj &&
    typeof (obj as IRVOObstacleIndex<T>).queryObstacleNeighbors === 'function'
  );
}
