/**
 * 过滤器接口
 *
 * 启用空间查询结果的选择性过滤。
 * 灵感来自Unity的LayerMask系统。
 *
 * @template TElement - 被过滤的元素类型
 *
 * @example
 * ```typescript
 * // 按谓词过滤
 * const enemyFilter = new PredicateFilter<Agent>(agent => agent.isEnemy);
 *
 * // 按层过滤（Unity风格）
 * const layerFilter = new LayerMaskFilter(myLayer, layerMasks);
 *
 * // 组合过滤器
 * const combined = new CompositeFilter([enemyFilter, distanceFilter]);
 * ```
 */
export interface IFilter<TElement> {
  /**
   * 测试元素是否应包含在查询结果中
   *
   * @param element - 要测试的元素
   * @returns 如果元素应被包含返回true，排除返回false
   */
  test(element: TElement): boolean;
}
