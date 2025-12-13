import { IFilter } from '../interfaces/IFilter';

/**
 * 谓词过滤器
 *
 * 使用自定义谓词函数过滤元素
 *
 * 最灵活的过滤器 - 可以使用任何自定义逻辑
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * // 仅过滤敌人
 * const enemyFilter = new PredicateFilter<Agent>(agent => agent.isEnemy);
 *
 * // 按距离过滤
 * const nearFilter = new PredicateFilter<Agent>(
 *   agent => Vector2.distance(agent.position, myPos) < 50
 * );
 *
 * // 按属性过滤
 * const activeFilter = new PredicateFilter<Agent>(agent => agent.isActive);
 * ```
 */
export class PredicateFilter<TElement> implements IFilter<TElement> {
  /**
   * 创建谓词过滤器
   * @param predicate - 对要包含的元素返回 true 的函数
   */
  constructor(
    private readonly predicate: (element: TElement) => boolean
  ) {}

  /**
   * 针对谓词测试元素
   * @param element - 要测试的元素
   * @returns 谓词函数的结果
   */
  test(element: TElement): boolean {
    return this.predicate(element);
  }
}
