import { IFilter } from '../interfaces/IFilter';

/**
 * 组合过滤器
 *
 * 使用 AND 逻辑组合多个过滤器（所有过滤器都必须通过）
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * const enemyFilter = new PredicateFilter<Agent>(a => a.isEnemy);
 * const excludeSelf = new ExcludeFilter(myAgent);
 * const layerFilter = new LayerMaskFilter(myLayer, masks);
 *
 * // 组合：必须是敌人 AND 不是自己 AND 在正确的层
 * const combined = new CompositeFilter([enemyFilter, excludeSelf, layerFilter]);
 * index.querySphere(pos, radius, callback, combined);
 * ```
 */
export class CompositeFilter<TElement> implements IFilter<TElement> {
  /**
   * 创建组合过滤器
   * @param filters - 使用 AND 逻辑组合的过滤器数组
   */
  constructor(
    private readonly filters: readonly IFilter<TElement>[]
  ) {}

  /**
   * 测试元素是否通过所有过滤器
   * @param element - 要测试的元素
   * @returns 如果元素通过所有过滤器则返回 true
   */
  test(element: TElement): boolean {
    return this.filters.every(filter => filter.test(element));
  }
}

/**
 * OR 组合过滤器
 *
 * 使用 OR 逻辑组合多个过滤器（任一过滤器通过即可）
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * const enemyFilter = new PredicateFilter<Agent>(a => a.isEnemy);
 * const lowHealthFilter = new PredicateFilter<Agent>(a => a.health < 20);
 *
 * // 匹配：是敌人 OR 生命值低
 * const combined = new OrCompositeFilter([enemyFilter, lowHealthFilter]);
 * ```
 */
export class OrCompositeFilter<TElement> implements IFilter<TElement> {
  /**
   * 创建 OR 组合过滤器
   * @param filters - 使用 OR 逻辑组合的过滤器数组
   */
  constructor(
    private readonly filters: readonly IFilter<TElement>[]
  ) {}

  /**
   * 测试元素是否通过任一过滤器
   * @param element - 要测试的元素
   * @returns 如果元素通过任一过滤器则返回 true
   */
  test(element: TElement): boolean {
    return this.filters.some(filter => filter.test(element));
  }
}
