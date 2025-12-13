import { IFilter } from '../interfaces/IFilter';

/**
 * 排除过滤器
 *
 * 从查询结果中排除特定元素
 *
 * **适用场景：**
 * - 邻居查询（排除自己）
 * - "除 X 外的所有"查询
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * // 查找邻居，排除自己
 * const excludeSelf = new ExcludeFilter(myAgent);
 * index.querySphere(myAgent.position, radius, callback, excludeSelf);
 * ```
 */
export class ExcludeFilter<TElement> implements IFilter<TElement> {
  /**
   * 创建排除过滤器
   * @param excluded - 要从结果中排除的元素
   */
  constructor(
    private readonly excluded: TElement
  ) {}

  /**
   * 测试元素是否应包含（不是被排除的元素）
   * @param element - 要测试的元素
   * @returns 如果元素是被排除的元素则返回 false，否则返回 true
   */
  test(element: TElement): boolean {
    return element !== this.excluded;
  }
}
