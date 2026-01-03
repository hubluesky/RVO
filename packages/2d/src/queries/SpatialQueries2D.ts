import { IVec2Like } from '../../../core/src/primitives/Vector2';
import { AABB2D } from '../../../core/src/primitives/AABB2D';
import { Ray2D } from '../../../core/src/primitives/Ray2D';
import { ISpatialIndex2D } from '../../../core/src/interfaces/ISpatialIndex';
import { IFilter } from '../../../core/src/interfaces/IFilter';

/**
 * 查询选项
 *
 * 空间查询的通用选项
 */
export interface QueryOptions<TElement> {
  /** 可选的过滤器，用于排除元素 */
  filter?: IFilter<TElement>;

  /** 返回结果的最大数量 */
  maxResults?: number;

  /** 最大搜索距离 */
  maxDistance?: number;
}

/**
 * 空间查询 2D
 *
 * **Unity Physics 风格的便捷 API** 用于空间查询。
 *
 * 提供高级查询方法，封装了低级 ISpatialIndex2D 回调 API，
 * 并使用更便捷的返回类型。
 *
 * 灵感来自 Unity 的 Physics 类：
 * - Physics.OverlapSphere() -> SpatialQueries2D.overlapSphere()
 * - Physics.OverlapSphereNonAlloc() -> SpatialQueries2D.overlapSphereNonAlloc()
 * - Physics.Raycast() -> SpatialQueries2D.raycastFirst()
 *
 * @example
 * ```typescript
 * // 查找半径内的所有代理
 * const nearby = SpatialQueries2D.overlapSphere(index, position, 10);
 *
 * // 查找最近的 5 个代理
 * const nearest = SpatialQueries2D.getKNearest(index, position, 5);
 *
 * // 射线投射查找第一个命中
 * const hit = SpatialQueries2D.raycastFirst(index, ray, 100);
 * ```
 */
export class SpatialQueries2D {
  /**
   * 查找圆形区域内的所有元素
   *
   * Unity 风格：Physics.OverlapSphere()
   *
   * **注意：** 会分配新数组。如需零分配，请使用 overlapSphereNonAlloc()
   *
   * @param index - 要查询的空间索引
   * @param center - 圆心
   * @param radius - 圆半径
   * @param options - 查询选项
   * @returns 找到的元素数组
   *
   * @example
   * ```typescript
   * const nearby = SpatialQueries2D.overlapSphere(index, agent.position, 10, {
   *   filter: new ExcludeFilter(agent),
   *   maxResults: 20
   * });
   * ```
   */
  static overlapSphere<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVec2Like,
    radius: number,
    options?: QueryOptions<TElement>
  ): TElement[] {
    const results: TElement[] = [];
    const maxResults = options?.maxResults ?? Infinity;

    index.querySphere(center, radius, (element) => {
      results.push(element);
      return results.length < maxResults; // 达到限制时停止
    }, options?.filter);

    return results;
  }

  /**
   * 查找圆形区域内的元素（零分配版本）
   *
   * Unity 风格：Physics.OverlapSphereNonAlloc()
   *
   * 用结果填充提供的数组。返回找到的元素数量。
   * 如果找到的元素数量超过数组容量，则仅填充数组。
   *
   * @param index - 要查询的空间索引
   * @param center - 圆心
   * @param radius - 圆半径
   * @param results - 预分配的数组，用于填充结果
   * @param options - 查询选项
   * @returns 找到的元素数量
   *
   * @example
   * ```typescript
   * // 预分配结果数组（跨帧复用）
   * const resultBuffer = new Array(100);
   * let count = SpatialQueries2D.overlapSphereNonAlloc(
   *   index,
   *   position,
   *   radius,
   *   resultBuffer
   * );
   * for (let i = 0; i < count; i++) {
   *   console.log('Found:', resultBuffer[i]);
   * }
   * ```
   */
  static overlapSphereNonAlloc<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVec2Like,
    radius: number,
    results: TElement[],
    options?: QueryOptions<TElement>
  ): number {
    let count = 0;

    index.querySphere(center, radius, (element) => {
      if (count < results.length) {
        results[count++] = element;
        return true;
      }
      return false; // 数组已满，停止
    }, options?.filter);

    return count;
  }

  /**
   * 查找边界框内的所有元素
   *
   * @param index - 要查询的空间索引
   * @param bounds - 查询边界框
   * @param options - 查询选项
   * @returns 找到的元素数组
   */
  static overlapBounds<TElement>(
    index: ISpatialIndex2D<TElement>,
    bounds: AABB2D,
    options?: QueryOptions<TElement>
  ): TElement[] {
    const results: TElement[] = [];
    const maxResults = options?.maxResults ?? Infinity;

    index.queryBounds(bounds, (element) => {
      results.push(element);
      return results.length < maxResults;
    }, options?.filter);

    return results;
  }

  /**
   * 查找点的 K 个最近邻居
   *
   * 返回按距离排序的结果（最近的优先）。
   *
   * @param index - 要查询的空间索引
   * @param point - 查询点
   * @param k - 要查找的邻居数量
   * @param options - 查询选项
   * @returns { element, distance } 对象数组，按距离排序
   *
   * @example
   * ```typescript
   * const nearest = SpatialQueries2D.getKNearest(index, position, 5, {
   *   maxDistance: 100,
   *   filter: new ExcludeFilter(myAgent)
   * });
   *
   * nearest.forEach(({ element, distance }) => {
   *   console.log(`Agent ${element.id} at distance ${distance}`);
   * });
   * ```
   */
  static getKNearest<TElement>(
    index: ISpatialIndex2D<TElement>,
    point: IVec2Like,
    k: number,
    options?: QueryOptions<TElement>
  ): Array<{ element: TElement; distance: number }> {
    const results: Array<{ element: TElement; distance: number }> = [];

    index.queryKNearest(
      point,
      k,
      options?.maxDistance ?? Infinity,
      (element, distSq) => {
        results.push({
          element,
          distance: Math.sqrt(distSq!)
        });
      },
      options?.filter
    );

    return results;
  }

  /**
   * 查找点的单个最近邻居
   *
   * k=1 查询的便捷方法。
   *
   * @param index - 要查询的空间索引
   * @param point - 查询点
   * @param options - 查询选项
   * @returns 最近的元素和距离，如果未找到则返回 null
   */
  static getNearest<TElement>(
    index: ISpatialIndex2D<TElement>,
    point: IVec2Like,
    options?: QueryOptions<TElement>
  ): { element: TElement; distance: number } | null {
    const results = this.getKNearest(index, point, 1, options);
    return results.length > 0 ? results[0] : null;
  }

  /**
   * 通过索引进行射线投射并返回第一个命中
   *
   * Unity 风格：Physics.Raycast()
   *
   * @param index - 要查询的空间索引
   * @param ray - 要投射的射线
   * @param maxDistance - 射线最大距离
   * @param options - 查询选项
   * @returns 第一个命中的元素和距离，如果未命中则返回 null
   *
   * @example
   * ```typescript
   * const ray = new Ray2D(origin, direction);
   * const hit = SpatialQueries2D.raycastFirst(index, ray, 100);
   * if (hit) {
   *   console.log(`Hit ${hit.element.id} at distance ${hit.distance}`);
   * }
   * ```
   */
  static raycastFirst<TElement>(
    index: ISpatialIndex2D<TElement>,
    ray: Ray2D,
    maxDistance: number,
    options?: QueryOptions<TElement>
  ): { element: TElement; distance: number } | null {
    let closest: { element: TElement; distance: number } | null = null;

    index.raycast(ray, maxDistance, (element, distSq) => {
      const distance = Math.sqrt(distSq!);
      if (!closest || distance < closest.distance) {
        closest = { element, distance };
      }
    }, options?.filter);

    return closest;
  }

  /**
   * 通过索引进行射线投射并返回所有命中
   *
   * Unity 风格：Physics.RaycastAll()
   *
   * @param index - 要查询的空间索引
   * @param ray - 要投射的射线
   * @param maxDistance - 射线最大距离
   * @param options - 查询选项
   * @returns 所有命中的元素和距离数组，按距离排序
   */
  static raycastAll<TElement>(
    index: ISpatialIndex2D<TElement>,
    ray: Ray2D,
    maxDistance: number,
    options?: QueryOptions<TElement>
  ): Array<{ element: TElement; distance: number }> {
    const hits: Array<{ element: TElement; distance: number }> = [];
    const maxResults = options?.maxResults ?? Infinity;

    index.raycast(ray, maxDistance, (element, distSq) => {
      hits.push({
        element,
        distance: Math.sqrt(distSq!)
      });
      return hits.length < maxResults;
    }, options?.filter);

    // 按距离排序（最近的优先）
    hits.sort((a, b) => a.distance - b.distance);

    return hits;
  }

  /**
   * 计算圆形区域内的元素数量（零分配）
   *
   * 当你只需要知道附近有多少元素，
   * 而不需要知道是哪些元素时很有用。
   *
   * @param index - 要查询的空间索引
   * @param center - 圆心
   * @param radius - 圆半径
   * @param options - 查询选项
   * @returns 找到的元素数量
   *
   * @example
   * ```typescript
   * const enemyCount = SpatialQueries2D.countInSphere(
   *   index,
   *   position,
   *   10,
   *   { filter: enemyFilter }
   * );
   * console.log(`${enemyCount} enemies nearby`);
   * ```
   */
  static countInSphere<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVec2Like,
    radius: number,
    options?: QueryOptions<TElement>
  ): number {
    let count = 0;
    index.querySphere(center, radius, () => {
      count++;
    }, options?.filter);
    return count;
  }

  /**
   * 计算边界框内的元素数量（零分配）
   *
   * @param index - 要查询的空间索引
   * @param bounds - 查询边界框
   * @param options - 查询选项
   * @returns 找到的元素数量
   */
  static countInBounds<TElement>(
    index: ISpatialIndex2D<TElement>,
    bounds: AABB2D,
    options?: QueryOptions<TElement>
  ): number {
    let count = 0;
    index.queryBounds(bounds, () => {
      count++;
    }, options?.filter);
    return count;
  }

  /**
   * 检查圆形区域内是否存在任何元素
   *
   * 在第一次匹配时提前终止以获得最佳性能。
   *
   * @param index - 要查询的空间索引
   * @param center - 圆心
   * @param radius - 圆半径
   * @param options - 查询选项
   * @returns 如果找到至少一个元素则返回 true
   *
   * @example
   * ```typescript
   * if (SpatialQueries2D.checkSphere(index, position, 5, { filter: enemyFilter })) {
   *   console.log('Enemy nearby!');
   * }
   * ```
   */
  static checkSphere<TElement>(
    index: ISpatialIndex2D<TElement>,
    center: IVec2Like,
    radius: number,
    options?: QueryOptions<TElement>
  ): boolean {
    let found = false;
    index.querySphere(center, radius, () => {
      found = true;
      return false; // 立即停止
    }, options?.filter);
    return found;
  }
}
