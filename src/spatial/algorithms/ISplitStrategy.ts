import { IVec2Like } from '../primitives/Vector2';

/**
 * 分割平面描述
 *
 * 支持两种类型的分割:
 * - 轴对齐分割: axis = 'x' | 'y', value = 分割位置
 * - 线段分割: lineStart, lineEnd 定义分割线
 */
export interface SplitPlane {
  /** 分割类型 */
  readonly type: 'axis-aligned' | 'line';

  /** 轴对齐分割时的轴 */
  readonly axis?: 'x' | 'y';

  /** 轴对齐分割时的分割值 */
  readonly value?: number;

  /** 线段分割时的起点 */
  readonly lineStart?: IVec2Like;

  /** 线段分割时的终点 */
  readonly lineEnd?: IVec2Like;

  /** 分割平面关联的元素索引 (用于 BSP 树) */
  readonly elementIndex?: number;
}

/**
 * 元素相对于分割面的分类结果
 */
export enum SplitClassification {
  /** 元素完全在分割面左侧/负侧 */
  LEFT = -1,
  /** 元素跨越分割面 */
  SPANNING = 0,
  /** 元素完全在分割面右侧/正侧 */
  RIGHT = 1
}

/**
 * 分割结果
 *
 * @template TElement - 元素类型
 */
export interface SplitResult<TElement> {
  /** 左侧元素 */
  readonly leftElements: TElement[];
  /** 右侧元素 */
  readonly rightElements: TElement[];
  /** 新创建的元素 (如果分割产生了新元素) */
  readonly newElements?: TElement[];
}

/**
 * 分割策略接口
 *
 * 定义如何选择分割平面和如何分类元素。
 * 通过实现不同的策略，可以支持:
 * - KD-Tree: 轴对齐分割 (AxisAlignedSplit)
 * - BSP-Tree: 任意方向线段分割 (LineSplit)
 *
 * @template TElement - 元素类型
 * @template TBounds - 边界类型
 *
 * @example
 * ```typescript
 * // KD-Tree 策略
 * const kdStrategy = new AxisAlignedSplit(semantics);
 * const tree1 = new BinarySpaceTree2D(semantics, kdStrategy);
 *
 * // BSP-Tree 策略
 * const bspStrategy = new LineSplit(lineSemantics);
 * const tree2 = new BinarySpaceTree2D(lineSemantics, bspStrategy);
 * ```
 */
export interface ISplitStrategy<TElement, TBounds> {
  /**
   * 选择最优分割平面
   *
   * @param elements - 要分割的元素
   * @param bounds - 当前节点的边界
   * @param depth - 当前深度
   * @returns 分割平面描述, 或 null 表示不分割 (创建叶子节点)
   */
  selectSplitPlane(
    elements: readonly TElement[],
    bounds: TBounds,
    depth: number
  ): SplitPlane | null;

  /**
   * 判断元素相对于分割面的位置
   *
   * @param element - 要分类的元素
   * @param plane - 分割平面
   * @returns 分类结果
   */
  classify(element: TElement, plane: SplitPlane): SplitClassification;

  /**
   * 执行分割操作
   *
   * 对于某些策略 (如 BSP-Tree), 可能需要分割跨越分割面的元素。
   *
   * @param elements - 要分割的元素
   * @param plane - 分割平面
   * @returns 分割结果
   */
  split(elements: readonly TElement[], plane: SplitPlane): SplitResult<TElement>;

  /**
   * 计算点到分割面的有符号距离
   *
   * 正值表示点在右侧/正侧, 负值表示在左侧/负侧。
   * 用于查询时确定遍历顺序。
   *
   * @param point - 查询点
   * @param plane - 分割平面
   * @returns 有符号距离
   */
  signedDistance(point: IVec2Like, plane: SplitPlane): number;

  /**
   * 计算点到分割面的平方距离
   *
   * 用于判断查询范围是否需要跨越分割面。
   *
   * @param point - 查询点
   * @param plane - 分割平面
   * @returns 平方距离 (始终为正)
   */
  distanceSq?(point: IVec2Like, plane: SplitPlane): number;
}
