import { IVec2Like } from '../../../../../core/src/primitives/Vector2';
import { AABB2D } from '../../../../../core/src/primitives/AABB2D';
import { IElementSemantics } from '../../../../../core/src/interfaces/IElementSemantics';
import {
  ISplitStrategy,
  SplitPlane,
  SplitClassification,
  SplitResult
} from '../../../../../core/src/interfaces/ISplitStrategy';

/**
 * 轴对齐分割策略
 *
 * 实现传统 KD-Tree 的分割逻辑：
 * - 选择范围最大的轴 (X 或 Y)
 * - 在中点分割
 * - 元素按中心点分类到左右子树
 *
 * **适用场景：**
 * - 点/圆形元素的空间索引
 * - K 最近邻查询
 * - 范围查询
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * const semantics = new CircleSemantics<Agent>();
 * const strategy = new AxisAlignedSplit(semantics);
 * const tree = new BinarySpaceTree2D(semantics, strategy);
 * ```
 */
export class AxisAlignedSplit<TElement>
  implements ISplitStrategy<TElement, AABB2D> {

  /**
   * 创建轴对齐分割策略
   *
   * @param semantics - 元素语义，用于获取元素边界
   */
  constructor(
    private readonly semantics: IElementSemantics<TElement, AABB2D>
  ) { }

  /**
   * 选择最优分割平面
   *
   * 策略：选择范围最大的轴，在中点分割。
   *
   * @param elements - 要分割的元素
   * @param bounds - 当前节点的边界
   * @param depth - 当前深度 (未使用，可用于交替轴策略)
   * @returns 分割平面，或 null 如果无法分割
   */
  selectSplitPlane(
    elements: readonly TElement[],
    bounds: AABB2D,
    depth: number
  ): SplitPlane | null {
    if (elements.length <= 1) {
      return null;
    }

    // 选择范围最大的轴
    const rangeX = bounds.maxX - bounds.minX;
    const rangeY = bounds.maxY - bounds.minY;
    const axis: 'x' | 'y' = rangeX > rangeY ? 'x' : 'y';

    // 在中点分割
    const value = axis === 'x'
      ? (bounds.maxX + bounds.minX) * 0.5
      : (bounds.maxY + bounds.minY) * 0.5;

    return {
      type: 'axis-aligned',
      axis,
      value
    };
  }

  /**
   * 判断元素相对于分割面的位置
   *
   * @param element - 要分类的元素
   * @param plane - 分割平面
   * @returns 分类结果 (LEFT 或 RIGHT)
   */
  classify(element: TElement, plane: SplitPlane): SplitClassification {
    if (plane.type !== 'axis-aligned' || !plane.axis || plane.value === undefined) {
      return SplitClassification.SPANNING;
    }

    const bounds = this.semantics.getBounds(element);
    const center = plane.axis === 'x'
      ? (bounds.minX + bounds.maxX) * 0.5
      : (bounds.minY + bounds.maxY) * 0.5;

    // 点分割不会有 SPANNING 情况
    if (center < plane.value) {
      return SplitClassification.LEFT;
    } else {
      return SplitClassification.RIGHT;
    }
  }

  /**
   * 执行分割操作
   *
   * 将元素按中心点分类到左右子树。
   * 处理退化情况（所有元素在一侧）。
   *
   * @param elements - 要分割的元素
   * @param plane - 分割平面
   * @returns 分割结果
   */
  split(
    elements: readonly TElement[],
    plane: SplitPlane
  ): SplitResult<TElement> {
    const leftElements: TElement[] = [];
    const rightElements: TElement[] = [];

    for (const element of elements) {
      const classification = this.classify(element, plane);

      if (classification === SplitClassification.LEFT) {
        leftElements.push(element);
      } else {
        rightElements.push(element);
      }
    }

    // 处理退化情况：如果一侧为空，移动一个元素过去
    if (leftElements.length === 0 && rightElements.length > 0) {
      leftElements.push(rightElements.pop()!);
    } else if (rightElements.length === 0 && leftElements.length > 0) {
      rightElements.push(leftElements.pop()!);
    }

    return { leftElements, rightElements };
  }

  /**
   * 计算点到分割面的有符号距离
   *
   * 正值表示点在右侧（大于分割值），负值表示在左侧。
   *
   * @param point - 查询点
   * @param plane - 分割平面
   * @returns 有符号距离
   */
  signedDistance(point: IVec2Like, plane: SplitPlane): number {
    if (plane.type !== 'axis-aligned' || !plane.axis || plane.value === undefined) {
      return 0;
    }

    const value = plane.axis === 'x' ? point.x : point.y;
    return value - plane.value;
  }

  /**
   * 计算点到分割面的平方距离
   *
   * @param point - 查询点
   * @param plane - 分割平面
   * @returns 平方距离
   */
  distanceSq(point: IVec2Like, plane: SplitPlane): number {
    const d = this.signedDistance(point, plane);
    return d * d;
  }
}
