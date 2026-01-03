import { IVec2Like, Vec2 } from '../../../../../core/src/primitives/Vector2';
import { AABB2D } from '../../../../../core/src/primitives/AABB2D';
import {
  ISplitStrategy,
  SplitPlane,
  SplitClassification,
  SplitResult
} from '../../../../../core/src/interfaces/ISplitStrategy';
import { ILineSegmentSemantics } from '../../../../../core/src/interfaces/ILineSegmentSemantics';


/**
 * 线段元素分割工厂
 *
 * 当线段跨越分割面时，用于创建新的分割后的线段元素。
 *
 * @template TElement - 元素类型
 */
export type LineSplitElementFactory<TElement> = (
  /** 原始元素 */
  original: TElement,
  /** 分割点 */
  splitPoint: IVec2Like,
  /** 是否是左侧部分 */
  isLeftPart: boolean
) => TElement;

/**
 * 线段分割策略
 *
 * 实现 BSP-Tree (Binary Space Partitioning) 的分割逻辑：
 * - 选择一条线段作为分割平面
 * - 使用 leftOf 判断元素位置
 * - 跨越分割面的元素会被分割成两部分
 *
 * 这是从 RVO2 的 ObstacleKdTree 迁移过来的核心算法。
 *
 * **适用场景：**
 * - 墙壁/障碍物索引
 * - 可见性查询
 * - 射线检测
 * - 2D 物理碰撞
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * const semantics = new LineSegmentSemantics<Wall>();
 * const strategy = new LineSplit(semantics, (wall, splitPoint, isLeft) => {
 *   return { ...wall, start: isLeft ? wall.start : splitPoint, end: isLeft ? splitPoint : wall.end };
 * });
 * const tree = new BinarySpaceTree2D(semantics, strategy);
 * ```
 */
export class LineSplit<TElement>
  implements ISplitStrategy<TElement, AABB2D> {

  private static readonly EPSILON = 1e-5;

  /**
   * 创建线段分割策略
   *
   * @param semantics - 线段语义，用于获取线段信息
   * @param elementFactory - 可选的元素工厂，用于分割跨越分割面的元素
   */
  constructor(
    private readonly semantics: ILineSegmentSemantics<TElement>,
    private readonly elementFactory?: LineSplitElementFactory<TElement>
  ) { }

  /**
   * 选择最优分割平面
   *
   * 策略：遍历所有线段，选择使左右子树最平衡的线段作为分割平面。
   *
   * @param elements - 要分割的元素
   * @param bounds - 当前节点的边界 (未使用)
   * @param depth - 当前深度 (未使用)
   * @returns 分割平面，或 null 如果无法分割
   */
  selectSplitPlane(
    elements: readonly TElement[],
    bounds: AABB2D,
    depth: number
  ): SplitPlane | null {
    if (elements.length === 0) {
      return null;
    }

    // 选择最优分割线段 (最小化不平衡)
    let optimalIndex = 0;
    let minLeft = elements.length;
    let minRight = elements.length;

    for (let i = 0; i < elements.length; i++) {
      let leftSize = 0;
      let rightSize = 0;

      const segI = this.semantics.getLineSegment(elements[i]);

      for (let j = 0; j < elements.length; j++) {
        if (i === j) continue;

        const segJ = this.semantics.getLineSegment(elements[j]);

        const j1LeftOfI = this.leftOf(segI.start, segI.end, segJ.start);
        const j2LeftOfI = this.leftOf(segI.start, segI.end, segJ.end);

        if (j1LeftOfI >= -LineSplit.EPSILON && j2LeftOfI >= -LineSplit.EPSILON) {
          leftSize++;
        } else if (j1LeftOfI <= LineSplit.EPSILON && j2LeftOfI <= LineSplit.EPSILON) {
          rightSize++;
        } else {
          // 跨越分割面
          leftSize++;
          rightSize++;
        }

        // 提前终止 (如果已经比当前最优更差)
        if (this.comparePair(leftSize, rightSize, minLeft, minRight) >= 0) {
          break;
        }
      }

      // 更新最优
      if (this.comparePair(leftSize, rightSize, minLeft, minRight) < 0) {
        minLeft = leftSize;
        minRight = rightSize;
        optimalIndex = i;
      }
    }

    const seg = this.semantics.getLineSegment(elements[optimalIndex]);

    return {
      type: 'line',
      lineStart: { x: seg.start.x, y: seg.start.y },
      lineEnd: { x: seg.end.x, y: seg.end.y },
      elementIndex: optimalIndex
    };
  }

  /**
   * 判断元素相对于分割面的位置
   *
   * @param element - 要分类的元素
   * @param plane - 分割平面
   * @returns 分类结果
   */
  classify(element: TElement, plane: SplitPlane): SplitClassification {
    if (plane.type !== 'line' || !plane.lineStart || !plane.lineEnd) {
      return SplitClassification.SPANNING;
    }

    const seg = this.semantics.getLineSegment(element);

    const startLeftOf = this.leftOf(plane.lineStart, plane.lineEnd, seg.start);
    const endLeftOf = this.leftOf(plane.lineStart, plane.lineEnd, seg.end);

    if (startLeftOf >= -LineSplit.EPSILON && endLeftOf >= -LineSplit.EPSILON) {
      return SplitClassification.LEFT;
    }

    if (startLeftOf <= LineSplit.EPSILON && endLeftOf <= LineSplit.EPSILON) {
      return SplitClassification.RIGHT;
    }

    return SplitClassification.SPANNING;
  }

  /**
   * 执行分割操作
   *
   * 将元素分类到左右子树。跨越分割面的元素会被分割成两部分。
   *
   * @param elements - 要分割的元素
   * @param plane - 分割平面
   * @returns 分割结果
   */
  split(
    elements: readonly TElement[],
    plane: SplitPlane
  ): SplitResult<TElement> {
    if (plane.type !== 'line' || !plane.lineStart || !plane.lineEnd) {
      return { leftElements: [...elements], rightElements: [] };
    }

    const leftElements: TElement[] = [];
    const rightElements: TElement[] = [];
    const newElements: TElement[] = [];

    for (let i = 0; i < elements.length; i++) {
      // 跳过作为分割平面的元素
      if (plane.elementIndex !== undefined && i === plane.elementIndex) {
        continue;
      }

      const element = elements[i];
      const classification = this.classify(element, plane);

      if (classification === SplitClassification.LEFT) {
        leftElements.push(element);
      } else if (classification === SplitClassification.RIGHT) {
        rightElements.push(element);
      } else {
        // 跨越分割面 - 需要分割元素
        if (this.elementFactory) {
          const seg = this.semantics.getLineSegment(element);
          const startLeftOf = this.leftOf(plane.lineStart, plane.lineEnd, seg.start);

          // 计算交点
          const splitPoint = this.computeIntersection(
            plane.lineStart, plane.lineEnd,
            seg.start, seg.end
          );

          // 创建分割后的元素
          const leftPart = this.elementFactory(element, splitPoint, true);
          const rightPart = this.elementFactory(element, splitPoint, false);

          if (startLeftOf > 0) {
            // 起点在左侧
            leftElements.push(leftPart);
            rightElements.push(rightPart);
          } else {
            // 起点在右侧
            rightElements.push(leftPart);
            leftElements.push(rightPart);
          }

          newElements.push(leftPart, rightPart);
        } else {
          // 如果没有工厂函数，将元素放入两侧
          leftElements.push(element);
          rightElements.push(element);
        }
      }
    }

    return { leftElements, rightElements, newElements };
  }

  /**
   * 计算点到分割面的有符号距离
   *
   * 正值表示点在左侧，负值表示在右侧。
   *
   * @param point - 查询点
   * @param plane - 分割平面
   * @returns 有符号距离
   */
  signedDistance(point: IVec2Like, plane: SplitPlane): number {
    if (plane.type !== 'line' || !plane.lineStart || !plane.lineEnd) {
      return 0;
    }

    return this.leftOf(plane.lineStart, plane.lineEnd, point);
  }

  /**
   * 计算点到分割面的平方距离
   *
   * @param point - 查询点
   * @param plane - 分割平面
   * @returns 平方距离
   */
  distanceSq(point: IVec2Like, plane: SplitPlane): number {
    if (plane.type !== 'line' || !plane.lineStart || !plane.lineEnd) {
      return 0;
    }

    const leftOf = this.leftOf(plane.lineStart, plane.lineEnd, point);
    const dx = plane.lineEnd.x - plane.lineStart.x;
    const dy = plane.lineEnd.y - plane.lineStart.y;
    const lengthSq = dx * dx + dy * dy;

    if (lengthSq < LineSplit.EPSILON) {
      return leftOf * leftOf;
    }

    return (leftOf * leftOf) / lengthSq;
  }

  /**
   * 计算点相对于线的有符号距离 (leftOf)
   *
   * 正值表示点在线的左侧，负值表示在右侧。
   *
   * @param a - 线的起点
   * @param b - 线的终点
   * @param c - 要检测的点
   * @returns 有符号距离 (叉积值)
   */
  private leftOf(a: IVec2Like, b: IVec2Like, c: IVec2Like): number {
    return (a.x - c.x) * (b.y - a.y) - (a.y - c.y) * (b.x - a.x);
  }

  /**
   * 计算两条线段的交点
   *
   * @param a1 - 第一条线段起点
   * @param a2 - 第一条线段终点
   * @param b1 - 第二条线段起点
   * @param b2 - 第二条线段终点
   * @returns 交点
   */
  private computeIntersection(
    a1: IVec2Like, a2: IVec2Like,
    b1: IVec2Like, b2: IVec2Like
  ): IVec2Like {
    // a2 - a1
    const a2sa1x = a2.x - a1.x;
    const a2sa1y = a2.y - a1.y;
    // b1 - b2
    const b1sb2x = b1.x - b2.x;
    const b1sb2y = b1.y - b2.y;
    // b1 - a1
    const b1sa1x = b1.x - a1.x;
    const b1sa1y = b1.y - a1.y;

    // cross(a2sa1, b1sa1) / cross(a2sa1, b1sb2)
    const t = (a2sa1x * b1sa1y - a2sa1y * b1sa1x) /
              (a2sa1x * b1sb2y - a2sa1y * b1sb2x);

    return new Vec2(
      b1.x + t * (b2.x - b1.x),
      b1.y + t * (b2.y - b1.y)
    );
  }

  /**
   * 比较两个 (max, min) 对
   *
   * 用于选择最优分割平面。
   *
   * @returns 负数表示第一对更优，正数表示第二对更优，0 表示相等
   */
  private comparePair(
    left1: number, right1: number,
    left2: number, right2: number
  ): number {
    const max1 = Math.max(left1, right1);
    const min1 = Math.min(left1, right1);
    const max2 = Math.max(left2, right2);
    const min2 = Math.min(left2, right2);

    if (max1 < max2) return -1;
    if (max1 > max2) return 1;
    if (min1 < min2) return -1;
    if (min1 > min2) return 1;
    return 0;
  }
}
