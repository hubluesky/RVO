import { IVec2Like } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { IElementSemantics } from './IElementSemantics';

/**
 * 线段信息
 */
export interface LineSegment {
  /** 线段起点 */
  readonly start: IVec2Like;
  /** 线段终点 */
  readonly end: IVec2Like;
}

/**
 * 线段语义接口
 *
 * 扩展 IElementSemantics，添加线段特有的方法。
 * 用于将任意具有线段属性的元素类型适配到空间索引。
 *
 * @template TElement - 元素类型
 *
 * @example
 * ```typescript
 * // 简单线段
 * interface Wall {
 *   start: IVec2Like;
 *   end: IVec2Like;
 * }
 * const wallSemantics = new LineSegmentSemantics<Wall>();
 *
 * // RVO 障碍物 (链表结构)
 * class RVOObstacleSemantics implements ILineSegmentSemantics<Obstacle> {
 *   getLineSegment(obstacle: Obstacle) {
 *     return { start: obstacle.point, end: obstacle.next.point };
 *   }
 * }
 * ```
 */
export interface ILineSegmentSemantics<TElement>
  extends IElementSemantics<TElement, AABB2D> {

  /**
   * 获取元素的线段表示
   *
   * @param element - 要提取线段的元素
   * @returns 线段的起点和终点
   */
  getLineSegment(element: TElement): LineSegment;

  /**
   * 获取线段的方向向量 (可选)
   *
   * 如果未实现，可以从 start/end 计算。
   *
   * @param element - 元素
   * @returns 归一化的方向向量
   */
  getDirection?(element: TElement): IVec2Like;

  /**
   * 获取下一个连接的线段元素 (可选)
   *
   * 用于多边形障碍物的链表遍历。
   *
   * @param element - 当前元素
   * @returns 下一个元素，或 null
   */
  getNext?(element: TElement): TElement | null;

  /**
   * 获取上一个连接的线段元素 (可选)
   *
   * 用于多边形障碍物的链表遍历。
   *
   * @param element - 当前元素
   * @returns 上一个元素，或 null
   */
  getPrevious?(element: TElement): TElement | null;

  /**
   * 检查是否是凸顶点 (可选)
   *
   * 用于多边形障碍物的凸性判断。
   *
   * @param element - 元素
   * @returns 如果是凸顶点返回 true
   */
  isConvex?(element: TElement): boolean;

  /**
   * 获取元素的 ID (可选)
   *
   * 用于识别和跟踪元素。
   *
   * @param element - 元素
   * @returns 元素 ID
   */
  getId?(element: TElement): number;

  /**
   * 获取元素的层级 (可选)
   *
   * 用于碰撞层过滤。
   *
   * @param element - 元素
   * @returns 层级值
   */
  getLayer?(element: TElement): number;
}

/**
 * 检查语义是否是线段语义
 *
 * @param semantics - 要检查的语义对象
 * @returns 如果是线段语义返回 true
 */
export function isLineSegmentSemantics<TElement>(
  semantics: IElementSemantics<TElement, AABB2D>
): semantics is ILineSegmentSemantics<TElement> {
  return 'getLineSegment' in semantics &&
    typeof (semantics as ILineSegmentSemantics<TElement>).getLineSegment === 'function';
}
