import { IVec2Like } from '../primitives/Vector2';
import { AABB2D } from '../primitives/AABB2D';
import { ILineSegmentSemantics, LineSegment } from '../interfaces/ILineSegmentSemantics';

/**
 * 通用线段语义实现
 *
 * 用于具有 start/end 属性的线段元素。
 *
 * **适用场景：**
 * - 墙壁/障碍物边
 * - 导航网格边界
 * - 射线/激光路径
 * - 2D 物理碰撞体边
 *
 * @template TElement - 具有 start: IVector2 和 end: IVector2 的元素类型
 *
 * @example
 * ```typescript
 * interface Wall {
 *   start: IVector2;
 *   end: IVector2;
 * }
 *
 * const semantics = new LineSegmentSemantics<Wall>();
 * const index = new BinarySpaceTree2D(semantics, new LineSplit(semantics));
 *
 * // 插入墙壁
 * index.insert({ start: { x: 0, y: 0 }, end: { x: 100, y: 0 } });
 *
 * // 查询可见性
 * const visible = index.queryVisibility(playerPos, targetPos, 0);
 * ```
 */
export class LineSegmentSemantics<TElement extends {
  start: IVec2Like;
  end: IVec2Like;
}> implements ILineSegmentSemantics<TElement> {

  /**
   * 从线段元素提取 AABB 边界
   *
   * @param element - 具有 start 和 end 的元素
   * @returns 包围线段的 AABB
   */
  getBounds(element: TElement): AABB2D {
    return new AABB2D(
      Math.min(element.start.x, element.end.x),
      Math.min(element.start.y, element.end.y),
      Math.max(element.start.x, element.end.x),
      Math.max(element.start.y, element.end.y)
    );
  }

  /**
   * 从线段元素提取位置 (中心点)
   *
   * @param element - 具有 start 和 end 的元素
   * @returns 线段的中心点
   */
  getPosition(element: TElement): IVec2Like {
    return {
      x: (element.start.x + element.end.x) * 0.5,
      y: (element.start.y + element.end.y) * 0.5
    };
  }

  /**
   * 获取线段表示
   *
   * @param element - 元素
   * @returns 线段的起点和终点
   */
  getLineSegment(element: TElement): LineSegment {
    return {
      start: element.start,
      end: element.end
    };
  }

  /**
   * 获取线段的归一化方向向量
   *
   * @param element - 元素
   * @returns 归一化的方向向量
   */
  getDirection(element: TElement): IVec2Like {
    const dx = element.end.x - element.start.x;
    const dy = element.end.y - element.start.y;
    const len = Math.sqrt(dx * dx + dy * dy);

    if (len < 1e-10) {
      return { x: 1, y: 0 };
    }

    return { x: dx / len, y: dy / len };
  }

  /**
   * 获取线段的碰撞半径（线段长度的一半）
   *
   * @param element - 元素
   * @returns 线段的碰撞半径
   */
  getRadius(element: TElement): number {
    const dx = element.end.x - element.start.x;
    const dy = element.end.y - element.start.y;
    return Math.sqrt(dx * dx + dy * dy) * 0.5;
  }
}

/**
 * 可变线段语义
 *
 * 优化版本，使用可变 AABB 避免每次调用 getBounds 时创建新对象。
 *
 * @template TElement - 元素类型
 */
export class MutableLineSegmentSemantics<TElement extends {
  start: IVec2Like;
  end: IVec2Like;
}> implements ILineSegmentSemantics<TElement> {

  // 可重用对象 (零 GC)
  private readonly reusableAABB = {
    minX: 0,
    minY: 0,
    maxX: 0,
    maxY: 0
  } as AABB2D;

  private readonly reusablePosition = { x: 0, y: 0 };

  getBounds(element: TElement): AABB2D {
    (this.reusableAABB as any).minX = Math.min(element.start.x, element.end.x);
    (this.reusableAABB as any).minY = Math.min(element.start.y, element.end.y);
    (this.reusableAABB as any).maxX = Math.max(element.start.x, element.end.x);
    (this.reusableAABB as any).maxY = Math.max(element.start.y, element.end.y);
    return this.reusableAABB;
  }

  getPosition(element: TElement): IVec2Like {
    this.reusablePosition.x = (element.start.x + element.end.x) * 0.5;
    this.reusablePosition.y = (element.start.y + element.end.y) * 0.5;
    return this.reusablePosition;
  }

  getLineSegment(element: TElement): LineSegment {
    return {
      start: element.start,
      end: element.end
    };
  }

  getDirection(element: TElement): IVec2Like {
    const dx = element.end.x - element.start.x;
    const dy = element.end.y - element.start.y;
    const len = Math.sqrt(dx * dx + dy * dy);

    if (len < 1e-10) {
      return { x: 1, y: 0 };
    }

    return { x: dx / len, y: dy / len };
  }

  /**
   * 获取线段的碰撞半径（线段长度的一半）
   *
   * @param element - 元素
   * @returns 线段的碰撞半径
   */
  getRadius(element: TElement): number {
    const dx = element.end.x - element.start.x;
    const dy = element.end.y - element.start.y;
    return Math.sqrt(dx * dx + dy * dy) * 0.5;
  }
}
