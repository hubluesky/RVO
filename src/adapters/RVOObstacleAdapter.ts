import { Obstacle } from '../Obstacle';
import { RVOMath } from '../RVOMath';
import { IVec2Like, Vec2 } from '../../packages/core/src/primitives/Vector2';
import { AABB2D } from '../../packages/core/src/primitives/AABB2D';
import {
  ILineSegmentSemantics,
  LineSegment
} from '../../packages/core/src/interfaces/ILineSegmentSemantics';
import { IRVOObstacleIndex } from '../../packages/core/src/interfaces/IRVOObstacleIndex';
import { BinarySpaceTree2D } from '../../packages/2d/src/algorithms/bsptree/BinarySpaceTree2D';
import { LineSplit } from '../../packages/2d/src/algorithms/bsptree/strategies/LineSplit';

// 可重用临时对象 (零 GC)
const __reusableAABB = {
  minX: 0, minY: 0, maxX: 0, maxY: 0
} as AABB2D;

/**
 * RVO 障碍物语义
 *
 * 将 RVO Obstacle 适配到 ILineSegmentSemantics 接口。
 * 障碍物是链表结构，每个节点表示一条边（从 point 到 next.point）。
 */
class RVOObstacleSemantics implements ILineSegmentSemantics<Obstacle> {

  /**
   * 获取障碍物边的包围盒
   */
  getBounds(obstacle: Obstacle): AABB2D {
    const next = obstacle.next;
    const p1 = obstacle.point;
    const p2 = next.point;

    ((__reusableAABB as any).minX) = Math.min(p1.x, p2.x);
    ((__reusableAABB as any).minY) = Math.min(p1.y, p2.y);
    ((__reusableAABB as any).maxX) = Math.max(p1.x, p2.x);
    ((__reusableAABB as any).maxY) = Math.max(p1.y, p2.y);

    return __reusableAABB;
  }

  /**
   * 获取障碍物边的中心点
   */
  getPosition(obstacle: Obstacle): IVec2Like {
    const next = obstacle.next;
    return {
      x: (obstacle.point.x + next.point.x) * 0.5,
      y: (obstacle.point.y + next.point.y) * 0.5
    };
  }

  /**
   * 获取障碍物的线段表示
   */
  getLineSegment(obstacle: Obstacle): LineSegment {
    return {
      start: obstacle.point,
      end: obstacle.next.point
    };
  }

  /**
   * 获取障碍物边的方向
   */
  getDirection(obstacle: Obstacle): IVec2Like {
    return obstacle.direction;
  }

  /**
   * 获取下一个障碍物边
   */
  getNext(obstacle: Obstacle): Obstacle | null {
    return obstacle.next;
  }

  /**
   * 获取上一个障碍物边
   */
  getPrevious(obstacle: Obstacle): Obstacle | null {
    return obstacle.previous;
  }

  /**
   * 检查是否是凸顶点
   */
  isConvex(obstacle: Obstacle): boolean {
    return obstacle.convex;
  }

  /**
   * 获取障碍物 ID
   */
  getId(obstacle: Obstacle): number {
    return obstacle.id;
  }

  /**
   * 获取障碍物层级
   */
  getLayer(obstacle: Obstacle): number {
    return obstacle.layer;
  }

  /**
   * 获取障碍物的半径
   * 障碍物是线段，没有半径
   */
  getRadius(obstacle: Obstacle): number {
    return 0;
  }
}

/**
 * RVO 障碍物空间索引
 *
 * 使用 BinarySpaceTree2D + LineSplit 实现障碍物空间索引。
 *
 * **主要功能：**
 * - 构建障碍物树
 * - 查询障碍物邻居
 * - 可见性查询
 *
 * @example
 * ```typescript
 * const obstacleIndex = new RVOObstacleAdapter();
 *
 * // 构建树
 * obstacleIndex.buildTree(obstacles);
 *
 * // 查询障碍物邻居
 * obstacleIndex.queryObstacleNeighbors(position, rangeSq, (obstacle, distSq) => {
 *   // 处理障碍物
 * });
 *
 * // 可见性查询
 * const visible = obstacleIndex.queryVisibility(p1, p2, radius);
 * ```
 */
export class RVOObstacleAdapter implements IRVOObstacleIndex<Obstacle> {
  private readonly semantics = new RVOObstacleSemantics();
  private tree: BinarySpaceTree2D<Obstacle>;
  private sourceObstacles: Obstacle[] = [];

  constructor() {
    // 创建分割元素工厂
    const elementFactory = (
      original: Obstacle,
      splitPoint: IVec2Like,
      isLeftPart: boolean
    ): Obstacle => {
      return this.createSplitObstacle(original, splitPoint, isLeftPart);
    };

    const strategy = new LineSplit<Obstacle>(this.semantics, elementFactory);

    this.tree = new BinarySpaceTree2D<Obstacle>(
      this.semantics,
      strategy,
      { maxLeafSize: 10 }
    );
  }

  /**
   * 创建分割后的障碍物片段
   *
   * 当障碍物跨越分割平面时，需要创建新的障碍物片段。
   */
  private createSplitObstacle(
    original: Obstacle,
    splitPoint: IVec2Like,
    isLeftPart: boolean
  ): Obstacle {
    const newObstacle = new Obstacle(original.id, original.layer);
    newObstacle.point = new Vec2(splitPoint.x, splitPoint.y);
    newObstacle.previous = original;
    newObstacle.next = original.next;
    newObstacle.convex = true;
    newObstacle.direction = original.direction;

    // 更新链表
    original.next.previous = newObstacle;
    original.next = newObstacle;

    // 添加到源数组
    this.sourceObstacles.push(newObstacle);

    return newObstacle;
  }

  /**
   * 构建障碍物树
   *
   * @param obstacles - 障碍物列表
   */
  buildTree(obstacles: Obstacle[]): void {
    this.sourceObstacles = obstacles;
    this.tree.clear();

    for (const obstacle of obstacles) {
      this.tree.insert(obstacle);
    }

    this.tree.rebuild();
  }

  /**
   * 查询指定位置周围的障碍物邻居
   *
   * @param position - 查询位置
   * @param rangeSq - 搜索范围的平方
   * @param callback - 障碍物邻居回调
   */
  queryObstacleNeighbors(
    position: IVec2Like,
    rangeSq: number,
    callback: (obstacle: Obstacle, distSq: number) => void
  ): void {
    const radius = Math.sqrt(rangeSq);

    // 使用 AABB 查询，因为 querySphere 使用点到中心点的距离，
    // 而我们需要点到线段的距离
    const queryBounds = new AABB2D(
      position.x - radius,
      position.y - radius,
      position.x + radius,
      position.y + radius
    );

    this.tree.queryBounds(
      queryBounds,
      (obstacle) => {
        // 计算点到线段的实际距离
        const distSq = RVOMath.distSqPointLineSegment(
          obstacle.point,
          obstacle.next.point,
          position
        );

        // 只处理在范围内的障碍物
        if (distSq < rangeSq) {
          // 检查位置是否在障碍物右侧 (可以看到障碍物)
          const leftOf = this.leftOf(
            obstacle.point,
            obstacle.next.point,
            position
          );

          if (leftOf < 0) {
            callback(obstacle, distSq);
          }
        }
      }
    );
  }

  /**
   * 可见性查询
   *
   * 检查两点之间是否有障碍物阻挡。
   *
   * @param q1 - 第一个点
   * @param q2 - 第二个点
   * @param radius - 查询半径
   * @returns 如果两点之间没有障碍物阻挡返回 true
   */
  queryVisibility(q1: IVec2Like, q2: IVec2Like, radius: number): boolean {
    return this.tree.queryVisibility(q1, q2, radius);
  }

  /**
   * 获取树的统计信息
   */
  getStats() {
    return this.tree.getStats();
  }

  /**
   * 计算点相对于线的有符号距离
   */
  private leftOf(a: IVec2Like, b: IVec2Like, c: IVec2Like): number {
    return (a.x - c.x) * (b.y - a.y) - (a.y - c.y) * (b.x - a.x);
  }
}
