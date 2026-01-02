import { IVec2Like } from '../../packages/core/src/primitives/Vector2';
import { AABB2D } from '../../packages/core/src/primitives/AABB2D';
import { IElementSemantics } from '../../packages/core/src/interfaces/IElementSemantics';

/**
 * Agent2 接口（用于 ShapeSemantics）
 * 避免循环依赖
 */
export interface IAgent2Semantics {
  readonly position: IVec2Like;
  readonly shape: {
    getAABB(position: IVec2Like, rotation: number): AABB2D;
    getBoundingRadius(): number;
  };
  rotation: number;
  isFreeze: boolean;
}

/**
 * 多形状语义
 *
 * 支持 Circle、OBB、Capsule2D 等多种形状的空间索引语义。
 * 替代仅支持圆形的 CircleSemantics。
 *
 * 性能优化：
 * - 直接委托给形状的方法
 * - 无额外计算开销
 *
 * 注意：AABB2D 是不可变类型，每次调用 getBounds 都返回新实例。
 * 对于极致性能场景，可考虑使用 AABB 缓存或 SOA 布局。
 */
export class ShapeSemantics<T extends IAgent2Semantics> implements IElementSemantics<T, AABB2D> {

  /**
   * 从 Agent 提取 AABB 边界
   */
  getBounds(agent: T): AABB2D {
    return agent.shape.getAABB(agent.position, agent.rotation);
  }

  /**
   * 从 Agent 提取位置
   */
  getPosition(agent: T): IVec2Like {
    return agent.position;
  }

  /**
   * 从 Agent 提取包围半径
   */
  getRadius(agent: T): number {
    return agent.shape.getBoundingRadius();
  }

  /**
   * 检查 Agent 是否有效
   */
  isValid(agent: T): boolean {
    return !agent.isFreeze;
  }
}
