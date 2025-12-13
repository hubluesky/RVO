import { IFilter } from '../interfaces/IFilter';

/**
 * 层遮罩过滤器
 *
 * 使用位掩码的 Unity 风格层碰撞过滤
 *
 * 实现类似 Unity 物理层碰撞矩阵的高效基于层的碰撞过滤
 *
 * **工作原理：**
 * - 每个元素都有一个层编号（0-31）
 * - LayerMask 定义哪些层可以与哪些层交互
 * - 使用位运算进行 O(1) 过滤
 *
 * @template TElement - 具有 layer: number 属性的元素类型
 *
 * @example
 * ```typescript
 * // 定义层碰撞矩阵
 * const collisionMatrix = [
 *   [0, 1, 2],  // 层 0 与层 0、1、2 碰撞
 *   [0, 1],     // 层 1 与层 0、1 碰撞
 *   [0, 2]      // 层 2 与层 0、2 碰撞
 * ];
 *
 * const layerMasks = LayerMaskFilter.createLayerMask(collisionMatrix);
 *
 * // 按层过滤查询
 * const filter = new LayerMaskFilter(myAgent.layer, layerMasks);
 * index.querySphere(pos, radius, callback, filter);
 * ```
 */
export class LayerMaskFilter<TElement extends { layer: number }>
  implements IFilter<TElement> {

  /**
   * 创建层遮罩过滤器
   * @param queryLayer - 查询元素的层
   * @param layerMasks - 预计算的层碰撞掩码
   */
  constructor(
    private readonly queryLayer: number,
    private readonly layerMasks: readonly number[]
  ) {}

  /**
   * 测试元素的层是否可以与查询层交互
   * @param element - 要测试的元素
   * @returns 如果层可以交互则返回 true
   */
  test(element: TElement): boolean {
    const mask = this.layerMasks[this.queryLayer];
    return (mask & (1 << element.layer)) !== 0;
  }

  /**
   * 从碰撞矩阵创建层遮罩
   *
   * 将易读的碰撞矩阵转换为高效的位掩码
   *
   * @param collisionMatrix - collisionMatrix[i] = 层 i 可以碰撞的层数组
   * @returns 用于 O(1) 层测试的位掩码数组
   *
   * @example
   * ```typescript
   * // 层 0 与 0、1、2 碰撞
   * // 层 1 与 0、1 碰撞
   * // 层 2 与 0、2 碰撞
   * const matrix = [[0, 1, 2], [0, 1], [0, 2]];
   * const masks = LayerMaskFilter.createLayerMask(matrix);
   * // masks = [0b111, 0b011, 0b101] = [7, 3, 5]
   * ```
   */
  static createLayerMask(collisionMatrix: readonly number[][]): number[] {
    const masks: number[] = [];
    for (let i = 0; i < collisionMatrix.length; i++) {
      let mask = 0;
      for (const layer of collisionMatrix[i]) {
        mask |= 1 << layer;
      }
      masks[i] = mask;
    }
    return masks;
  }

  /**
   * 创建允许所有层交互的层遮罩
   * @param numLayers - 层数
   * @returns 所有层都可以交互的层遮罩数组
   */
  static createAllLayersMask(numLayers: number): number[] {
    const allMask = (1 << numLayers) - 1; // 所有位都设置
    return new Array(numLayers).fill(allMask);
  }

  /**
   * 创建不允许任何层交互的层遮罩
   * @param numLayers - 层数
   * @returns 没有层可以交互的层遮罩数组
   */
  static createNoLayersMask(numLayers: number): number[] {
    return new Array(numLayers).fill(0);
  }
}
