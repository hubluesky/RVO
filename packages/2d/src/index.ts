/**
 * @spatial-index/2d
 *
 * 2D 空间索引算法和查询
 */

// 重新导出 core
export * from '../../core/src/index';

// === 算法 ===
export { KdTree2D, KdTree2DConfig } from './algorithms/kdtree/KdTree2D';
export { BinaryMinHeap } from './algorithms/kdtree/BinaryMinHeap';

// === BSP 树 ===
export {
  BinarySpaceTree2D,
  BinarySpaceTree2DConfig,
  BspTreeNode
} from './algorithms/bsptree/BinarySpaceTree2D';
export { AxisAlignedSplit } from './algorithms/bsptree/strategies/AxisAlignedSplit';
export { LineSplit, LineSplitElementFactory } from './algorithms/bsptree/strategies/LineSplit';

// === 查询 ===
export { SpatialQueries2D, QueryOptions } from './queries/SpatialQueries2D';
