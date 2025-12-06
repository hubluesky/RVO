/**
 * @spatial-index/2d
 *
 * 2D spatial indexing algorithms and queries
 */

// Re-export core
export * from '../../core/src/index';

// === Algorithms ===
export { KdTree2D, KdTree2DConfig } from './algorithms/kdtree/KdTree2D';
export { BinaryMinHeap } from './algorithms/kdtree/BinaryMinHeap';

// === Queries ===
export { SpatialQueries2D, QueryOptions } from './queries/SpatialQueries2D';
