/**
 * @spatial-index/core
 *
 * 核心框架无关的空间索引基础类型和接口
 */

// === 基础类型 ===
export { IVector2, Vector2 } from './primitives/Vector2';
export { AABB2D } from './primitives/AABB2D';
export { Circle2D } from './primitives/Circle2D';
export { Ray2D, RaycastHit } from './primitives/Ray2D';

// === 接口 ===
export { IElementSemantics } from './interfaces/IElementSemantics';
export {
  ISpatialIndex2D,
  SpatialHandle,
  QueryCallback,
  SpatialIndexStats
} from './interfaces/ISpatialIndex';
export { IFilter } from './interfaces/IFilter';
export {
  ISplitStrategy,
  SplitPlane,
  SplitClassification,
  SplitResult
} from './interfaces/ISplitStrategy';
export { IVisibilityIndex, isVisibilityIndex } from './interfaces/IVisibilityIndex';
export {
  ILineSegmentSemantics,
  LineSegment,
  isLineSegmentSemantics
} from './interfaces/ILineSegmentSemantics';

// === 语义 ===
export { CircleSemantics } from './semantics/CircleSemantics';
export { PointSemantics } from './semantics/PointSemantics';
export { PropertySemantics } from './semantics/PropertySemantics';
export { FunctionSemantics } from './semantics/FunctionSemantics';
export {
  LineSegmentSemantics,
  MutableLineSegmentSemantics
} from './semantics/LineSegmentSemantics';

// === 过滤器 ===
export { PredicateFilter } from './filters/PredicateFilter';
export { ExcludeFilter } from './filters/ExcludeFilter';
export { CompositeFilter, OrCompositeFilter } from './filters/CompositeFilter';
export { LayerMaskFilter } from './filters/LayerMaskFilter';
