/**
 * @spatial-index/core
 *
 * Core framework-agnostic spatial indexing primitives and interfaces
 */

// === Primitives ===
export { IVector2, Vector2 } from './primitives/Vector2';
export { AABB2D } from './primitives/AABB2D';
export { Circle2D } from './primitives/Circle2D';
export { Ray2D, RaycastHit } from './primitives/Ray2D';

// === Interfaces ===
export { IElementSemantics } from './interfaces/IElementSemantics';
export {
  ISpatialIndex2D,
  SpatialHandle,
  QueryCallback,
  SpatialIndexStats
} from './interfaces/ISpatialIndex';
export { IFilter } from './interfaces/IFilter';

// === Semantics ===
export { CircleSemantics } from './semantics/CircleSemantics';
export { PointSemantics } from './semantics/PointSemantics';
export { PropertySemantics } from './semantics/PropertySemantics';
export { FunctionSemantics } from './semantics/FunctionSemantics';

// === Filters ===
export { PredicateFilter } from './filters/PredicateFilter';
export { ExcludeFilter } from './filters/ExcludeFilter';
export { CompositeFilter, OrCompositeFilter } from './filters/CompositeFilter';
export { LayerMaskFilter } from './filters/LayerMaskFilter';
