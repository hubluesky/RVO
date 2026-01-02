// Core RVO
export * from "./Simulator";
export * from "./Agent";
export * from "./Obstacle";
export * from "./RVOMath";
export * from "./adapters/RVOObstacleAdapter";

// Shapes
export * from "./shapes/index";
export * from "./adapters/ShapeSemantics";

// Algorithms
export { VOComputer } from "./algorithms/vo/VOComputer";
export { ShapeCollisionMatrix } from "./algorithms/collision/ShapeCollisionMatrix";
export { ShapeUtils, MTVResult } from "./algorithms/ShapeUtils";

// Re-export interfaces
export { ISpatialIndex2D, SpatialHandle, QueryCallback, SpatialIndexStats } from "../packages/core/src/interfaces/ISpatialIndex";
export { IRVOObstacleIndex } from "../packages/core/src/interfaces/IRVOObstacleIndex";
export { IVisibilityIndex } from "../packages/core/src/interfaces/IVisibilityIndex";
export { IElementSemantics } from "../packages/core/src/interfaces/IElementSemantics";
export { IFilter } from "../packages/core/src/interfaces/IFilter";

// Re-export primitives
export { Vec2, IVec2Like, Vector2, IVector2, v2, EPSILON } from "../packages/core/src/primitives/Vector2";
export { AABB2D } from "../packages/core/src/primitives/AABB2D";

// Re-export semantics
export { CircleSemantics } from "../packages/core/src/semantics/CircleSemantics";

// Re-export spatial index implementations
export { HashGrid2D, HashGrid2DConfig } from "../packages/2d/src/algorithms/hashgrid/HashGrid2D";
export { HashGrid2DOptimized, HashGrid2DOptimizedConfig } from "../packages/2d/src/algorithms/hashgrid/HashGrid2DOptimized";
export { HashGrid2DFast, HashGrid2DFastConfig } from "../packages/2d/src/algorithms/hashgrid/HashGrid2DFast";
export { HashGrid2DUltra, HashGrid2DUltraConfig } from "../packages/2d/src/algorithms/hashgrid/HashGrid2DUltra";
export { HashGrid2DPro, HashGrid2DProConfig } from "../packages/2d/src/algorithms/hashgrid/HashGrid2DPro";
export { KdTree2D, KdTree2DConfig } from "../packages/2d/src/algorithms/kdtree/KdTree2D";
export { BinarySpaceTree2D } from "../packages/2d/src/algorithms/bsptree/BinarySpaceTree2D";
export { AxisAlignedSplit } from "../packages/2d/src/algorithms/bsptree/strategies/AxisAlignedSplit";

// Re-export flow field pathfinding
export { FlowFieldMap } from "./flowfield/FlowFieldMap";
export { FlowFieldVelocity } from "./flowfield/FlowFieldVelocity";
