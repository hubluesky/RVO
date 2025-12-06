# Universal Spatial Index Framework

**Framework-agnostic 2D spatial indexing for TypeScript/JavaScript**

Inspired by Unity Physics and Unreal Engine's spatial hash systems, this library provides high-performance spatial queries for any game engine or framework.

## Features

- ✅ **Zero Dependencies** - Completely framework-independent
- ✅ **Type-Safe** - Full TypeScript support with generics
- ✅ **Multiple Algorithms** - KdTree, QuadTree (coming soon), HashGrid (coming soon)
- ✅ **Unity-Style API** - Familiar API for Unity developers
- ✅ **Element Semantics** - Unreal Engine-inspired pattern for maximum flexibility
- ✅ **High Performance** - Optimized for real-time applications
- ✅ **Rich Query Types** - Sphere, k-NN, bounds, raycast

## Quick Start

### Basic Usage

```typescript
import { KdTree2D, CircleSemantics, SpatialQueries2D } from '@spatial-index/2d';

// Your game object type
interface Enemy {
  position: { x: number; y: number };
  radius: number;
  health: number;
}

// Create spatial index with semantics
const semantics = new CircleSemantics<Enemy>();
const spatialIndex = new KdTree2D(semantics);

// Insert elements
enemies.forEach(enemy => spatialIndex.insert(enemy));
spatialIndex.rebuild(); // Required for KdTree

// Query nearby enemies
const nearby = SpatialQueries2D.overlapSphere(
  spatialIndex,
  playerPosition,
  attackRadius
);

console.log(`Found ${nearby.length} enemies in range!`);
```

### RVO2 Integration

```typescript
import { Simulator } from 'rvo';
import { RVOSpatialIndexAdapter } from './adapters/RVOSpatialIndexAdapter';

// The simulator automatically uses the new spatial index
const simulator = new Simulator();

// Use as normal - the adapter is transparent
simulator.addAgent(layer, position, radius, speed);
simulator.doStep(deltaTime);
```

## Core Concepts

### 1. Element Semantics

The **key abstraction** that makes this framework universal. Semantics define how to extract spatial information from any element type.

```typescript
interface IElementSemantics<TElement, TBounds> {
  getBounds(element: TElement): TBounds;
  getPosition?(element: TElement): IVector2;
  isValid?(element: TElement): boolean;
}
```

**Built-in Semantics:**

- `CircleSemantics<T extends { position, radius }>` - For circular objects
- `PointSemantics<T extends { position }>` - For point data
- `PropertySemantics<T extends { bounds }>` - For objects with pre-computed bounds
- `FunctionSemantics<T, TBounds>` - For custom extraction logic

### 2. Spatial Queries

All spatial indexes implement `ISpatialIndex2D<TElement>`:

```typescript
// Sphere query (Unity: Physics.OverlapSphere)
querySphere(center, radius, callback, filter?): number

// K-nearest neighbors
queryKNearest(point, k, maxDistance, callback, filter?): number

// AABB bounds query
queryBounds(bounds, callback, filter?): number

// Raycast (Unity: Physics.Raycast)
raycast(ray, maxDistance, callback, filter?): number
```

### 3. High-Level API

`SpatialQueries2D` provides Unity-style convenience methods:

```typescript
// Find all elements (allocates array)
const nearby = SpatialQueries2D.overlapSphere(index, center, radius);

// Zero-allocation version
const buffer = new Array(100);
const count = SpatialQueries2D.overlapSphereNonAlloc(
  index, center, radius, buffer
);

// K-nearest with distances
const nearest = SpatialQueries2D.getKNearest(index, point, 5);
nearest.forEach(({ element, distance }) => {
  console.log(`${element.id} at ${distance}`);
});

// Raycast
const hit = SpatialQueries2D.raycastFirst(index, ray, maxDistance);
if (hit) {
  console.log(`Hit ${hit.element.id} at ${hit.distance}`);
}

// Count (zero-allocation)
const count = SpatialQueries2D.countInSphere(index, center, radius);
```

### 4. Filtering

Filter query results using the `IFilter<TElement>` interface:

```typescript
// Predicate filter
const enemyFilter = new PredicateFilter<Agent>(a => a.isEnemy);

// Exclude specific element
const excludeSelf = new ExcludeFilter(myAgent);

// Layer-based filtering (Unity-style)
const layerFilter = new LayerMaskFilter(myLayer, layerMasks);

// Combine filters (AND logic)
const combined = new CompositeFilter([enemyFilter, excludeSelf]);

// Use in queries
index.querySphere(pos, radius, callback, combined);
```

## Examples

### Example 1: Generic Game Objects

```typescript
interface GameObject {
  id: string;
  position: IVector2;
  radius: number;
  type: 'enemy' | 'friendly' | 'neutral';
}

const semantics = new CircleSemantics<GameObject>();
const index = new KdTree2D(semantics);

gameObjects.forEach(obj => index.insert(obj));
index.rebuild();

// Find enemies in radius
const enemyFilter = new PredicateFilter<GameObject>(
  obj => obj.type === 'enemy'
);
const enemies = SpatialQueries2D.overlapSphere(
  index,
  playerPos,
  100,
  { filter: enemyFilter }
);
```

### Example 2: Pathfinding Waypoints

```typescript
interface Waypoint {
  name: string;
  position: IVector2;
}

const semantics = new PointSemantics<Waypoint>();
const index = new KdTree2D(semantics);

waypoints.forEach(wp => index.insert(wp));
index.rebuild();

// Find nearest waypoint
const nearest = SpatialQueries2D.getNearest(index, playerPos);
console.log(`Go to ${nearest.element.name}`);
```

### Example 3: Custom Element Type

```typescript
// Non-standard element structure
interface CustomEntity {
  x: number;
  y: number;
  size: number;
}

// Use FunctionSemantics for flexibility
const semantics = new FunctionSemantics<CustomEntity, AABB2D>(
  (entity) => AABB2D.fromCenterSize(
    new Vector2(entity.x, entity.y),
    new Vector2(entity.size, entity.size)
  ),
  (entity) => new Vector2(entity.x, entity.y)
);

const index = new KdTree2D(semantics);
```

### Example 4: Dynamic Updates

```typescript
// Insert with handle tracking
const handles = new Map<Entity, SpatialHandle>();

entities.forEach(entity => {
  const handle = index.insert(entity);
  handles.set(entity, handle);
});
index.rebuild();

// Update moved entities
movedEntities.forEach(entity => {
  const handle = handles.get(entity)!;
  index.update(handle, entity);
});
index.rebuild(); // KdTree requires rebuild

// Remove deleted entities
deletedEntities.forEach(entity => {
  const handle = handles.get(entity)!;
  index.remove(handle);
  handles.delete(entity);
});
```

## Algorithm Comparison

| Algorithm | Build | Query | Update | Best For |
|-----------|-------|-------|--------|----------|
| **KdTree2D** | O(n log n) | O(log n + k) | Rebuild | Static/semi-static, k-NN queries |
| QuadTree2D* | O(n) | O(log n + k) | O(log n) | Dynamic scenes, spatial partitioning |
| HashGrid2D* | O(n) | O(1 + k) | O(1) | Very dynamic (particles), frequent updates |
| BVH2D* | O(n log n) | O(log n + k) | Rebuild | Raycast-heavy scenes |

_* Coming soon_

## Performance Tips

### KdTree2D

- ✅ **Best for**: Static or semi-static scenes (rebuild infrequently)
- ✅ **Excellent for**: K-nearest neighbor queries
- ❌ **Avoid for**: Elements that move every frame
- 🔧 **Tune**: `maxLeafSize` (default: 10, lower = deeper tree)

### General

- Use **callback-based queries** instead of array-returning methods for better performance
- Use **NonAlloc variants** to avoid garbage collection in hot paths
- Use **filters** to reduce unnecessary callback invocations
- **Rebuild only when needed** - track dirty state for static algorithms

## Architecture

```
packages/
├── core/                    # Framework-agnostic primitives
│   ├── primitives/         # Vector2, AABB2D, Circle2D, Ray2D
│   ├── interfaces/         # IElementSemantics, ISpatialIndex2D, IFilter
│   ├── semantics/          # CircleSemantics, PointSemantics, etc.
│   └── filters/            # PredicateFilter, LayerMaskFilter, etc.
│
└── 2d/                     # 2D spatial algorithms
    ├── algorithms/
    │   └── kdtree/        # KdTree2D implementation
    └── queries/           # SpatialQueries2D (Unity-style API)
```

## Testing

Run the comprehensive test suite:

```bash
npm test
```

Tests include:
- RVO2 integration test
- Generic game engine usage
- Point-based indexing (waypoints)
- Performance benchmarks
- Dynamic updates

See [TestSpatialIndex.ts](../TestSpatialIndex.ts) for detailed examples.

## Design Principles

1. **Zero Dependencies** - Works with any framework or engine
2. **Element Semantics** - Extract spatial info without coupling to element types
3. **Callback Pattern** - Avoid allocations in hot paths
4. **Value Semantics** - Immutable primitives (Vector2, AABB2D) for clarity
5. **Unity-Style API** - Familiar patterns for game developers
6. **Performance First** - Designed for real-time applications

## Roadmap

- [x] KdTree2D
- [ ] QuadTree2D
- [ ] HashGrid2D
- [ ] BVH2D (Bounding Volume Hierarchy)
- [ ] SweepAndPrune2D
- [ ] 3D support (Octree, 3D primitives)
- [ ] WebWorker parallel queries
- [ ] WebAssembly acceleration

## Credits

Inspired by:
- **Unity Physics** - Clean API, callback pattern
- **Unreal Engine** - Element semantics, spatial hash
- **Godot BroadPhase** - Handle-based tracking
- **RVO2** - Original collision avoidance library

## License

MIT License - See LICENSE file for details
