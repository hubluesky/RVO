/**
 * Comprehensive Test Examples for Universal Spatial Index Framework
 *
 * This file demonstrates:
 * 1. RVO2 integration with the new spatial index adapter
 * 2. Generic usage with arbitrary game objects
 * 3. Performance benchmarks
 * 4. All query types (sphere, kNN, bounds, raycast)
 */

import { Simulator } from "./src/Simulator";
import { Vector2 } from "./src/Vector2";
import { RVOSpatialIndexAdapter } from "./src/adapters/RVOSpatialIndexAdapter";
import { KdTree2D } from "./packages/2d/src/algorithms/kdtree/KdTree2D";
import { SpatialQueries2D } from "./packages/2d/src/queries/SpatialQueries2D";
import { CircleSemantics } from "./packages/core/src/semantics/CircleSemantics";
import { PointSemantics } from "./packages/core/src/semantics/PointSemantics";
import { Vector2 as NewVector2, IVector2 } from "./packages/core/src/primitives/Vector2";
import { AABB2D } from "./packages/core/src/primitives/AABB2D";
import { Ray2D } from "./packages/core/src/primitives/Ray2D";
import { PredicateFilter } from "./packages/core/src/filters/PredicateFilter";
import { ExcludeFilter } from "./packages/core/src/filters/ExcludeFilter";

// ============================================================================
// Example 1: RVO2 Integration Test (CircleExample Pattern)
// ============================================================================

enum Layer {
    Layer1,
    Layer2,
    Layer3,
}

/**
 * Tests RVO2 with the new spatial index adapter
 *
 * This example mirrors the circleExample from Example.ts
 * but uses the new RVOSpatialIndexAdapter instead of AgentKdTree
 */
function testRVO2Integration(): void {
    console.log("=== Test 1: RVO2 Integration ===");

    const rvo = new Simulator();
    rvo.initLayerMatrix([
        [Layer.Layer1, Layer.Layer2],
        [Layer.Layer1, Layer.Layer2],
        []
    ]);

    // Add 85 agents in a circle (same as circleExample)
    const agentCount = 85;
    const radius = 5;
    const speed = 50.0;
    const distance = 280;
    const goals: Vector2[] = [];

    for (let i = 0; i < agentCount; ++i) {
        const angle = i * 2 * Math.PI / agentCount;
        const position = new Vector2(
            Math.cos(angle) * distance,
            Math.sin(angle) * distance
        );

        const layer = i % 5 === 0 ? Layer.Layer1 : Layer.Layer2;
        const goalPos = position.clone().multiply(i % 5 === 0 ? 0.5 : -1);

        const agentId = rvo.addAgent(layer, position, radius, speed, 1, 0, 10);
        goals[agentId] = goalPos;
    }

    // Run simulation steps using the new adapter
    const steps = 100;
    const deltaTime = 0.1;

    console.time("RVO2 with new spatial index");

    for (let step = 0; step < steps; step++) {
        // Set preferred velocities
        rvo.forEachAgent((agentNo) => {
            if (goals[agentNo] == null) return;
            const position = rvo.getAgentPosition(agentNo);
            const goalVector = Vector2.subtract(goals[agentNo], position);
            rvo.setAgentPrefVelocity(agentNo, goalVector);
        });

        // Do step (uses RVOSpatialIndexAdapter internally)
        rvo.doStep(deltaTime);
    }

    console.timeEnd("RVO2 with new spatial index");

    // Get spatial index stats
    const stats = (rvo as any).agentSpatialIndex?.getStats();
    if (stats) {
        console.log("Spatial Index Stats:", {
            elements: stats.elementCount,
            nodes: stats.nodeCount,
            depth: stats.maxDepth,
            avgPerLeaf: stats.averageElementsPerLeaf?.toFixed(2)
        });
    }

    console.log(`Simulated ${agentCount} agents for ${steps} steps\n`);
}

// ============================================================================
// Example 2: Generic Game Engine Usage (QueryNearAgent Pattern)
// ============================================================================

/**
 * Generic game object - completely independent of RVO2
 */
interface GameObject {
    id: string;
    position: IVector2;
    radius: number;
    type: 'enemy' | 'friendly' | 'neutral';
}

/**
 * Tests the spatial index with generic game objects
 *
 * This demonstrates how any game engine can use the spatial index
 * without depending on RVO2 types.
 */
function testGenericGameEngine(): void {
    console.log("=== Test 2: Generic Game Engine Usage ===");

    // Create game objects in a grid (similar to queryNearAgentExample)
    const gameObjects: GameObject[] = [];
    const scale = 40;
    const distance = 170;
    const count = 5;

    let idCounter = 0;
    for (let i = 0; i < count; i++) {
        for (let j = 0; j < count; j++) {
            // Right side - enemies
            gameObjects.push({
                id: `enemy-${idCounter++}`,
                position: new NewVector2(distance + i * scale, j * scale),
                radius: 8,
                type: 'enemy'
            });

            // Left side - friendly
            gameObjects.push({
                id: `friendly-${idCounter++}`,
                position: new NewVector2(-distance - i * scale, j * scale),
                radius: 8,
                type: 'friendly'
            });
        }
    }

    // Create spatial index with CircleSemantics
    const semantics = new CircleSemantics<GameObject>();
    const spatialIndex = new KdTree2D(semantics, { maxLeafSize: 10 });

    // Insert all objects
    console.time("Insert game objects");
    gameObjects.forEach(obj => spatialIndex.insert(obj));
    console.timeEnd("Insert game objects");

    // Rebuild (required for KdTree)
    console.time("Rebuild spatial index");
    spatialIndex.rebuild();
    console.timeEnd("Rebuild spatial index");

    // === Query Test 1: Find all enemies in radius ===
    const queryCenter = new NewVector2(0, 0);
    const queryRadius = 80;

    console.log(`\nQuerying all objects within radius ${queryRadius} of origin:`);
    const enemyFilter = new PredicateFilter<GameObject>(obj => obj.type === 'enemy');

    const nearbyEnemies = SpatialQueries2D.overlapSphere(
        spatialIndex,
        queryCenter,
        queryRadius,
        { filter: enemyFilter }
    );

    console.log(`Found ${nearbyEnemies.length} enemies:`);
    nearbyEnemies.slice(0, 5).forEach(obj => {
        const dist = NewVector2.distance(queryCenter, obj.position);
        console.log(`  - ${obj.id} at distance ${dist.toFixed(2)}`);
    });

    // === Query Test 2: Find 5 nearest objects to a point ===
    const searchPoint = new NewVector2(20, 130);
    const k = 5;

    console.log(`\nFinding ${k} nearest objects to (20, 130):`);
    const nearest = SpatialQueries2D.getKNearest(
        spatialIndex,
        searchPoint,
        k,
        { maxDistance: 100 }
    );

    nearest.forEach(({ element, distance }) => {
        console.log(`  - ${element.id} (${element.type}) at distance ${distance.toFixed(2)}`);
    });

    // === Query Test 3: Count objects in bounds ===
    const bounds = new AABB2D(-100, -100, 100, 100);
    const count_in_bounds = SpatialQueries2D.countInBounds(spatialIndex, bounds);
    console.log(`\nObjects in bounds (-100,-100) to (100,100): ${count_in_bounds}`);

    // === Query Test 4: Raycast ===
    const ray = new Ray2D(
        new NewVector2(-200, 0),
        new NewVector2(1, 0)
    );
    const hit = SpatialQueries2D.raycastFirst(spatialIndex, ray, 400);

    if (hit) {
        console.log(`\nRaycast hit: ${hit.element.id} at distance ${hit.distance.toFixed(2)}`);
    } else {
        console.log("\nRaycast: No hits");
    }

    console.log("\nSpatial Index Stats:", spatialIndex.getStats());
    console.log();
}

// ============================================================================
// Example 3: Point-based Spatial Index (Waypoints/Pathfinding)
// ============================================================================

interface Waypoint {
    name: string;
    position: IVector2;
}

/**
 * Tests spatial index with point semantics
 *
 * Useful for pathfinding nodes, markers, etc.
 */
function testPointSpatialIndex(): void {
    console.log("=== Test 3: Point-based Spatial Index (Waypoints) ===");

    // Create waypoints in a grid
    const waypoints: Waypoint[] = [];
    const gridSize = 20;
    const spacing = 50;

    for (let i = 0; i < gridSize; i++) {
        for (let j = 0; j < gridSize; j++) {
            waypoints.push({
                name: `waypoint-${i}-${j}`,
                position: new NewVector2(i * spacing, j * spacing)
            });
        }
    }

    // Create spatial index with PointSemantics
    const semantics = new PointSemantics<Waypoint>();
    const spatialIndex = new KdTree2D(semantics);

    console.time("Insert waypoints");
    waypoints.forEach(wp => spatialIndex.insert(wp));
    console.timeEnd("Insert waypoints");

    console.time("Rebuild index");
    spatialIndex.rebuild();
    console.timeEnd("Rebuild index");

    // Find nearest waypoint to player position
    const playerPos = new NewVector2(523, 678);
    const nearest = SpatialQueries2D.getNearest(spatialIndex, playerPos);

    if (nearest) {
        console.log(`\nNearest waypoint to player (523, 678):`);
        console.log(`  ${nearest.element.name} at distance ${nearest.distance.toFixed(2)}`);
    }

    // Find path waypoints (10 nearest to start position)
    const startPos = new NewVector2(0, 0);
    const pathWaypoints = SpatialQueries2D.getKNearest(
        spatialIndex,
        startPos,
        10,
        { maxDistance: 200 }
    );

    console.log(`\n10 nearest waypoints to origin for pathfinding:`);
    pathWaypoints.forEach(({ element, distance }) => {
        console.log(`  ${element.name} - distance: ${distance.toFixed(2)}`);
    });

    console.log("\nStats:", {
        totalWaypoints: waypoints.length,
        ...spatialIndex.getStats()
    });
    console.log();
}

// ============================================================================
// Example 4: Performance Benchmark
// ============================================================================

/**
 * Benchmarks the spatial index performance
 */
function benchmarkPerformance(): void {
    console.log("=== Test 4: Performance Benchmark ===");

    interface TestParticle {
        position: IVector2;
        radius: number;
        velocity: IVector2;
    }

    // Create random particles
    const particleCount = 10000;
    const particles: TestParticle[] = [];
    const worldSize = 1000;

    for (let i = 0; i < particleCount; i++) {
        particles.push({
            position: new NewVector2(
                Math.random() * worldSize,
                Math.random() * worldSize
            ),
            radius: 2 + Math.random() * 3,
            velocity: new NewVector2(
                (Math.random() - 0.5) * 10,
                (Math.random() - 0.5) * 10
            )
        });
    }

    const semantics = new CircleSemantics<TestParticle>();
    const spatialIndex = new KdTree2D(semantics, { maxLeafSize: 20 });

    // Benchmark: Build
    console.time("Build index");
    particles.forEach(p => spatialIndex.insert(p));
    spatialIndex.rebuild();
    console.timeEnd("Build index");

    // Benchmark: Sphere queries
    const queryCount = 1000;
    const queryRadius = 50;
    let totalFound = 0;

    console.time(`${queryCount} sphere queries`);
    for (let i = 0; i < queryCount; i++) {
        const queryPos = new NewVector2(
            Math.random() * worldSize,
            Math.random() * worldSize
        );

        const found = SpatialQueries2D.countInSphere(
            spatialIndex,
            queryPos,
            queryRadius
        );
        totalFound += found;
    }
    console.timeEnd(`${queryCount} sphere queries`);
    console.log(`Average results per query: ${(totalFound / queryCount).toFixed(2)}`);

    // Benchmark: K-nearest queries
    const knnCount = 1000;
    const k = 10;
    totalFound = 0;

    console.time(`${knnCount} k-NN queries (k=${k})`);
    for (let i = 0; i < knnCount; i++) {
        const queryPos = new NewVector2(
            Math.random() * worldSize,
            Math.random() * worldSize
        );

        const nearest = SpatialQueries2D.getKNearest(
            spatialIndex,
            queryPos,
            k,
            { maxDistance: 100 }
        );
        totalFound += nearest.length;
    }
    console.timeEnd(`${knnCount} k-NN queries (k=${k})`);
    console.log(`Average neighbors found: ${(totalFound / knnCount).toFixed(2)}`);

    // Benchmark: Raycast
    const raycastCount = 1000;
    let hitCount = 0;

    console.time(`${raycastCount} raycasts`);
    for (let i = 0; i < raycastCount; i++) {
        const origin = new NewVector2(
            Math.random() * worldSize,
            Math.random() * worldSize
        );
        const direction = new NewVector2(
            Math.random() - 0.5,
            Math.random() - 0.5
        ).normalize();
        const ray = new Ray2D(origin, direction);

        const hit = SpatialQueries2D.raycastFirst(spatialIndex, ray, 200);
        if (hit) hitCount++;
    }
    console.timeEnd(`${raycastCount} raycasts`);
    console.log(`Hit rate: ${(hitCount / raycastCount * 100).toFixed(1)}%`);

    console.log("\nSpatial Index Stats:", spatialIndex.getStats());
    console.log();
}

// ============================================================================
// Example 5: Dynamic Updates (Particle System)
// ============================================================================

/**
 * Tests dynamic updates and handle-based management
 */
function testDynamicUpdates(): void {
    console.log("=== Test 5: Dynamic Updates ===");

    interface Particle {
        id: number;
        position: NewVector2;
        radius: number;
    }

    const particleCount = 1000;
    const particles: Particle[] = [];
    const handles = new Map<number, number>();

    // Create particles
    for (let i = 0; i < particleCount; i++) {
        particles.push({
            id: i,
            position: new NewVector2(Math.random() * 500, Math.random() * 500),
            radius: 2
        });
    }

    const semantics = new CircleSemantics<Particle>();
    const spatialIndex = new KdTree2D(semantics);

    // Insert particles
    particles.forEach(p => {
        const handle = spatialIndex.insert(p);
        handles.set(p.id, handle);
    });
    spatialIndex.rebuild();

    console.log(`Initial particle count: ${particleCount}`);

    // Simulate updates (particles move)
    console.time("Update 500 particles");
    for (let i = 0; i < 500; i++) {
        const particle = particles[i];
        particle.position = particle.position.add(new NewVector2(
            (Math.random() - 0.5) * 10,
            (Math.random() - 0.5) * 10
        ));

        const handle = handles.get(particle.id)!;
        spatialIndex.update(handle, particle);
    }
    spatialIndex.rebuild(); // KdTree requires rebuild after updates
    console.timeEnd("Update 500 particles");

    // Remove some particles
    console.time("Remove 200 particles");
    for (let i = 0; i < 200; i++) {
        const particle = particles[i];
        const handle = handles.get(particle.id)!;
        spatialIndex.remove(handle);
        handles.delete(particle.id);
    }
    console.timeEnd("Remove 200 particles");

    console.log(`Final particle count: ${spatialIndex.getStats().elementCount}`);
    console.log();
}

// ============================================================================
// Main Test Runner
// ============================================================================

export function runAllTests(): void {
    console.log("╔════════════════════════════════════════════════════════════╗");
    console.log("║   Universal Spatial Index Framework - Test Suite          ║");
    console.log("╚════════════════════════════════════════════════════════════╝\n");

    try {
        testRVO2Integration();
        testGenericGameEngine();
        testPointSpatialIndex();
        benchmarkPerformance();
        testDynamicUpdates();

        console.log("╔════════════════════════════════════════════════════════════╗");
        console.log("║   All Tests Completed Successfully! ✓                     ║");
        console.log("╚════════════════════════════════════════════════════════════╝");
    } catch (error) {
        console.error("\n❌ Test failed with error:");
        console.error(error);
    }
}

// Auto-run tests when loaded in browser
// runAllTests();
