/**
 * 通用空间索引框架的综合测试示例
 *
 * 此文件演示：
 * 1. RVO2与新空间索引适配器的集成
 * 2. 任意游戏对象的通用用法
 * 3. 性能基准测试
 * 4. 所有查询类型（球形、k最近邻、边界、射线检测）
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
// 示例1：RVO2集成测试（CircleExample模式）
// ============================================================================

enum Layer {
    Layer1,
    Layer2,
    Layer3,
}

/**
 * 使用新空间索引适配器测试RVO2
 *
 * 此示例与Example.ts中的circleExample相同
 * 但使用新的RVOSpatialIndexAdapter而不是AgentKdTree
 */
function testRVO2Integration(): void {
    console.log("=== Test 1: RVO2 Integration ===");

    const rvo = new Simulator();
    rvo.initLayerMatrix([
        [Layer.Layer1, Layer.Layer2],
        [Layer.Layer1, Layer.Layer2],
        []
    ]);

    // 在圆形中添加85个代理（与circleExample相同）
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

    // 使用新适配器运行模拟步骤
    const steps = 100;
    const deltaTime = 0.1;

    console.time("RVO2 with new spatial index");

    for (let step = 0; step < steps; step++) {
        // 设置首选速度
        rvo.forEachAgent((agentNo) => {
            if (goals[agentNo] == null) return;
            const position = rvo.getAgentPosition(agentNo);
            const goalVector = Vector2.subtract(goals[agentNo], position);
            rvo.setAgentPrefVelocity(agentNo, goalVector);
        });

        // 执行步骤（内部使用RVOSpatialIndexAdapter）
        rvo.doStep(deltaTime);
    }

    console.timeEnd("RVO2 with new spatial index");

    // 获取空间索引统计信息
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
// 示例2：通用游戏引擎用法（QueryNearAgent模式）
// ============================================================================

/**
 * 通用游戏对象 - 完全独立于RVO2
 */
interface GameObject {
    id: string;
    position: IVector2;
    radius: number;
    type: 'enemy' | 'friendly' | 'neutral';
}

/**
 * 使用通用游戏对象测试空间索引
 *
 * 这演示了任何游戏引擎如何使用空间索引
 * 而不依赖RVO2类型。
 */
function testGenericGameEngine(): void {
    console.log("=== Test 2: Generic Game Engine Usage ===");

    // 在网格中创建游戏对象（类似于queryNearAgentExample）
    const gameObjects: GameObject[] = [];
    const scale = 40;
    const distance = 170;
    const count = 5;

    let idCounter = 0;
    for (let i = 0; i < count; i++) {
        for (let j = 0; j < count; j++) {
            // 右侧 - 敌人
            gameObjects.push({
                id: `enemy-${idCounter++}`,
                position: new NewVector2(distance + i * scale, j * scale),
                radius: 8,
                type: 'enemy'
            });

            // 左侧 - 友方
            gameObjects.push({
                id: `friendly-${idCounter++}`,
                position: new NewVector2(-distance - i * scale, j * scale),
                radius: 8,
                type: 'friendly'
            });
        }
    }

    // 使用CircleSemantics创建空间索引
    const semantics = new CircleSemantics<GameObject>();
    const spatialIndex = new KdTree2D(semantics, { maxLeafSize: 10 });

    // 插入所有对象
    console.time("Insert game objects");
    gameObjects.forEach(obj => spatialIndex.insert(obj));
    console.timeEnd("Insert game objects");

    // 重建（KdTree需要）
    console.time("Rebuild spatial index");
    spatialIndex.rebuild();
    console.timeEnd("Rebuild spatial index");

    // === 查询测试1：查找半径内的所有敌人 ===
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

    // === 查询测试2：查找到某点最近的5个对象 ===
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

    // === 查询测试3：计算边界内的对象数量 ===
    const bounds = new AABB2D(-100, -100, 100, 100);
    const count_in_bounds = SpatialQueries2D.countInBounds(spatialIndex, bounds);
    console.log(`\nObjects in bounds (-100,-100) to (100,100): ${count_in_bounds}`);

    // === 查询测试4：射线检测 ===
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
// 示例3：基于点的空间索引（路点/寻路）
// ============================================================================

interface Waypoint {
    name: string;
    position: IVector2;
}

/**
 * 使用点语义测试空间索引
 *
 * 适用于寻路节点、标记等。
 */
function testPointSpatialIndex(): void {
    console.log("=== Test 3: Point-based Spatial Index (Waypoints) ===");

    // 在网格中创建路点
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

    // 使用PointSemantics创建空间索引
    const semantics = new PointSemantics<Waypoint>();
    const spatialIndex = new KdTree2D(semantics);

    console.time("Insert waypoints");
    waypoints.forEach(wp => spatialIndex.insert(wp));
    console.timeEnd("Insert waypoints");

    console.time("Rebuild index");
    spatialIndex.rebuild();
    console.timeEnd("Rebuild index");

    // 查找离玩家位置最近的路点
    const playerPos = new NewVector2(523, 678);
    const nearest = SpatialQueries2D.getNearest(spatialIndex, playerPos);

    if (nearest) {
        console.log(`\nNearest waypoint to player (523, 678):`);
        console.log(`  ${nearest.element.name} at distance ${nearest.distance.toFixed(2)}`);
    }

    // 查找路径路点（离起始位置最近的10个）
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
// 示例4：性能基准测试
// ============================================================================

/**
 * 对空间索引性能进行基准测试
 */
function benchmarkPerformance(): void {
    console.log("=== Test 4: Performance Benchmark ===");

    interface TestParticle {
        position: IVector2;
        radius: number;
        velocity: IVector2;
    }

    // 创建随机粒子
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

    // 基准测试：构建
    console.time("Build index");
    particles.forEach(p => spatialIndex.insert(p));
    spatialIndex.rebuild();
    console.timeEnd("Build index");

    // 基准测试：球形查询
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

    // 基准测试：K最近邻查询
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

    // 基准测试：射线检测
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
// 示例5：动态更新（粒子系统）
// ============================================================================

/**
 * 测试动态更新和基于句柄的管理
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

    // 创建粒子
    for (let i = 0; i < particleCount; i++) {
        particles.push({
            id: i,
            position: new NewVector2(Math.random() * 500, Math.random() * 500),
            radius: 2
        });
    }

    const semantics = new CircleSemantics<Particle>();
    const spatialIndex = new KdTree2D(semantics);

    // 插入粒子
    particles.forEach(p => {
        const handle = spatialIndex.insert(p);
        handles.set(p.id, handle);
    });
    spatialIndex.rebuild();

    console.log(`Initial particle count: ${particleCount}`);

    // 模拟更新（粒子移动）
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
    spatialIndex.rebuild(); // KdTree在更新后需要重建
    console.timeEnd("Update 500 particles");

    // 删除一些粒子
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
// 主测试运行器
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

// 在浏览器中加载时自动运行测试
// runAllTests();
