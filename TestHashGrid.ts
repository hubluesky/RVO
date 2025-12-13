/**
 * HashGrid2D 功能测试
 *
 * 测试内容：
 * 1. HashGrid vs KdTree 性能对比
 * 2. RVO2 使用 HashGrid 的集成测试
 * 3. 技能检测查询测试（圆形、扇形、矩形、射线）
 */

import { Simulator } from "./src/Simulator";
import { Vector2 } from "./src/Vector2";
import { HashGrid2D } from "./packages/2d/src/algorithms/hashgrid/HashGrid2D";
import { KdTree2D } from "./packages/2d/src/algorithms/kdtree/KdTree2D";
import { CircleSemantics } from "./packages/core/src/semantics/CircleSemantics";
import { Vector2 as NewVector2, IVector2 } from "./packages/core/src/primitives/Vector2";

// ============================================================================
// 测试1：HashGrid vs KdTree 性能对比
// ============================================================================

interface TestParticle {
    id: number;
    position: IVector2;
    radius: number;
}

function benchmarkHashGridVsKdTree(): void {
    console.log("=== 测试1: HashGrid vs KdTree 性能对比 ===\n");

    const particleCount = 5000;
    const particles: TestParticle[] = [];
    const worldSize = 1000;

    // 创建随机粒子
    for (let i = 0; i < particleCount; i++) {
        particles.push({
            id: i,
            position: new NewVector2(
                Math.random() * worldSize,
                Math.random() * worldSize
            ),
            radius: 2 + Math.random() * 3
        });
    }

    const semantics = new CircleSemantics<TestParticle>();

    // === HashGrid 测试 ===
    console.log("--- HashGrid ---");
    const hashGrid = new HashGrid2D(semantics, { cellSize: 20 });

    console.time("HashGrid: 插入");
    particles.forEach(p => hashGrid.insert(p));
    console.timeEnd("HashGrid: 插入");

    // 模拟100帧更新
    console.time("HashGrid: 100帧更新");
    for (let frame = 0; frame < 100; frame++) {
        // 每帧更新所有粒子位置
        particles.forEach((p, i) => {
            p.position = new NewVector2(
                p.position.x + (Math.random() - 0.5) * 2,
                p.position.y + (Math.random() - 0.5) * 2
            );
            hashGrid.update(i + 1, p); // handle从1开始
        });
    }
    console.timeEnd("HashGrid: 100帧更新");

    // 查询测试
    let totalFound = 0;
    console.time("HashGrid: 1000次圆形查询");
    for (let i = 0; i < 1000; i++) {
        const center = new NewVector2(Math.random() * worldSize, Math.random() * worldSize);
        hashGrid.querySphere(center, 50, () => { totalFound++; });
    }
    console.timeEnd("HashGrid: 1000次圆形查询");
    console.log(`平均每次查询找到: ${(totalFound / 1000).toFixed(1)} 个粒子`);

    console.log(`HashGrid Stats:`, hashGrid.getStats());

    // === KdTree 测试 ===
    console.log("\n--- KdTree ---");
    const kdTree = new KdTree2D(semantics, { maxLeafSize: 10 });

    console.time("KdTree: 插入+重建");
    particles.forEach(p => kdTree.insert(p));
    kdTree.rebuild();
    console.timeEnd("KdTree: 插入+重建");

    // 模拟100帧更新（每帧需要完全重建）
    console.time("KdTree: 100帧更新(完全重建)");
    for (let frame = 0; frame < 100; frame++) {
        kdTree.clear();
        particles.forEach((p, i) => {
            p.position = new NewVector2(
                p.position.x + (Math.random() - 0.5) * 2,
                p.position.y + (Math.random() - 0.5) * 2
            );
            kdTree.insert(p);
        });
        kdTree.rebuild();
    }
    console.timeEnd("KdTree: 100帧更新(完全重建)");

    // 查询测试
    totalFound = 0;
    console.time("KdTree: 1000次圆形查询");
    for (let i = 0; i < 1000; i++) {
        const center = new NewVector2(Math.random() * worldSize, Math.random() * worldSize);
        kdTree.querySphere(center, 50, () => { totalFound++; });
    }
    console.timeEnd("KdTree: 1000次圆形查询");
    console.log(`平均每次查询找到: ${(totalFound / 1000).toFixed(1)} 个粒子`);

    console.log(`KdTree Stats:`, kdTree.getStats());
    console.log();
}

// ============================================================================
// 测试2：RVO2 使用 HashGrid 集成测试
// ============================================================================

enum Layer {
    Layer1,
    Layer2,
    Layer3,
}

function testRVO2WithHashGrid(): void {
    console.log("=== 测试2: RVO2 使用 HashGrid ===\n");

    // 使用 HashGrid（默认）
    const rvoHashGrid = new Simulator({
        spatialIndex: { type: 'hashgrid', cellSize: 15 }
    });

    // 使用 KdTree
    const rvoKdTree = new Simulator({
        spatialIndex: { type: 'kdtree', maxLeafSize: 10 }
    });

    [rvoHashGrid, rvoKdTree].forEach(rvo => {
        rvo.initLayerMatrix([
            [Layer.Layer1, Layer.Layer2],
            [Layer.Layer1, Layer.Layer2],
            []
        ]);
    });

    // 添加代理
    const agentCount = 200;
    const goals: Map<number, Vector2> = new Map();

    for (let i = 0; i < agentCount; ++i) {
        const angle = i * 2 * Math.PI / agentCount;
        const distance = 200;
        const position = new Vector2(
            Math.cos(angle) * distance,
            Math.sin(angle) * distance
        );
        const goalPos = position.clone().multiply(-1);
        const layer = i % 2 === 0 ? Layer.Layer1 : Layer.Layer2;

        const id1 = rvoHashGrid.addAgent(layer, position.clone(), 5, 50, 1, 0, 10);
        const id2 = rvoKdTree.addAgent(layer, position.clone(), 5, 50, 1, 0, 10);
        goals.set(id1, goalPos);
    }

    const steps = 200;
    const deltaTime = 0.1;

    // HashGrid 测试
    console.log(`--- HashGrid: ${agentCount} agents, ${steps} steps ---`);
    console.time("HashGrid RVO2");
    for (let step = 0; step < steps; step++) {
        rvoHashGrid.forEachAgent((agentNo) => {
            const goal = goals.get(agentNo);
            if (!goal) return;
            const position = rvoHashGrid.getAgentPosition(agentNo);
            const goalVector = Vector2.subtract(goal, position);
            rvoHashGrid.setAgentPrefVelocity(agentNo, goalVector);
        });
        rvoHashGrid.doStep(deltaTime);
    }
    console.timeEnd("HashGrid RVO2");
    console.log("Index type:", rvoHashGrid.getSpatialIndex().getIndexType());
    console.log("Stats:", rvoHashGrid.getSpatialIndex().getStats());

    // KdTree 测试
    console.log(`\n--- KdTree: ${agentCount} agents, ${steps} steps ---`);
    console.time("KdTree RVO2");
    for (let step = 0; step < steps; step++) {
        rvoKdTree.forEachAgent((agentNo) => {
            const goal = goals.get(agentNo);
            if (!goal) return;
            const position = rvoKdTree.getAgentPosition(agentNo);
            const goalVector = Vector2.subtract(goal, position);
            rvoKdTree.setAgentPrefVelocity(agentNo, goalVector);
        });
        rvoKdTree.doStep(deltaTime);
    }
    console.timeEnd("KdTree RVO2");
    console.log("Index type:", rvoKdTree.getSpatialIndex().getIndexType());
    console.log("Stats:", rvoKdTree.getSpatialIndex().getStats());
    console.log();
}

// ============================================================================
// 测试3：技能检测查询
// ============================================================================

function testSkillQueries(): void {
    console.log("=== 测试3: 技能检测查询 ===\n");

    const sim = new Simulator({
        spatialIndex: { type: 'hashgrid', cellSize: 10 }
    });

    sim.initLayerMatrix([
        [Layer.Layer1, Layer.Layer2],
        [Layer.Layer1, Layer.Layer2],
        []
    ]);

    // 创建一些测试代理
    // 在原点周围散布
    const testPositions = [
        { x: 0, y: 0 },      // 原点
        { x: 5, y: 0 },      // 正前方
        { x: 10, y: 0 },     // 正前方远
        { x: 5, y: 5 },      // 右前方
        { x: -5, y: 0 },     // 后方
        { x: 0, y: 10 },     // 右侧
        { x: 20, y: 0 },     // 远处正前方
        { x: 15, y: 10 },    // 远处右前方
    ];

    testPositions.forEach((pos, i) => {
        sim.addAgent(Layer.Layer1, new Vector2(pos.x, pos.y), 1, 10, 1, 0, 10);
    });

    // 触发一次 doStep 来构建空间索引
    sim.doStep(0.01);

    const spatialIndex = sim.getSpatialIndex();

    // --- 圆形查询测试 ---
    console.log("--- 圆形查询 (半径=12) ---");
    const circleResults: number[] = [];
    spatialIndex.queryCircle({ x: 0, y: 0 }, 12, (agent, dist) => {
        circleResults.push(agent.id);
        console.log(`  Agent ${agent.id} at distance ${dist.toFixed(2)}`);
    });
    console.log(`找到 ${circleResults.length} 个代理\n`);

    // --- 扇形查询测试 ---
    console.log("--- 扇形查询 (半径=15, 角度=60°, 朝向+X) ---");
    const sectorResults: number[] = [];
    spatialIndex.querySector(
        { x: 0, y: 0 },           // origin
        { x: 1, y: 0 },           // direction (+X)
        15,                        // radius
        Math.PI / 6,              // 30° half angle = 60° total
        (agent, dist) => {
            sectorResults.push(agent.id);
            console.log(`  Agent ${agent.id} at distance ${dist.toFixed(2)}`);
        }
    );
    console.log(`找到 ${sectorResults.length} 个代理\n`);

    // --- 矩形查询测试 ---
    console.log("--- 矩形查询 (中心=(10,0), 10x6, 旋转0°) ---");
    const rectResults: number[] = [];
    spatialIndex.queryRectangle(
        { x: 10, y: 0 },          // center
        5,                         // halfWidth
        3,                         // halfHeight
        0,                         // rotation
        (agent, dist) => {
            rectResults.push(agent.id);
            console.log(`  Agent ${agent.id} at distance ${dist.toFixed(2)}`);
        }
    );
    console.log(`找到 ${rectResults.length} 个代理\n`);

    // --- 射线查询测试 ---
    console.log("--- 射线查询 (从(-5,0)朝向+X, 距离=30) ---");
    const rayResults: number[] = [];
    spatialIndex.queryRay(
        { x: -5, y: 0 },          // origin
        { x: 1, y: 0 },           // direction
        30,                        // maxDistance
        (agent, dist) => {
            rayResults.push(agent.id);
            console.log(`  Agent ${agent.id} 命中于距离 ${dist.toFixed(2)}`);
        }
    );
    console.log(`命中 ${rayResults.length} 个代理\n`);

    // --- K近邻查询测试 ---
    console.log("--- K近邻查询 (k=3, 最大距离=20) ---");
    const knnResults: number[] = [];
    spatialIndex.queryKNearest(
        { x: 0, y: 0 },
        3,
        20,
        (agent, dist) => {
            knnResults.push(agent.id);
            console.log(`  Agent ${agent.id} at distance ${dist.toFixed(2)}`);
        }
    );
    console.log(`找到 ${knnResults.length} 个代理\n`);
}

// ============================================================================
// 运行所有测试
// ============================================================================

export function runHashGridTests(): void {
    console.log("╔════════════════════════════════════════════════════════════╗");
    console.log("║           HashGrid2D 功能测试                               ║");
    console.log("╚════════════════════════════════════════════════════════════╝\n");

    try {
        benchmarkHashGridVsKdTree();
        testRVO2WithHashGrid();
        testSkillQueries();

        console.log("╔════════════════════════════════════════════════════════════╗");
        console.log("║   所有测试完成！ ✓                                         ║");
        console.log("╚════════════════════════════════════════════════════════════╝");
    } catch (error) {
        console.error("\n❌ 测试失败:");
        console.error(error);
    }
}

// 运行测试
runHashGridTests();
