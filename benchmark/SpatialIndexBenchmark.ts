/**
 * 空间索引性能测试
 *
 * 测试目标：
 * 1. 对比 HashGrid2D vs KdTree2D 在不同场景下的性能
 * 2. 测试 insert/update/query 操作的性能
 * 3. 模拟 RVO 实际使用场景
 */

import { Vec2, IVec2Like } from '../packages/core/src/primitives/Vector2';
import { AABB2D } from '../packages/core/src/primitives/AABB2D';
import { HashGrid2D } from '../packages/2d/src/algorithms/hashgrid/HashGrid2D';
import { KdTree2D } from '../packages/2d/src/algorithms/kdtree/KdTree2D';
import { CircleSemantics } from '../packages/core/src/semantics/CircleSemantics';
import { ISpatialIndex2D, SpatialHandle } from '../packages/core/src/interfaces/ISpatialIndex';
import { BenchmarkRunner } from './BenchmarkRunner';

// ============== 测试数据生成 ==============

interface MockAgent {
  id: number;
  position: Vec2;
  radius: number;
  velocity: Vec2;
}

function createMockAgents(count: number, worldSize: number): MockAgent[] {
  const agents: MockAgent[] = [];
  for (let i = 0; i < count; i++) {
    agents.push({
      id: i,
      position: new Vec2(
        Math.random() * worldSize,
        Math.random() * worldSize
      ),
      radius: 0.5 + Math.random() * 0.5, // 0.5 - 1.0
      velocity: new Vec2(
        (Math.random() - 0.5) * 2,
        (Math.random() - 0.5) * 2
      )
    });
  }
  return agents;
}

function moveAgents(agents: MockAgent[], deltaTime: number, worldSize: number): void {
  for (const agent of agents) {
    agent.position.x += agent.velocity.x * deltaTime;
    agent.position.y += agent.velocity.y * deltaTime;

    // 边界反弹
    if (agent.position.x < 0 || agent.position.x > worldSize) {
      agent.velocity.x = -agent.velocity.x;
      agent.position.x = Math.max(0, Math.min(worldSize, agent.position.x));
    }
    if (agent.position.y < 0 || agent.position.y > worldSize) {
      agent.velocity.y = -agent.velocity.y;
      agent.position.y = Math.max(0, Math.min(worldSize, agent.position.y));
    }
  }
}

// ============== Benchmark 实现 ==============

export function runSpatialIndexBenchmark(runner: BenchmarkRunner): void {
  const WORLD_SIZE = 500;
  const QUERY_RADIUS = 15;

  // ========== 小规模测试 (100 agents) ==========
  runner.suite('空间索引: 小规模 (100 个代理)');

  const smallAgents = createMockAgents(100, WORLD_SIZE);
  benchmarkSpatialIndex(runner, smallAgents, WORLD_SIZE, QUERY_RADIUS);

  // ========== 中规模测试 (500 agents) ==========
  runner.suite('空间索引: 中规模 (500 个代理)');

  const mediumAgents = createMockAgents(500, WORLD_SIZE);
  benchmarkSpatialIndex(runner, mediumAgents, WORLD_SIZE, QUERY_RADIUS);

  // ========== 大规模测试 (2000 agents) ==========
  runner.suite('空间索引: 大规模 (2000 个代理)');

  const largeAgents = createMockAgents(2000, WORLD_SIZE);
  benchmarkSpatialIndex(runner, largeAgents, WORLD_SIZE, QUERY_RADIUS);

  // ========== 极大规模测试 (5000 agents) ==========
  runner.suite('空间索引: 超大规模 (5000 个代理)');

  const veryLargeAgents = createMockAgents(5000, WORLD_SIZE);
  benchmarkSpatialIndex(runner, veryLargeAgents, WORLD_SIZE, QUERY_RADIUS);
}

function benchmarkSpatialIndex(
  runner: BenchmarkRunner,
  agents: MockAgent[],
  worldSize: number,
  queryRadius: number
): void {
  const semantics = new CircleSemantics<MockAgent>();

  // 创建索引实例
  const hashGrid = new HashGrid2D<MockAgent>(semantics, { cellSize: queryRadius * 2 });
  const kdTree = new KdTree2D<MockAgent>(semantics, { maxLeafSize: 10 });

  // === 1. 插入性能测试 ===
  runner.compare(
    '插入全部代理',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          hashGrid.clear();
          for (const agent of agents) {
            hashGrid.insert(agent);
          }
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          kdTree.clear();
          for (const agent of agents) {
            kdTree.insert(agent);
          }
          kdTree.rebuild();
        }
      }
    ],
    100
  );

  // 准备索引用于查询测试
  const hashHandles = new Map<MockAgent, SpatialHandle>();
  const kdHandles = new Map<MockAgent, SpatialHandle>();

  hashGrid.clear();
  kdTree.clear();

  for (const agent of agents) {
    hashHandles.set(agent, hashGrid.insert(agent));
    kdHandles.set(agent, kdTree.insert(agent));
  }
  kdTree.rebuild();

  // === 2. 球形查询性能测试 ===
  const queryPoints: IVec2Like[] = [];
  for (let i = 0; i < 100; i++) {
    queryPoints.push({
      x: Math.random() * worldSize,
      y: Math.random() * worldSize
    });
  }

  let resultCount = 0;
  const countCallback = () => { resultCount++; };

  runner.compare(
    `球形查询 (半径=${queryRadius}, 100次查询)`,
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          resultCount = 0;
          for (const point of queryPoints) {
            hashGrid.querySphere(point, queryRadius, countCallback);
          }
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          resultCount = 0;
          for (const point of queryPoints) {
            kdTree.querySphere(point, queryRadius, countCallback);
          }
        }
      }
    ],
    100
  );

  // === 3. K-NN 查询性能测试 ===
  runner.compare(
    'K近邻查询 (k=10, 100次查询)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          for (const point of queryPoints) {
            hashGrid.queryKNearest(point, 10, queryRadius * 3, countCallback);
          }
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          for (const point of queryPoints) {
            kdTree.queryKNearest(point, 10, queryRadius * 3, countCallback);
          }
        }
      }
    ],
    50
  );

  // === 4. 更新性能测试（模拟移动） ===
  runner.compare(
    '更新全部代理 (模拟移动)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          moveAgents(agents, 0.016, worldSize);
          for (const agent of agents) {
            hashGrid.update(hashHandles.get(agent)!, agent);
          }
        }
      },
      {
        name: 'KdTree2D (完全重建)',
        fn: () => {
          moveAgents(agents, 0.016, worldSize);
          for (const agent of agents) {
            kdTree.update(kdHandles.get(agent)!, agent);
          }
          kdTree.rebuild();
        }
      }
    ],
    50
  );

  // === 5. 完整帧模拟（更新 + 查询） ===
  runner.compare(
    '完整帧 (更新 + 查询全部邻居)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          // 更新
          moveAgents(agents, 0.016, worldSize);
          for (const agent of agents) {
            hashGrid.update(hashHandles.get(agent)!, agent);
          }
          // 查询
          for (const agent of agents) {
            hashGrid.querySphere(agent.position, queryRadius, countCallback);
          }
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          // 更新
          moveAgents(agents, 0.016, worldSize);
          for (const agent of agents) {
            kdTree.update(kdHandles.get(agent)!, agent);
          }
          kdTree.rebuild();
          // 查询
          for (const agent of agents) {
            kdTree.querySphere(agent.position, queryRadius, countCallback);
          }
        }
      }
    ],
    20
  );

  // === 6. 静态场景查询（无更新） ===
  runner.compare(
    '静态场景: 仅查询 (无更新)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          for (const agent of agents) {
            hashGrid.querySphere(agent.position, queryRadius, countCallback);
          }
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          for (const agent of agents) {
            kdTree.querySphere(agent.position, queryRadius, countCallback);
          }
        }
      }
    ],
    50
  );
}

// ============== 专项测试 ==============

export function runSpecializedBenchmarks(runner: BenchmarkRunner): void {
  runner.suite('专项测试: 密集聚集场景');

  // 密集聚集场景（所有 agent 在小区域内）
  const CLUSTER_SIZE = 50;
  const clusterAgents = createMockAgents(500, CLUSTER_SIZE);

  const semantics = new CircleSemantics<MockAgent>();
  const hashGrid = new HashGrid2D<MockAgent>(semantics, { cellSize: 10 });
  const kdTree = new KdTree2D<MockAgent>(semantics, { maxLeafSize: 10 });

  for (const agent of clusterAgents) {
    hashGrid.insert(agent);
    kdTree.insert(agent);
  }
  kdTree.rebuild();

  let count = 0;
  const cb = () => { count++; };

  runner.compare(
    '密集聚集查询 (500代理在50x50区域)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          count = 0;
          for (const agent of clusterAgents) {
            hashGrid.querySphere(agent.position, 15, cb);
          }
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          count = 0;
          for (const agent of clusterAgents) {
            kdTree.querySphere(agent.position, 15, cb);
          }
        }
      }
    ],
    20
  );

  // 稀疏分布场景
  runner.suite('专项测试: 稀疏分布场景');

  const SPARSE_SIZE = 2000;
  const sparseAgents = createMockAgents(200, SPARSE_SIZE);

  const hashGrid2 = new HashGrid2D<MockAgent>(semantics, { cellSize: 50 });
  const kdTree2 = new KdTree2D<MockAgent>(semantics, { maxLeafSize: 10 });

  for (const agent of sparseAgents) {
    hashGrid2.insert(agent);
    kdTree2.insert(agent);
  }
  kdTree2.rebuild();

  runner.compare(
    '稀疏分布查询 (200代理在2000x2000区域)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          count = 0;
          for (const agent of sparseAgents) {
            hashGrid2.querySphere(agent.position, 30, cb);
          }
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          count = 0;
          for (const agent of sparseAgents) {
            kdTree2.querySphere(agent.position, 30, cb);
          }
        }
      }
    ],
    50
  );
}
