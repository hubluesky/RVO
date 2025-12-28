/**
 * RVO 模拟整体性能测试
 *
 * 测试目标：
 * 1. 测试不同 Agent 数量下的 doStep 性能
 * 2. 对比不同空间索引对整体性能的影响
 * 3. 测试有无障碍物的性能差异
 */

import { Vec2, Vector2 } from '../packages/core/src/primitives/Vector2';
import { HashGrid2D } from '../packages/2d/src/algorithms/hashgrid/HashGrid2D';
import { KdTree2D } from '../packages/2d/src/algorithms/kdtree/KdTree2D';
import { CircleSemantics } from '../packages/core/src/semantics/CircleSemantics';
import { Simulator } from '../src/Simulator';
import { Agent } from '../src/Agent';
import { RVOObstacleAdapter } from '../src/adapters/RVOObstacleAdapter';
import { SpatialHandle } from '../packages/core/src/interfaces/ISpatialIndex';
import { BenchmarkRunner } from './BenchmarkRunner';

// ============== Agent 语义 ==============

class AgentSemantics extends CircleSemantics<Agent> {
  isValid(agent: Agent): boolean {
    return !agent.isFreeze;
  }
}

// ============== 测试场景配置 ==============

interface SimulationConfig {
  agentCount: number;
  worldSize: number;
  agentRadius: number;
  maxSpeed: number;
  timeHorizon: number;
  maxNeighbors: number;
  useObstacles: boolean;
  obstacleCount: number;
}

const DEFAULT_CONFIG: SimulationConfig = {
  agentCount: 100,
  worldSize: 400,
  agentRadius: 1.5,
  maxSpeed: 2.0,
  timeHorizon: 3.0,
  maxNeighbors: 10,
  useObstacles: false,
  obstacleCount: 4
};

// ============== 场景创建 ==============

interface SimulationSetup {
  simulator: Simulator;
  goals: Vector2[];
  agentHandles: Map<Agent, SpatialHandle>;
  updateSpatialIndex: () => void;
}

function createCircleScenario(
  config: SimulationConfig,
  indexType: 'hashgrid' | 'kdtree'
): SimulationSetup {
  const semantics = new AgentSemantics();
  const agentIndex = indexType === 'hashgrid'
    ? new HashGrid2D<Agent>(semantics, { cellSize: config.agentRadius * 4 })
    : new KdTree2D<Agent>(semantics, { maxLeafSize: 10 });

  const obstacleIndex = new RVOObstacleAdapter();

  const simulator = new Simulator({ agentIndex, obstacleIndex });

  // 初始化层级
  simulator.initLayerMatrix([[1], [1]]);

  const goals: Vector2[] = [];
  const agentHandles = new Map<Agent, SpatialHandle>();

  // 创建圆形分布的 agents
  const centerX = config.worldSize / 2;
  const centerY = config.worldSize / 2;
  const circleRadius = config.worldSize / 3;

  for (let i = 0; i < config.agentCount; i++) {
    const angle = (i / config.agentCount) * Math.PI * 2;
    const x = centerX + Math.cos(angle) * circleRadius;
    const y = centerY + Math.sin(angle) * circleRadius;

    const agentNo = simulator.addAgent(
      1,
      { x, y },
      config.agentRadius,
      config.maxSpeed,
      config.timeHorizon,
      config.timeHorizon,
      config.maxNeighbors
    );

    const agent = simulator.getAgent(agentNo);
    const handle = agentIndex.insert(agent);
    agentHandles.set(agent, handle);

    // 目标是对面位置
    goals[agentNo] = new Vector2(
      centerX - Math.cos(angle) * circleRadius,
      centerY - Math.sin(angle) * circleRadius
    );
  }

  // 添加障碍物
  if (config.useObstacles) {
    const obstacles = simulator.obstacles;
    // 中心方形障碍物
    const obstSize = 20;
    simulator.addObstacle(1, [
      { x: centerX - obstSize, y: centerY - obstSize },
      { x: centerX + obstSize, y: centerY - obstSize },
      { x: centerX + obstSize, y: centerY + obstSize },
      { x: centerX - obstSize, y: centerY + obstSize }
    ]);
    obstacleIndex.buildTree(obstacles);
  }

  // 构建 KdTree（如果使用）
  if (indexType === 'kdtree') {
    agentIndex.rebuild();
  }

  // 更新函数
  const updateSpatialIndex = () => {
    simulator.forEachAgent((agentNo) => {
      const agent = simulator.getAgent(agentNo);
      const handle = agentHandles.get(agent);
      if (handle !== undefined) {
        agentIndex.update(handle, agent);
      }
    });
    if (indexType === 'kdtree') {
      agentIndex.rebuild();
    }
  };

  return { simulator, goals, agentHandles, updateSpatialIndex };
}

// ============== Benchmark 实现 ==============

const __tempVec = new Vector2();

function setPreferredVelocities(simulator: Simulator, goals: Vector2[]): void {
  simulator.forEachAgent((agentNo) => {
    if (goals[agentNo] == null) return;
    const position = simulator.getAgentPosition(agentNo);
    Vector2.subtract(__tempVec, goals[agentNo], position);

    const distSq = __tempVec.lengthSqr();
    if (distSq > 0.0001) {
      const maxSpeed = simulator.getAgentMaxSpeed(agentNo);
      const dist = Math.sqrt(distSq);
      __tempVec.x *= maxSpeed / dist;
      __tempVec.y *= maxSpeed / dist;
    }

    simulator.setAgentPrefVelocity(agentNo, __tempVec);
  });
}

export function runRVOSimulationBenchmark(runner: BenchmarkRunner): void {
  const TIME_STEP = 0.016; // 60 FPS

  // ========== 小规模测试 ==========
  runner.suite('RVO 模拟: 小规模 (50 个代理)');

  const smallConfig: SimulationConfig = { ...DEFAULT_CONFIG, agentCount: 50 };

  runner.compare(
    'doStep 性能 (50 个代理)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          const setup = createCircleScenario(smallConfig, 'hashgrid');
          setPreferredVelocities(setup.simulator, setup.goals);
          setup.simulator.doStep(TIME_STEP);
          setup.updateSpatialIndex();
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          const setup = createCircleScenario(smallConfig, 'kdtree');
          setPreferredVelocities(setup.simulator, setup.goals);
          setup.simulator.doStep(TIME_STEP);
          setup.updateSpatialIndex();
        }
      }
    ],
    50
  );

  // ========== 中规模测试 ==========
  runner.suite('RVO 模拟: 中规模 (200 个代理)');

  const mediumConfig: SimulationConfig = { ...DEFAULT_CONFIG, agentCount: 200 };

  // 预先创建场景（避免创建开销）
  const hashSetup200 = createCircleScenario(mediumConfig, 'hashgrid');
  const kdSetup200 = createCircleScenario(mediumConfig, 'kdtree');

  runner.compare(
    '仅 doStep (200 个代理, 预创建场景)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          setPreferredVelocities(hashSetup200.simulator, hashSetup200.goals);
          hashSetup200.simulator.doStep(TIME_STEP);
          hashSetup200.updateSpatialIndex();
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          setPreferredVelocities(kdSetup200.simulator, kdSetup200.goals);
          kdSetup200.simulator.doStep(TIME_STEP);
          kdSetup200.updateSpatialIndex();
        }
      }
    ],
    100
  );

  // ========== 大规模测试 ==========
  runner.suite('RVO 模拟: 大规模 (500 个代理)');

  const largeConfig: SimulationConfig = { ...DEFAULT_CONFIG, agentCount: 500 };

  const hashSetup500 = createCircleScenario(largeConfig, 'hashgrid');
  const kdSetup500 = createCircleScenario(largeConfig, 'kdtree');

  runner.compare(
    '仅 doStep (500 个代理)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          setPreferredVelocities(hashSetup500.simulator, hashSetup500.goals);
          hashSetup500.simulator.doStep(TIME_STEP);
          hashSetup500.updateSpatialIndex();
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          setPreferredVelocities(kdSetup500.simulator, kdSetup500.goals);
          kdSetup500.simulator.doStep(TIME_STEP);
          kdSetup500.updateSpatialIndex();
        }
      }
    ],
    50
  );

  // ========== 极大规模测试 ==========
  runner.suite('RVO 模拟: 超大规模 (1000 个代理)');

  const veryLargeConfig: SimulationConfig = {
    ...DEFAULT_CONFIG,
    agentCount: 1000,
    worldSize: 600
  };

  const hashSetup1000 = createCircleScenario(veryLargeConfig, 'hashgrid');
  const kdSetup1000 = createCircleScenario(veryLargeConfig, 'kdtree');

  runner.compare(
    '仅 doStep (1000 个代理)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          setPreferredVelocities(hashSetup1000.simulator, hashSetup1000.goals);
          hashSetup1000.simulator.doStep(TIME_STEP);
          hashSetup1000.updateSpatialIndex();
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          setPreferredVelocities(kdSetup1000.simulator, kdSetup1000.goals);
          kdSetup1000.simulator.doStep(TIME_STEP);
          kdSetup1000.updateSpatialIndex();
        }
      }
    ],
    30
  );

  // ========== 带障碍物测试 ==========
  runner.suite('RVO 模拟: 带障碍物 (200 个代理 + 障碍物)');

  const obstacleConfig: SimulationConfig = {
    ...DEFAULT_CONFIG,
    agentCount: 200,
    useObstacles: true
  };

  const hashSetupObst = createCircleScenario(obstacleConfig, 'hashgrid');
  const kdSetupObst = createCircleScenario(obstacleConfig, 'kdtree');

  runner.compare(
    '带障碍物的 doStep (200 个代理)',
    [
      {
        name: 'HashGrid2D',
        fn: () => {
          setPreferredVelocities(hashSetupObst.simulator, hashSetupObst.goals);
          hashSetupObst.simulator.doStep(TIME_STEP);
          hashSetupObst.updateSpatialIndex();
        }
      },
      {
        name: 'KdTree2D',
        fn: () => {
          setPreferredVelocities(kdSetupObst.simulator, kdSetupObst.goals);
          kdSetupObst.simulator.doStep(TIME_STEP);
          kdSetupObst.updateSpatialIndex();
        }
      }
    ],
    50
  );

  // ========== 帧率估算 ==========
  runner.suite('RVO 模拟: 帧率估算');

  const configs = [
    { name: '100 个代理', count: 100 },
    { name: '200 个代理', count: 200 },
    { name: '500 个代理', count: 500 },
    { name: '1000 个代理', count: 1000 }
  ];

  for (const { name, count } of configs) {
    const config = { ...DEFAULT_CONFIG, agentCount: count, worldSize: 500 };
    const setup = createCircleScenario(config, 'hashgrid');

    runner.bench(
      `HashGrid2D: ${name} 帧耗时`,
      () => {
        setPreferredVelocities(setup.simulator, setup.goals);
        setup.simulator.doStep(TIME_STEP);
        setup.updateSpatialIndex();
      },
      { iterations: 100 }
    );
  }
}

// ============== 单独测试 doStep 各阶段 ==============

export function runDoStepBreakdownBenchmark(runner: BenchmarkRunner): void {
  runner.suite('doStep 分阶段分析 (500 个代理)');

  const config: SimulationConfig = { ...DEFAULT_CONFIG, agentCount: 500 };
  const setup = createCircleScenario(config, 'hashgrid');

  // 1. 仅设置首选速度
  runner.bench(
    '仅设置首选速度',
    () => {
      setPreferredVelocities(setup.simulator, setup.goals);
    },
    { iterations: 500 }
  );

  // 2. 仅 doStep
  runner.bench(
    '仅 doStep (不更新空间索引)',
    () => {
      setup.simulator.doStep(0.016);
    },
    { iterations: 100 }
  );

  // 3. 仅更新空间索引
  runner.bench(
    '仅更新空间索引',
    () => {
      setup.updateSpatialIndex();
    },
    { iterations: 500 }
  );

  // 4. 完整帧
  runner.bench(
    '完整帧 (设置速度 + doStep + 更新索引)',
    () => {
      setPreferredVelocities(setup.simulator, setup.goals);
      setup.simulator.doStep(0.016);
      setup.updateSpatialIndex();
    },
    { iterations: 100 }
  );
}
