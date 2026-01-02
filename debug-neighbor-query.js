import { Simulator, Vector2, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== 邻居查询诊断 ===\n');

const sim = new Simulator({
  agentIndex: new HashGrid2D(1000, 1000, 50),  // worldSize=1000, cellSize=50
  obstacleIndex: new RVOObstacleAdapter()
});

sim.initLayerMatrix([[1]]);

// 创建两个近距离agents
const pos1 = new Vector2(-25, 0);
const pos2 = new Vector2(25, 0);

const agent1 = sim.addCircleAgent(0, pos1, 5, 50, 100, 2.0, 10);
const agent2 = sim.addCircleAgent(0, pos2, 5, 50, 100, 2.0, 10);

console.log('初始配置:');
console.log(`  Agent1: pos=(${pos1.x}, ${pos1.y}), radius=5`);
console.log(`  Agent2: pos=(${pos2.x}, ${pos2.y}), radius=5`);
console.log(`  距离: ${Math.abs(pos2.x - pos1.x)}`);
console.log(`  期望查询范围: timeHorizon * maxSpeed + radius = 2 * 50 + 5 = 105\n`);

// 手动触发一次neighbor查询
console.log('执行doStep前检查...');
let agent1Obj = sim.getAgent(agent1);
console.log(`  Agent1邻居数: ${agent1Obj.agentNeighbors ? agent1Obj.agentNeighbors.length : 0}`);

// 执行一步
sim.setAgentPrefVelocity(agent1, new Vector2(10, 0), 50);
sim.setAgentPrefVelocity(agent2, new Vector2(-10, 0), 50);

sim.doStep(0.1);

console.log('\n执行doStep后检查...');
agent1Obj = sim.getAgent(agent1);
const neighborCount = agent1Obj.agentNeighbors ? agent1Obj.agentNeighbors.length : 0;

console.log(`  Agent1邻居数: ${neighborCount}`);

if (neighborCount > 0) {
  console.log(`  ✓ 检测到邻居！`);
  for (let i = 0; i < neighborCount; i++) {
    const neighbor = agent1Obj.agentNeighbors[i];
    console.log(`    邻居${i}: distSq=${neighbor.first.toFixed(2)}`);
  }
} else {
  console.log(`  ✗ 未检测到邻居`);
  console.log(`\n可能原因：`);
  console.log(`  1. 空间索引配置问题`);
  console.log(`  2. Layer mask设置问题`);
  console.log(`  3. 距离超出范围`);
}

// 测试空间索引直接查询
console.log('\n直接测试空间索引查询...');
const agentIndex = sim['agentIndex'];  // 访问私有字段
if (agentIndex && agentIndex.querySphere) {
  let queryCount = 0;
  agentIndex.querySphere(pos1, 105, (agent, distSq) => {
    queryCount++;
    console.log(`  找到agent: distSq=${distSq.toFixed(2)}`);
  });
  console.log(`  查询结果: ${queryCount}个agents`);
} else {
  console.log(`  无法访问agentIndex`);
}

console.log('\n=== 诊断完成 ===');
