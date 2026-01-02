import { Simulator, Vector2, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== 详细邻居查询调试 ===\n');

const agentSemantics = {
  getAABB: (agent) => {
    const r = agent.getBoundingRadius();
    const p = agent.position;
    return {
      min: { x: p.x - r, y: p.y - r },
      max: { x: p.x + r, y: p.y + r }
    };
  },
  getPosition: (agent) => agent.position,
  getRadius: (agent) => agent.getBoundingRadius()
};

const agentIndex = new HashGrid2D(agentSemantics, { cellSize: 50 });
const obstacleIndex = new RVOObstacleAdapter();
const sim = new Simulator({ agentIndex, obstacleIndex });
// layer 0 可以与 layer 0 交互
sim.initLayerMatrix([[0]]);

const pos1 = new Vector2(-25, 0);
const pos2 = new Vector2(25, 0);

// 参数: layer, pos, radius, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors
const agent1 = sim.addCircleAgent(0, pos1, 5, 50, 2.0, 2.0, 10);
const agent2 = sim.addCircleAgent(0, pos2, 5, 50, 2.0, 2.0, 10);

const agent1Obj = sim.getAgent(agent1);
const agent2Obj = sim.getAgent(agent2);

const handle1 = agentIndex.insert(agent1Obj);
const handle2 = agentIndex.insert(agent2Obj);

console.log('初始状态:');
console.log(`  Agent1: pos=(${agent1Obj.position.x}, ${agent1Obj.position.y}), layer=${agent1Obj.layer}`);
console.log(`  Agent2: pos=(${agent2Obj.position.x}, ${agent2Obj.position.y}), layer=${agent2Obj.layer}`);
console.log(`  距离: ${Math.sqrt((pos2.x - pos1.x) ** 2)}\n`);

// 手动测试空间索引查询
console.log('手动测试空间索引查询:');
const queryRadius = 2.0 * 50 + 5;  // timeHorizon * maxSpeed + radius
console.log(`  查询半径: ${queryRadius}`);
let count = 0;
agentIndex.querySphere(agent1Obj.position, queryRadius, (agent, distSq) => {
  count++;
  console.log(`  找到: agent.id=${agent.id}, distSq=${distSq.toFixed(2)}`);
});
console.log(`  结果: ${count}个agents\n`);

// 检查computeNeighbors
console.log('调用computeNeighbors:');
const layerMasks = sim['layerMasks'];
console.log(`  layerMasks[0]: ${layerMasks[0]?.toString(2)}`);
console.log(`  agent1.maxNeighbors: ${agent1Obj.maxNeighbors}`);
console.log(`  agent1.timeHorizon: ${agent1Obj.timeHorizon}`);
console.log(`  agent1.maxSpeed: ${agent1Obj.maxSpeed}\n`);

agent1Obj.computeNeighbors(agentIndex, obstacleIndex, layerMasks);

console.log('computeNeighbors后:');
console.log(`  agent1.agentNeighbors.length: ${agent1Obj.agentNeighbors?.length || 0}`);

if (agent1Obj.agentNeighbors && agent1Obj.agentNeighbors.length > 0) {
  for (let i = 0; i < agent1Obj.agentNeighbors.length; i++) {
    const neighbor = agent1Obj.agentNeighbors[i];
    console.log(`    邻居${i}: distSq=${neighbor.first.toFixed(2)}, agent.id=${neighbor.second.id}`);
  }
  console.log('\n✅ 成功找到邻居！');
} else {
  console.log('  ❌ 未找到邻居\n');

  // 深度调试
  console.log('深度调试：');
  console.log(`  rangeSq计算: (timeHorizon * maxSpeed + radius)²`);
  console.log(`             = (${agent1Obj.timeHorizon} * ${agent1Obj.maxSpeed} + ${agent1Obj.getBoundingRadius()})²`);
  const rangeSq = Math.pow(agent1Obj.timeHorizon * agent1Obj.maxSpeed + agent1Obj.getBoundingRadius(), 2);
  console.log(`             = ${rangeSq.toFixed(2)}`);
  console.log(`  实际距离²: ${Math.pow(50, 2)}`);
  console.log(`  距离² < rangeSq?: ${Math.pow(50, 2) < rangeSq}`);
}

console.log('\n=== 调试完成 ===');
