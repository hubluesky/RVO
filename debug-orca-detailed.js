import { Simulator, Vector2, ShapeSupport, OBBShape, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== ORCA详细诊断 ===\n');

// 创建场景
const sim = new Simulator({
  agentIndex: new HashGrid2D(1000, 1000, 50),
  obstacleIndex: new RVOObstacleAdapter()
});

sim.initLayerMatrix([[1]]);

// 简单场景：两个OBB，足够远
const pos1 = new Vector2(-100, 0);
const pos2 = new Vector2(100, 0);
const halfWidth = 8;
const halfHeight = 4;

const agent1 = sim.addOBBAgent(0, pos1, halfWidth, halfHeight, 0, 50, 1, 1, 10);
const agent2 = sim.addOBBAgent(0, pos2, halfWidth, halfHeight, 0, 50, 1, 1, 10);

console.log('初始配置:');
console.log(`  Agent1: pos=(${pos1.x}, ${pos1.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  Agent2: pos=(${pos2.x}, ${pos2.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  初始距离: ${Math.abs(pos2.x - pos1.x)}`);
console.log(`  TimeHorizon: ${sim.getAgent(agent1).timeHorizon}`);
console.log(`  MaxSpeed: ${sim.getAgentMaxSpeed(agent1)}\n`);

// 计算等效半径
const obb = new OBBShape(halfWidth, halfHeight);
const relPos = { x: pos2.x - pos1.x, y: 0 };
const combinedRadius = ShapeSupport.getCombinedEquivalentRadius(
  obb, 0, obb, 0, relPos
);

console.log('等效半径分析:');
console.log(`  方向性组合半径: ${combinedRadius.toFixed(3)}`);
console.log(`  包围圆组合半径: ${(obb.getBoundingRadius() * 2).toFixed(3)}`);
console.log(`  距离/半径比: ${(Math.abs(pos2.x - pos1.x) / combinedRadius).toFixed(2)}\n`);

console.log('开始逐帧模拟...\n');

for (let frame = 0; frame < 10; frame++) {
  // ✓ 每帧都设置期望速度（模拟持续目标）
  sim.setAgentPrefVelocity(agent1, new Vector2(50, 0), 50);
  sim.setAgentPrefVelocity(agent2, new Vector2(-50, 0), 50);
  const p1 = sim.getAgentPosition(agent1);
  const p2 = sim.getAgentPosition(agent2);
  const v1 = sim.getAgentVelocity(agent1);
  const v2 = sim.getAgentVelocity(agent2);
  const pref1 = sim.getAgentPrefVelocity(agent1);

  console.log(`\n【帧 ${frame}】`);
  console.log(`  Agent1: pos=(${p1.x.toFixed(2)}, ${p1.y.toFixed(2)})`);
  console.log(`         vel=(${v1.x.toFixed(2)}, ${v1.y.toFixed(2)}), |v|=${Math.sqrt(v1.x**2 + v1.y**2).toFixed(2)}`);
  console.log(`         pref=(${pref1.x.toFixed(2)}, ${pref1.y.toFixed(2)})`);
  console.log(`  Agent2: pos=(${p2.x.toFixed(2)}, ${p2.y.toFixed(2)})`);
  console.log(`         vel=(${v2.x.toFixed(2)}, ${v2.y.toFixed(2)}), |v|=${Math.sqrt(v2.x**2 + v2.y**2).toFixed(2)}`);

  const dist = Math.sqrt((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2);
  console.log(`  距离: ${dist.toFixed(2)}`);

  // 获取邻居信息
  const agent1Obj = sim.getAgent(agent1);
  console.log(`  Agent1邻居数: ${agent1Obj.agentNeighbors ? agent1Obj.agentNeighbors.length : 0}`);

  sim.doStep(0.1);

  if (frame === 0) {
    // 第0帧后检查
    const v1After = sim.getAgentVelocity(agent1);
    if (v1After.x === 0 && v1After.y === 0) {
      console.log('\n⚠️  警告：第0帧后速度变为0！');
      console.log('   可能原因：');
      console.log('   1. ORCA线性规划无解');
      console.log('   2. TimeHorizon设置过短');
      console.log('   3. MaxNeighbors设置过多');
      break;
    }
  }
}

console.log('\n=== 诊断完成 ===');
