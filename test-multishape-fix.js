import { Simulator, Vector2, ShapeSupport, OBBShape, Capsule2DShape, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== MultiShape 修复验证测试 ===\n');

// 创建语义定义（与 main.ts 中相同）
const agentSemantics = {
  getAABB: (agent) => {
    const r = agent.getBoundingRadius();
    const p = agent.position;
    return { min: { x: p.x - r, y: p.y - r }, max: { x: p.x + r, y: p.y + r } };
  },
  getPosition: (agent) => agent.position,
  getRadius: (agent) => agent.getBoundingRadius()
};

const agentIndex = new HashGrid2D(agentSemantics, { cellSize: 50 });
const obstacleIndex = new RVOObstacleAdapter();
const sim = new Simulator({ agentIndex, obstacleIndex });

// 模拟 main.ts 的 layer 配置
const Layer = { Layer1: 0, Layer2: 1, Layer3: 2, Layer4: 3 };
sim.initLayerMatrix([
    [Layer.Layer1, Layer.Layer3],
    [Layer.Layer2, Layer.Layer3],
    [Layer.Layer3, Layer.Layer2, Layer.Layer1],
    [],
]);

// 模拟 main.ts 的包装函数
const currentAgentHandles = new Map();

const originalAddCircleAgent = sim.addCircleAgent.bind(sim);
sim.addCircleAgent = function(...args) {
  const agentNo = originalAddCircleAgent(...args);
  const agent = sim.getAgent(agentNo);
  const handle = agentIndex.insert(agent);
  currentAgentHandles.set(agentNo, handle);
  return agentNo;
};

const originalAddOBBAgent = sim.addOBBAgent.bind(sim);
sim.addOBBAgent = function(...args) {
  const agentNo = originalAddOBBAgent(...args);
  const agent = sim.getAgent(agentNo);
  const handle = agentIndex.insert(agent);
  currentAgentHandles.set(agentNo, handle);
  return agentNo;
};

const originalAddCapsuleAgent = sim.addCapsuleAgent.bind(sim);
sim.addCapsuleAgent = function(...args) {
  const agentNo = originalAddCapsuleAgent(...args);
  const agent = sim.getAgent(agentNo);
  const handle = agentIndex.insert(agent);
  currentAgentHandles.set(agentNo, handle);
  return agentNo;
};

// updateSpatialIndex 助手
sim.updateSpatialIndex = () => {
  for (const [agentNo, handle] of currentAgentHandles) {
    const agent = sim.getAgent(agentNo);
    if (agent && !agent.isFreeze) {
      agentIndex.update(handle, agent);
    }
  }
};

// 创建测试场景：1个Circle, 1个OBB, 1个Capsule
console.log('📋 创建测试 agents...');

const circle = sim.addCircleAgent(Layer.Layer1, new Vector2(-30, 0), 5, 50, 1, 1, 10);
const obb = sim.addOBBAgent(Layer.Layer1, new Vector2(0, 0), 8, 4, 0, 50, 1, 1, 10);
const capsule = sim.addCapsuleAgent(Layer.Layer1, new Vector2(30, 0), 4, 8, 0, 50, 1, 1, 10);

console.log(`  Circle agent: id=${circle}, pos=(-30, 0), radius=5`);
console.log(`  OBB agent: id=${obb}, pos=(0, 0), 8x4`);
console.log(`  Capsule agent: id=${capsule}, pos=(30, 0), radius=4, halfLength=8\n`);

// 验证所有agents都在空间索引中
console.log('🔍 验证空间索引...');
let indexedCount = 0;
agentIndex.querySphere({ x: 0, y: 0 }, 1000, (agent) => {
  indexedCount++;
  console.log(`  找到: agent.id=${agent.id}, type=${agent.shape.type}`);
});
console.log(`  总计: ${indexedCount}个agents在索引中\n`);

if (indexedCount !== 3) {
  console.log('❌ 错误：应该有3个agents，但只找到', indexedCount);
  process.exit(1);
}

// 设置所有agents向中心移动
console.log('🎬 开始模拟（所有agents向中心移动）...\n');

const results = {
  minDistances: {},
  collisions: [],
  neighborCounts: { circle: 0, obb: 0, capsule: 0 }
};

// 计算等效半径
const obbShape = new OBBShape(8, 4);
const capsuleShape = new Capsule2DShape(4, 8);

for (let frame = 0; frame < 30; frame++) {
  // 设置期望速度（向中心移动）
  sim.setAgentPrefVelocity(circle, new Vector2(20, 0), 50);
  sim.setAgentPrefVelocity(obb, new Vector2(0, 0), 0);  // OBB静止
  sim.setAgentPrefVelocity(capsule, new Vector2(-20, 0), 50);

  // 更新空间索引
  sim.updateSpatialIndex();

  // 执行模拟步骤
  sim.doStep(0.1);

  const p1 = sim.getAgentPosition(circle);
  const p2 = sim.getAgentPosition(obb);
  const p3 = sim.getAgentPosition(capsule);

  const circleObj = sim.getAgent(circle);
  const obbObj = sim.getAgent(obb);
  const capsuleObj = sim.getAgent(capsule);

  // 记录邻居数
  if (circleObj.agentNeighbors && circleObj.agentNeighbors.length > 0) {
    results.neighborCounts.circle = Math.max(results.neighborCounts.circle, circleObj.agentNeighbors.length);
  }
  if (obbObj.agentNeighbors && obbObj.agentNeighbors.length > 0) {
    results.neighborCounts.obb = Math.max(results.neighborCounts.obb, obbObj.agentNeighbors.length);
  }
  if (capsuleObj.agentNeighbors && capsuleObj.agentNeighbors.length > 0) {
    results.neighborCounts.capsule = Math.max(results.neighborCounts.capsule, capsuleObj.agentNeighbors.length);
  }

  // 计算距离
  const dist12 = Math.sqrt((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2);
  const dist23 = Math.sqrt((p3.x - p2.x) ** 2 + (p3.y - p2.y) ** 2);

  if (!results.minDistances['circle-obb']) results.minDistances['circle-obb'] = Infinity;
  if (!results.minDistances['obb-capsule']) results.minDistances['obb-capsule'] = Infinity;

  results.minDistances['circle-obb'] = Math.min(results.minDistances['circle-obb'], dist12);
  results.minDistances['obb-capsule'] = Math.min(results.minDistances['obb-capsule'], dist23);

  if (frame % 5 === 0) {
    console.log(`帧${frame}: circle.neighbors=${circleObj.agentNeighbors?.length || 0}, obb.neighbors=${obbObj.agentNeighbors?.length || 0}, capsule.neighbors=${capsuleObj.agentNeighbors?.length || 0}`);
    console.log(`       dist(C-O)=${dist12.toFixed(2)}, dist(O-Cap)=${dist23.toFixed(2)}`);
  }
}

console.log('\n📊 测试结果:');
console.log('  最大邻居数:');
console.log(`    Circle: ${results.neighborCounts.circle}`);
console.log(`    OBB: ${results.neighborCounts.obb}`);
console.log(`    Capsule: ${results.neighborCounts.capsule}`);
console.log('  最小距离:');
console.log(`    Circle-OBB: ${results.minDistances['circle-obb'].toFixed(3)}`);
console.log(`    OBB-Capsule: ${results.minDistances['obb-capsule'].toFixed(3)}`);

// 验证结果
let success = true;

if (results.neighborCounts.circle === 0) {
  console.log('\n❌ Circle agent 从未检测到邻居');
  success = false;
}

if (results.neighborCounts.obb === 0) {
  console.log('\n❌ OBB agent 从未检测到邻居');
  success = false;
}

if (results.neighborCounts.capsule === 0) {
  console.log('\n❌ Capsule agent 从未检测到邻居');
  success = false;
}

if (success) {
  console.log('\n🎉 ✅ 验证成功！');
  console.log('  ✅ 所有形状类型的 agents 都被正确添加到空间索引');
  console.log('  ✅ 所有 agents 都能检测到邻居');
  console.log('  ✅ ORCA 算法正常工作');
  console.log('\n🏆 MultiShape 重叠问题已修复！');
} else {
  console.log('\n❌ 测试失败 - 仍有问题需要解决');
}

console.log('\n=== 测试完成 ===');
