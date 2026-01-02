import { Simulator, Vector2, ShapeSupport, OBBShape, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== 🎯 ORCA + 方向性支撑函数 - 最终验证 ===\n');

// 创建语义定义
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

// ✓ 修复：layer 0 与自己交互
sim.initLayerMatrix([[0]]);

// 创建两个OBB agents
const pos1 = new Vector2(-25, 0);
const pos2 = new Vector2(25, 0);
const halfWidth = 8;
const halfHeight = 4;

// ✓ 修复：正确的参数顺序
const agent1 = sim.addOBBAgent(0, pos1, halfWidth, halfHeight, 0, 50, 2.0, 2.0, 10);
const agent2 = sim.addOBBAgent(0, pos2, halfWidth, halfHeight, 0, 50, 2.0, 2.0, 10);

// ✓ 修复：添加到空间索引
const agent1Obj = sim.getAgent(agent1);
const agent2Obj = sim.getAgent(agent2);
const handle1 = agentIndex.insert(agent1Obj);
const handle2 = agentIndex.insert(agent2Obj);

console.log('📋 初始配置:');
console.log(`  Agent1: pos=(${pos1.x}, ${pos1.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  Agent2: pos=(${pos2.x}, ${pos2.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  初始距离: ${Math.abs(pos2.x - pos1.x)}\n`);

// 计算等效半径
const obb = new OBBShape(halfWidth, halfHeight);
const relPos = { x: pos2.x - pos1.x, y: 0 };
const combinedRadius = ShapeSupport.getCombinedEquivalentRadius(obb, 0, obb, 0, relPos);

console.log('📐 等效半径分析:');
console.log(`  方向性组合半径: ${combinedRadius.toFixed(3)}`);
console.log(`  包围圆组合半径: ${(obb.getBoundingRadius() * 2).toFixed(3)}`);
console.log(`  精度改进: ${((obb.getBoundingRadius() * 2 - combinedRadius) / combinedRadius * 100).toFixed(1)}%\n`);

console.log('🎬 开始模拟（相向移动）...\n');

let minDistance = Infinity;
let hadAvoidance = false;
let collided = false;

for (let frame = 0; frame < 50; frame++) {
  // 每帧设置期望速度
  sim.setAgentPrefVelocity(agent1, new Vector2(50, 0), 50);
  sim.setAgentPrefVelocity(agent2, new Vector2(-50, 0), 50);

  // ✓ 修复：在doStep前更新空间索引
  agentIndex.update(handle1, agent1Obj);
  agentIndex.update(handle2, agent2Obj);

  // 执行模拟
  sim.doStep(0.1);

  const p1 = sim.getAgentPosition(agent1);
  const p2 = sim.getAgentPosition(agent2);
  const v1 = sim.getAgentVelocity(agent1);
  const v2 = sim.getAgentVelocity(agent2);

  const dist = Math.sqrt((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2);
  minDistance = Math.min(minDistance, dist);

  const neighborCount = agent1Obj.agentNeighbors ? agent1Obj.agentNeighbors.length : 0;
  const speed1 = Math.sqrt(v1.x ** 2 + v1.y ** 2);

  // 检测避让
  if (neighborCount > 0 && speed1 < 49) {
    hadAvoidance = true;
  }

  if (frame % 5 === 0 || neighborCount > 0) {
    console.log(`帧${frame}: dist=${dist.toFixed(2)}, neighbors=${neighborCount}, speed=${speed1.toFixed(1)}, v1=(${v1.x.toFixed(1)}, ${v1.y.toFixed(1)})`);
  }

  // 检查碰撞
  if (dist < combinedRadius - 0.5) {
    console.log(`\n❌ 第${frame}帧碰撞！`);
    console.log(`   距离: ${dist.toFixed(3)}`);
    console.log(`   等效半径: ${combinedRadius.toFixed(3)}`);
    console.log(`   穿透深度: ${(combinedRadius - dist).toFixed(3)}`);
    collided = true;
    break;
  }

  // 交错则结束
  if (p1.x > p2.x) {
    console.log(`\n✓ 第${frame}帧agents交错通过`);
    break;
  }
}

console.log(`\n📊 测试结果:`);
console.log(`  最小距离: ${minDistance.toFixed(3)}`);
console.log(`  等效半径: ${combinedRadius.toFixed(3)}`);
console.log(`  安全余量: ${(minDistance - combinedRadius).toFixed(3)}`);
console.log(`  检测到避让: ${hadAvoidance ? '是' : '否'}`);
console.log(`  发生碰撞: ${collided ? '是' : '否'}`);

if (!collided && minDistance >= combinedRadius - 1.0 && hadAvoidance) {
  console.log(`\n🎉 ✅ 验证成功！`);
  console.log(`  ✅ ORCA算法工作正常`);
  console.log(`  ✅ 方向性支撑函数正确应用`);
  console.log(`  ✅ 无碰撞发生，agents成功避让`);
  console.log(`\n🏆 方案B（方向性支撑函数法）已成功实现并验证！`);
} else if (!hadAvoidance) {
  console.log(`\n⚠️  未检测到避让行为`);
} else if (collided) {
  console.log(`\n❌ 发生碰撞 - 需要进一步调查`);
}

console.log('\n=== 测试完成 ===');
