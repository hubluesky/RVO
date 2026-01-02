import { Simulator, Vector2, ShapeSupport, OBBShape, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== ORCA碰撞避让测试 ===\n');

const sim = new Simulator({
  agentIndex: new HashGrid2D(1000, 1000, 50),
  obstacleIndex: new RVOObstacleAdapter()
});

sim.initLayerMatrix([[1]]);

// 较近距离：确保会检测到邻居
const pos1 = new Vector2(-25, 0);
const pos2 = new Vector2(25, 0);
const halfWidth = 8;
const halfHeight = 4;

// 参数：layer, pos, halfWidth, halfHeight, rotation, maxSpeed, neighborDist, timeHorizon, maxNeighbors
const agent1 = sim.addOBBAgent(0, pos1, halfWidth, halfHeight, 0, 50, 100, 2.0, 10);
const agent2 = sim.addOBBAgent(0, pos2, halfWidth, halfHeight, 0, 50, 100, 2.0, 10);

console.log('初始配置:');
console.log(`  Agent1: pos=(${pos1.x}, ${pos1.y})`);
console.log(`  Agent2: pos=(${pos2.x}, ${pos2.y})`);
console.log(`  初始距离: ${Math.abs(pos2.x - pos1.x)}\n`);

// 计算等效半径
const obb = new OBBShape(halfWidth, halfHeight);
const relPos = { x: pos2.x - pos1.x, y: 0 };
const combinedRadius = ShapeSupport.getCombinedEquivalentRadius(
  obb, 0, obb, 0, relPos
);

console.log('等效半径: ' + combinedRadius.toFixed(3));
console.log('包围圆和: ' + (obb.getBoundingRadius() * 2).toFixed(3));
console.log('差异: ' + ((obb.getBoundingRadius() * 2 - combinedRadius) / combinedRadius * 100).toFixed(1) + '%\n');

console.log('开始模拟（相向移动，期待避让）...\n');

let minDistance = Infinity;
let hadNeighbor = false;

for (let frame = 0; frame < 50; frame++) {
  // 每帧设置期望速度
  sim.setAgentPrefVelocity(agent1, new Vector2(50, 0), 50);
  sim.setAgentPrefVelocity(agent2, new Vector2(-50, 0), 50);

  const p1 = sim.getAgentPosition(agent1);
  const p2 = sim.getAgentPosition(agent2);
  const v1 = sim.getAgentVelocity(agent1);
  const v2 = sim.getAgentVelocity(agent2);

  const dist = Math.sqrt((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2);
  minDistance = Math.min(minDistance, dist);

  const agent1Obj = sim.getAgent(agent1);
  const neighborCount = agent1Obj.agentNeighbors ? agent1Obj.agentNeighbors.length : 0;

  if (neighborCount > 0) {
    hadNeighbor = true;
  }

  if (frame % 10 === 0 || neighborCount > 0) {
    console.log(`帧${frame}: dist=${dist.toFixed(2)}, neighbors=${neighborCount}, v1=(${v1.x.toFixed(1)}, ${v1.y.toFixed(1)}), v2=(${v2.x.toFixed(1)}, ${v2.y.toFixed(1)})`);
  }

  // 检查碰撞
  if (dist < combinedRadius - 0.5) {
    console.log(`\n❌ 第${frame}帧碰撞！`);
    console.log(`   距离: ${dist.toFixed(3)}`);
    console.log(`   等效半径: ${combinedRadius.toFixed(3)}`);
    console.log(`   穿透: ${(combinedRadius - dist).toFixed(3)}`);
    break;
  }

  sim.doStep(0.1);

  // 如果交错，结束
  if (p1.x > p2.x) {
    console.log(`\n✓ 第${frame}帧交错通过`);
    break;
  }
}

console.log(`\n结果:`);
console.log(`  最小距离: ${minDistance.toFixed(3)}`);
console.log(`  等效半径: ${combinedRadius.toFixed(3)}`);
console.log(`  安全余量: ${(minDistance - combinedRadius).toFixed(3)}`);
console.log(`  检测到邻居: ${hadNeighbor ? '是' : '否'}`);

if (minDistance >= combinedRadius - 0.5) {
  console.log(`\n✅ 避让成功 - 使用方向性支撑函数的ORCA正常工作！`);
} else {
  console.log(`\n❌ 发生碰撞 - 需要调查`);
}

console.log('\n=== 测试完成 ===');
