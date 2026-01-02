import { Simulator, Vector2, ShapeSupport, OBBShape, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== OBB重叠问题诊断 ===\n');

// 创建简单场景：两个OBB相向移动
const sim = new Simulator({
  agentIndex: new HashGrid2D(1000, 1000, 50),
  obstacleIndex: new RVOObstacleAdapter()
});

// 创建两个OBB agent
const pos1 = new Vector2(-50, 0);
const pos2 = new Vector2(50, 0);
const halfWidth = 8;
const halfHeight = 4;

const agent1 = sim.addOBBAgent(0, pos1, halfWidth, halfHeight, 0, 50, 1, 1, 10);
const agent2 = sim.addOBBAgent(0, pos2, halfWidth, halfHeight, 0, 50, 1, 1, 10);

console.log('初始配置:');
console.log(`  Agent1: pos=(${pos1.x}, ${pos1.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  Agent2: pos=(${pos2.x}, ${pos2.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  初始距离: ${Math.abs(pos2.x - pos1.x)}\n`);

// 测试等效半径计算
const relPos = new Vector2(pos2.x - pos1.x, pos2.y - pos1.y);
const obb1 = new OBBShape(halfWidth, halfHeight);
const obb2 = new OBBShape(halfWidth, halfHeight);

const combinedRadius = ShapeSupport.getCombinedEquivalentRadius(
  obb1, 0,
  obb2, 0,
  relPos
);

console.log('等效半径计算:');
console.log(`  水平方向组合半径: ${combinedRadius.toFixed(3)}`);
console.log(`  期望值: ${(halfWidth * 2).toFixed(3)}`);
console.log(`  使用包围圆: ${(obb1.getBoundingRadius() + obb2.getBoundingRadius()).toFixed(3)}\n`);

// 设置目标：相向移动
sim.setAgentPrefVelocity(agent1, new Vector2(50, 0), 50);
sim.setAgentPrefVelocity(agent2, new Vector2(-50, 0), 50);

console.log('开始模拟（100帧）...\n');

let hasOverlap = false;
const timeStep = 0.1;

for (let frame = 0; frame < 100; frame++) {
  sim.doStep(timeStep);

  const p1 = sim.getAgentPosition(agent1);
  const p2 = sim.getAgentPosition(agent2);
  const v1 = sim.getAgentVelocity(agent1);
  const v2 = sim.getAgentVelocity(agent2);

  const dist = Math.sqrt((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2);
  const minDist = combinedRadius;

  // 每10帧打印一次状态
  if (frame % 10 === 0) {
    console.log(`帧${frame}: dist=${dist.toFixed(2)}, v1=(${v1.x.toFixed(1)}, ${v1.y.toFixed(1)}), v2=(${v2.x.toFixed(1)}, ${v2.y.toFixed(1)})`);
  }

  // 检查重叠
  if (dist < minDist) {
    console.log(`\n❌ 第${frame}帧发生重叠!`);
    console.log(`   实际距离: ${dist.toFixed(3)}`);
    console.log(`   最小距离: ${minDist.toFixed(3)}`);
    console.log(`   重叠深度: ${(minDist - dist).toFixed(3)}`);
    console.log(`   位置: p1=(${p1.x.toFixed(2)}, ${p1.y.toFixed(2)}), p2=(${p2.x.toFixed(2)}, ${p2.y.toFixed(2)})`);
    hasOverlap = true;
    break;
  }

  // 如果已经交错，停止
  if (p1.x > p2.x) {
    console.log(`\n✓ 第${frame}帧：agents已交错通过，测试结束`);
    break;
  }
}

if (!hasOverlap) {
  console.log('\n✅ 100帧无重叠 - ORCA修复成功！');
} else {
  console.log('\n需要进一步调试...');
}

console.log('\n=== 诊断完成 ===');
