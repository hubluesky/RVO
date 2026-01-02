import { Simulator, Vector2, ShapeSupport, OBBShape, HashGrid2D, RVOObstacleAdapter } from './dist/rvo.js';

console.log('=== OBB避让行为测试 ===\n');

// 创建场景：两个OBB有足够空间绕行
const sim = new Simulator({
  agentIndex: new HashGrid2D(1000, 1000, 50),
  obstacleIndex: new RVOObstacleAdapter()
});

// 定义layer - layer 0可以与所有layer交互
sim.initLayerMatrix([[1]]);

// 创建两个OBB agent，位置稍微错开
const pos1 = new Vector2(-80, -10);  // 左下
const pos2 = new Vector2(80, 10);    // 右上
const halfWidth = 8;
const halfHeight = 4;

const agent1 = sim.addOBBAgent(0, pos1, halfWidth, halfHeight, 0, 50, 1, 1, 10);
const agent2 = sim.addOBBAgent(0, pos2, halfWidth, halfHeight, 0, 50, 1, 1, 10);

console.log('初始配置:');
console.log(`  Agent1: pos=(${pos1.x}, ${pos1.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  Agent2: pos=(${pos2.x}, ${pos2.y}), OBB(${halfWidth*2}x${halfHeight*2})`);
console.log(`  Y轴偏移: ${Math.abs(pos2.y - pos1.y)}\n`);

// 设置目标：交叉移动
sim.setAgentPrefVelocity(agent1, new Vector2(80, 10), 50);   // 向右上
sim.setAgentPrefVelocity(agent2, new Vector2(-80, -10), 50); // 向左下

console.log('开始模拟（200帧）...\n');

let minDistance = Infinity;
const timeStep = 0.1;

for (let frame = 0; frame < 200; frame++) {
  sim.doStep(timeStep);

  const p1 = sim.getAgentPosition(agent1);
  const p2 = sim.getAgentPosition(agent2);
  const v1 = sim.getAgentVelocity(agent1);
  const v2 = sim.getAgentVelocity(agent2);

  const dist = Math.sqrt((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2);
  minDistance = Math.min(minDistance, dist);

  // 计算等效半径
  const relPos = { x: p2.x - p1.x, y: p2.y - p1.y };
  const obb = new OBBShape(halfWidth, halfHeight);
  const rot1 = sim.getAgent(agent1).rotation;
  const rot2 = sim.getAgent(agent2).rotation;
  const combinedRadius = ShapeSupport.getCombinedEquivalentRadius(
    obb, rot1,
    obb, rot2,
    relPos
  );

  // 每20帧打印一次状态
  if (frame % 20 === 0) {
    console.log(`帧${frame}:`);
    console.log(`  距离: ${dist.toFixed(2)}, 等效半径: ${combinedRadius.toFixed(2)}`);
    console.log(`  v1=(${v1.x.toFixed(1)}, ${v1.y.toFixed(1)}), |v1|=${Math.sqrt(v1.x**2 + v1.y**2).toFixed(1)}`);
    console.log(`  v2=(${v2.x.toFixed(1)}, ${v2.y.toFixed(1)}), |v2|=${Math.sqrt(v2.x**2 + v2.y**2).toFixed(1)}`);

    if (dist < combinedRadius + 1) {
      console.log(`  ⚠️  接近最小距离！`);
    }
  }

  // 检查碰撞
  if (dist < combinedRadius - 0.5) {
    console.log(`\n❌ 第${frame}帧发生碰撞!`);
    console.log(`   实际距离: ${dist.toFixed(3)}`);
    console.log(`   等效半径: ${combinedRadius.toFixed(3)}`);
    console.log(`   穿透深度: ${(combinedRadius - dist).toFixed(3)}`);
    break;
  }
}

console.log(`\n最小距离: ${minDistance.toFixed(3)}`);

const obb = new OBBShape(halfWidth, halfHeight);
const avgCombinedRadius = halfWidth * 2; // 近似
if (minDistance >= avgCombinedRadius - 1) {
  console.log('✅ 避让成功 - 保持安全距离');
} else {
  console.log('⚠️  最小距离过小');
}

console.log('\n=== 测试完成 ===');
