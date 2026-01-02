/**
 * 形状碰撞检测测试 - 简单验证脚本
 *
 * 运行方式: node test-shape-distance.js
 */

// 导入构建后的模块
const module = await import('./dist/rvo.js');
const { ShapeDistance, ShapeSupport, CircleShape, OBBShape, Capsule2DShape } = module;

console.log('='.repeat(60));
console.log(' 形状碰撞检测系统验收测试');
console.log('='.repeat(60));
console.log();

// ==================== 正确性测试 ====================
console.log('【正确性测试】\n');

let passed = 0;
let failed = 0;

function test(name, fn) {
  try {
    const result = fn();
    if (result.passed) {
      passed++;
      console.log(`✓ ${name}`);
    } else {
      failed++;
      console.log(`✗ ${name}`);
      console.log(`  期望: ${result.expected}, 实际: ${result.actual}`);
    }
  } catch (error) {
    failed++;
    console.log(`✗ ${name} - 错误: ${error.message}`);
  }
}

// 创建测试形状
const circle1 = new CircleShape(1.0);
const obb1 = new OBBShape(1.0, 0.5);
const capsule1 = new Capsule2DShape(0.3, 1.0);

const pos0 = { x: 0, y: 0 };
const pos1 = { x: 3, y: 0 };

// 测试1: Circle-Circle 分离
test('Circle-Circle: 分离', () => {
  const distSq = ShapeDistance.distanceSq(circle1, pos0, 0, circle1, pos1, 0);
  const expected = 5; // centerDist² - (r1+r2)² = 9 - 4 = 5
  return {
    passed: Math.abs(distSq - expected) < 0.001,
    expected,
    actual: distSq
  };
});

// 测试2: Circle-Circle 接触
test('Circle-Circle: 接触', () => {
  const pos = { x: 2, y: 0 };
  const distSq = ShapeDistance.distanceSq(circle1, pos0, 0, circle1, pos, 0);
  const expected = 0;
  return {
    passed: Math.abs(distSq - expected) < 0.001,
    expected,
    actual: distSq
  };
});

// 测试3: Circle-Circle 重叠
test('Circle-Circle: 重叠', () => {
  const pos = { x: 1, y: 0 };
  const distSq = ShapeDistance.distanceSq(circle1, pos0, 0, circle1, pos, 0);
  const expected = -3; // 1 - 4 = -3
  return {
    passed: Math.abs(distSq - expected) < 0.001,
    expected,
    actual: distSq
  };
});

// 测试4: OBB-OBB 平行边缘 (之前的bug场景)
test('OBB-OBB: 平行边缘 (bug修复)', () => {
  const distSq = ShapeDistance.distanceSq(
    obb1, pos0, 0,
    obb1, { x: 2.5, y: 0 }, 0
  );
  const expected = 0.25; // (2.5 - 1 - 1)² = 0.25
  return {
    passed: Math.abs(distSq - expected) < 0.001,
    expected,
    actual: distSq
  };
});

// 测试5: OBB-OBB 碰撞
test('OBB-OBB: 碰撞检测', () => {
  const distSq = ShapeDistance.distanceSq(
    obb1, pos0, 0,
    obb1, { x: 1, y: 0 }, 0
  );
  return {
    passed: distSq < 0,
    expected: -1,
    actual: distSq
  };
});

// 测试6: OBB-OBB 刚好接触
test('OBB-OBB: 刚好接触', () => {
  const distSq = ShapeDistance.distanceSq(
    obb1, pos0, 0,
    obb1, { x: 2, y: 0 }, 0
  );
  const expected = 0;
  return {
    passed: Math.abs(distSq - expected) < 0.01,
    expected,
    actual: distSq
  };
});

// 测试7: OBB-Capsule 平行 (之前的采样bug)
test('OBB-Capsule: 平行于边 (精确算法)', () => {
  const distSq = ShapeDistance.distanceSq(
    obb1, pos0, 0,
    capsule1, { x: 0, y: 2 }, Math.PI / 2
  );
  const actualDist = Math.sqrt(Math.max(0, distSq));
  const expectedDist = 1.2; // 2 - 0.5 - 0.3
  return {
    passed: Math.abs(actualDist - expectedDist) < 0.05,
    expected: expectedDist,
    actual: actualDist
  };
});

// 测试8: OBB-Capsule 碰撞
test('OBB-Capsule: 碰撞', () => {
  const distSq = ShapeDistance.distanceSq(
    obb1, pos0, 0,
    capsule1, { x: 1, y: 0 }, 0
  );
  return {
    passed: distSq < 0,
    expected: -1,
    actual: distSq
  };
});

// 测试9: Circle-OBB
test('Circle-OBB: 分离', () => {
  const distSq = ShapeDistance.distanceSq(
    circle1, pos0, 0,
    obb1, { x: 3, y: 0 }, 0
  );
  const expected = 3; // 4 - 1
  return {
    passed: Math.abs(distSq - expected) < 0.001,
    expected,
    actual: distSq
  };
});

// 测试10: intersects 快速检测
test('intersects: OBB-OBB碰撞', () => {
  const result = ShapeDistance.intersects(
    obb1, pos0, 0,
    obb1, { x: 0.5, y: 0 }, 0
  );
  return {
    passed: result === true,
    expected: true,
    actual: result
  };
});

console.log();
console.log(`正确性测试结果: ${passed}/${passed + failed} 通过`);

if (failed > 0) {
  console.log(`\n⚠ 警告: 有 ${failed} 个测试失败！`);
} else {
  console.log('\n✓ 所有正确性测试通过！');
}

// ==================== 边缘情况回归测试 ====================
console.log();
console.log('【边缘情况回归测试】');
console.log();

// Bug场景1: OBB-OBB 平行边缘
{
  console.log('场景1: OBB-OBB 平行边缘 (之前只检查顶点导致错误)');
  const obbA = new OBBShape(2, 1);
  const obbB = new OBBShape(2, 1);
  const posA = { x: 0, y: 0 };
  const posB = { x: 5, y: 0 };

  const distSq = ShapeDistance.distanceSq(obbA, posA, 0, obbB, posB, 0);
  const dist = Math.sqrt(Math.max(0, distSq));
  const expectedDist = 1;

  console.log(`  期望距离: ${expectedDist}`);
  console.log(`  实际距离: ${dist.toFixed(4)}`);
  console.log(`  ${Math.abs(dist - expectedDist) < 0.01 ? '✓ 通过' : '✗ 失败'}`);
  console.log();
}

// Bug场景2: OBB-Capsule 采样遗漏
{
  console.log('场景2: OBB-Capsule 胶囊体平行于边 (之前采样遗漏)');
  const obb = new OBBShape(3, 1);  // 6x2矩形，y∈[-1,1]
  const capsule = new Capsule2DShape(0.2, 2);  // 半径0.2，半长2
  const obbPos = { x: 0, y: 0 };
  const capsulePos = { x: 0, y: 3.5 };  // 胶囊在OBB上方，轴线y∈[1.5,5.5]

  const distSq = ShapeDistance.distanceSq(obb, obbPos, 0, capsule, capsulePos, 0);
  const dist = Math.sqrt(Math.max(0, distSq));
  // OBB顶部y=1，胶囊轴线底部y=1.5，距离=0.5，减去radius=0.2，实际距离=0.3
  const expectedDist = 0.3;

  console.log(`  OBB顶部 y=1, 胶囊轴线底部 y=1.5`);
  console.log(`  期望距离: ${expectedDist}`);
  console.log(`  实际距离: ${dist.toFixed(4)}`);
  console.log(`  ${Math.abs(dist - expectedDist) < 0.01 ? '✓ 通过' : '✗ 失败'}`);
  console.log();
}

// Bug场景3: SAT穿透深度
{
  console.log('场景3: OBB-OBB SAT 穿透深度计算');
  const obbA = new OBBShape(1, 1);
  const obbB = new OBBShape(1, 1);
  const posA = { x: 0, y: 0 };
  const posB = { x: 1, y: 0 };

  const distSq = ShapeDistance.distanceSq(obbA, posA, 0, obbB, posB, 0);
  const expectedDistSq = -1;

  console.log(`  期望 distSq: ${expectedDistSq} (穿透)`);
  console.log(`  实际 distSq: ${distSq.toFixed(4)}`);
  console.log(`  ${distSq < 0 && Math.abs(distSq - expectedDistSq) < 0.1 ? '✓ 通过' : '✗ 失败'}`);
  console.log();
}

// ==================== 简单性能测试 ====================
console.log('【简单性能测试】');
console.log();

function perfTest(name, fn, iterations = 100000) {
  const start = performance.now();
  for (let i = 0; i < iterations; i++) {
    fn();
  }
  const end = performance.now();
  const time = end - start;
  const opsPerSec = (iterations / time * 1000).toFixed(0);
  console.log(`  ${name}: ${time.toFixed(2)}ms (${opsPerSec} ops/s)`);
}

perfTest('Circle-Circle distanceSq', () => {
  ShapeDistance.distanceSq(circle1, pos0, 0, circle1, pos1, 0);
});

perfTest('OBB-OBB distanceSq', () => {
  ShapeDistance.distanceSq(obb1, pos0, 0, obb1, pos1, Math.PI / 4);
});

perfTest('OBB-Capsule distanceSq', () => {
  ShapeDistance.distanceSq(obb1, pos0, 0, capsule1, { x: 0, y: 2 }, Math.PI / 3);
});

perfTest('intersects (OBB-OBB)', () => {
  ShapeDistance.intersects(obb1, pos0, 0, obb1, { x: 0.5, y: 0 }, 0);
});

console.log();
console.log('='.repeat(60));
console.log(' 验收测试完成');
console.log('='.repeat(60));
