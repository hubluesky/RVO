import { ShapeSupport, OBBShape, CircleShape } from './dist/rvo.js';

console.log('=== 等效半径计算调试 ===\n');

// 测试1: 圆形（基准测试）
{
  console.log('【测试1】Circle-Circle:');
  const c1 = new CircleShape(5);
  const c2 = new CircleShape(5);
  const relPos = { x: 100, y: 0 };

  const combined = ShapeSupport.getCombinedEquivalentRadius(c1, 0, c2, 0, relPos);
  console.log(`  组合半径: ${combined.toFixed(3)}`);
  console.log(`  期望值: 10.000`);
  console.log(`  ✓ ${combined === 10 ? '正确' : '错误'}\n`);
}

// 测试2: OBB水平对齐
{
  console.log('【测试2】OBB-OBB 水平对齐:');
  const obb1 = new OBBShape(8, 4);
  const obb2 = new OBBShape(8, 4);
  const relPos = { x: 100, y: 0 };  // 水平方向

  const combined = ShapeSupport.getCombinedEquivalentRadius(obb1, 0, obb2, 0, relPos);
  console.log(`  组合半径: ${combined.toFixed(3)}`);
  console.log(`  期望值: 16.000 (8+8)`);
  console.log(`  包围圆: ${(obb1.getBoundingRadius() + obb2.getBoundingRadius()).toFixed(3)}`);
  console.log(`  ✓ ${Math.abs(combined - 16) < 0.001 ? '正确' : '错误'}\n`);
}

// 测试3: OBB垂直对齐
{
  console.log('【测试3】OBB-OBB 垂直对齐:');
  const obb1 = new OBBShape(8, 4);
  const obb2 = new OBBShape(8, 4);
  const relPos = { x: 0, y: 100 };  // 垂直方向

  const combined = ShapeSupport.getCombinedEquivalentRadius(obb1, 0, obb2, 0, relPos);
  console.log(`  组合半径: ${combined.toFixed(3)}`);
  console.log(`  期望值: 8.000 (4+4)`);
  console.log(`  ✓ ${Math.abs(combined - 8) < 0.001 ? '正确' : '错误'}\n`);
}

// 测试4: OBB对角线
{
  console.log('【测试4】OBB-OBB 对角线:');
  const obb1 = new OBBShape(8, 4);
  const obb2 = new OBBShape(8, 4);
  const relPos = { x: 100, y: 100 };  // 45度

  const combined = ShapeSupport.getCombinedEquivalentRadius(obb1, 0, obb2, 0, relPos);
  console.log(`  组合半径: ${combined.toFixed(3)}`);
  // 期望值: 在45度角，两个OBB(8,4)的支撑距离各为 |8*cos45| + |4*sin45| = 8.485
  const expected = 2 * (8 * 0.707 + 4 * 0.707);
  console.log(`  期望值: ~${expected.toFixed(3)}`);
  console.log(`  ✓ ${Math.abs(combined - expected) < 0.1 ? '正确' : '错误'}\n`);
}

// 测试5: 旋转的OBB
{
  console.log('【测试5】OBB旋转45度:');
  const obb1 = new OBBShape(8, 4);
  const obb2 = new OBBShape(8, 4);
  const rotation = Math.PI / 4;  // 45度
  const relPos = { x: 100, y: 0 };  // 水平方向

  const combined = ShapeSupport.getCombinedEquivalentRadius(obb1, rotation, obb2, rotation, relPos);
  console.log(`  组合半径 (旋转45度): ${combined.toFixed(3)}`);
  console.log(`  无旋转时: 16.000`);
  console.log(`  旋转后应更大: ${combined > 16 ? '✓' : '✗'}\n`);
}

// 测试6: 零距离情况
{
  console.log('【测试6】零距离 (回退到包围圆):');
  const obb1 = new OBBShape(8, 4);
  const obb2 = new OBBShape(8, 4);
  const relPos = { x: 0, y: 0 };  // 零距离

  const combined = ShapeSupport.getCombinedEquivalentRadius(obb1, 0, obb2, 0, relPos);
  const expected = obb1.getBoundingRadius() + obb2.getBoundingRadius();
  console.log(`  组合半径: ${combined.toFixed(3)}`);
  console.log(`  包围圆和: ${expected.toFixed(3)}`);
  console.log(`  ✓ ${Math.abs(combined - expected) < 0.001 ? '正确' : '错误'}\n`);
}

// 测试7: 非常小的距离
{
  console.log('【测试7】极小距离 (接近零):');
  const obb1 = new OBBShape(8, 4);
  const obb2 = new OBBShape(8, 4);
  const relPos = { x: 0.0001, y: 0 };

  const combined = ShapeSupport.getCombinedEquivalentRadius(obb1, 0, obb2, 0, relPos);
  console.log(`  组合半径: ${combined.toFixed(3)}`);
  console.log(`  应接近水平值16.000: ${Math.abs(combined - 16) < 0.1 ? '✓' : '✗'}\n`);
}

console.log('=== 调试完成 ===');
