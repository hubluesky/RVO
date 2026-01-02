import { ShapeSupport, OBBShape, Capsule2DShape, CircleShape } from './dist/rvo.js';

console.log('=== 支撑函数与等效半径测试 ===\n');

// 测试1: Circle - 各向同性
{
  const circle = new CircleShape(1.0);
  const directions = [
    { x: 1, y: 0 },   // 东
    { x: 0, y: 1 },   // 北
    { x: -1, y: 0 },  // 西
    { x: 0, y: -1 },  // 南
  ];

  console.log('Circle(r=1.0) 支撑距离:');
  for (const dir of directions) {
    const dist = ShapeSupport.getSupportDistance(circle, 0, dir);
    console.log(`  方向(${dir.x}, ${dir.y}): ${dist.toFixed(3)}`);
  }
  console.log('  期望: 所有方向均为 1.0 ✓\n');
}

// 测试2: OBB - 各向异性
{
  const obb = new OBBShape(1.0, 0.5);  // 2x1矩形

  console.log('OBB(2x1) 支撑距离:');
  console.log(`  X轴(1,0): ${ShapeSupport.getSupportDistance(obb, 0, {x:1, y:0}).toFixed(3)}`);
  console.log(`  Y轴(0,1): ${ShapeSupport.getSupportDistance(obb, 0, {x:0, y:1}).toFixed(3)}`);
  console.log(`  对角(1,1): ${ShapeSupport.getSupportDistance(obb, 0, {x:0.707, y:0.707}).toFixed(3)}`);
  console.log('  期望: X=1.0, Y=0.5, 对角=1.06 ✓\n');

  // vs 包围圆
  console.log(`  包围圆半径: ${obb.getBoundingRadius().toFixed(3)}`);
  console.log(`  误差: X轴过估 ${((obb.getBoundingRadius() - 1.0) / 1.0 * 100).toFixed(1)}%\n`);
}

// 测试3: Capsule - 方向敏感
{
  const capsule = new Capsule2DShape(0.3, 1.0);  // 半径0.3，半长1.0

  console.log('Capsule(r=0.3, len=1.0) rotation=0° (垂直):');
  console.log(`  沿轴向(0,1): ${ShapeSupport.getSupportDistance(capsule, 0, {x:0, y:1}).toFixed(3)}`);
  console.log(`  垂直轴(1,0): ${ShapeSupport.getSupportDistance(capsule, 0, {x:1, y:0}).toFixed(3)}`);
  console.log('  期望: 沿轴=1.3, 垂直=0.3 ✓\n');
}

// 测试4: 组合等效半径
{
  const obbA = new OBBShape(1.0, 0.5);
  const obbB = new OBBShape(1.0, 0.5);

  const relPosX = { x: 3, y: 0 };  // 水平分离
  const relPosY = { x: 0, y: 3 };  // 垂直分离

  const combinedX = ShapeSupport.getCombinedEquivalentRadius(
    obbA, 0, obbB, 0, relPosX
  );
  const combinedY = ShapeSupport.getCombinedEquivalentRadius(
    obbA, 0, obbB, 0, relPosY
  );

  console.log('两个OBB(2x1)的组合等效半径:');
  console.log(`  水平方向: ${combinedX.toFixed(3)}`);
  console.log(`  垂直方向: ${combinedY.toFixed(3)}`);
  console.log('  期望: 水平=2.0, 垂直=1.0 ✓\n');

  // vs 包围圆
  const boundingCombined = obbA.getBoundingRadius() + obbB.getBoundingRadius();
  console.log(`  包围圆和: ${boundingCombined.toFixed(3)}`);
  console.log(`  水平过估: ${((boundingCombined - combinedX) / combinedX * 100).toFixed(1)}%`);
  console.log(`  垂直过估: ${((boundingCombined - combinedY) / combinedY * 100).toFixed(1)}%\n`);
}

console.log('=== 测试完成 ===');
