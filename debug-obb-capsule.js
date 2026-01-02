/**
 * 调试 OBB-Capsule 场景2
 */

const module = await import('./dist/rvo.js');
const { ShapeDistance, OBBShape, Capsule2DShape } = module;

console.log('=== 调试 OBB-Capsule 场景2 ===\n');

// 场景2参数
const obb = new OBBShape(3, 1);  // halfWidth=3, halfHeight=1 (6x2矩形)
const capsule = new Capsule2DShape(0.2, 2);  // radius=0.2, halfLength=2
const obbPos = { x: 0, y: 0 };
const capsulePos = { x: 0, y: 1.5 };

console.log('OBB:');
console.log(`  center: (${obbPos.x}, ${obbPos.y})`);
console.log(`  halfWidth: ${obb.halfWidth}, halfHeight: ${obb.halfHeight}`);
console.log(`  size: ${obb.halfWidth * 2}x${obb.halfHeight * 2}`);
console.log(`  上边缘 y = ${obbPos.y + obb.halfHeight}`);
console.log();

console.log('Capsule:');
console.log(`  center: (${capsulePos.x}, ${capsulePos.y})`);
console.log(`  radius: ${capsule.radius}`);
console.log(`  halfLength: ${capsule.halfLength}`);
console.log(`  rotation: 0 (垂直)`);

// 胶囊体rotation=0时沿Y轴
// 端点: (x, y-halfLength) 到 (x, y+halfLength)
const ep1y = capsulePos.y - capsule.halfLength;
const ep2y = capsulePos.y + capsule.halfLength;
console.log(`  端点1: (${capsulePos.x}, ${ep1y})`);
console.log(`  端点2: (${capsulePos.x}, ${ep2y})`);
console.log(`  底部 y = ${ep1y} (考虑radius后: ${ep1y - capsule.radius})`);
console.log();

console.log('理论计算:');
const obbTop = obbPos.y + obb.halfHeight;  // 1
const capsuleBottom = ep1y - capsule.radius;  // -0.5 - 0.2 = -0.7
console.log(`  OBB顶部 y = ${obbTop}`);
console.log(`  Capsule底部 y = ${capsuleBottom}`);

// 实际上，胶囊轴线底端是 y=-0.5，离OBB顶部(y=1)的距离是1.5
// 减去capsule radius=0.2
// 实际距离应该是: 1.5 - 0.2 = 1.3
console.log();
console.log('重新计算:');
console.log(`  胶囊轴线下端点 y = ${ep1y}`);
console.log(`  OBB顶部 y = ${obbTop}`);
console.log(`  轴线到OBB距离 = ${Math.abs(ep1y - obbTop)}`);
console.log(`  实际距离 = 轴线距离 - capsule.radius = ${Math.abs(ep1y - obbTop)} - ${capsule.radius} = ${Math.abs(ep1y - obbTop) - capsule.radius}`);
console.log();

const distSq = ShapeDistance.distanceSq(obb, obbPos, 0, capsule, capsulePos, 0);
const dist = Math.sqrt(Math.max(0, distSq));

console.log('实际测试结果:');
console.log(`  distSq = ${distSq}`);
console.log(`  dist = ${dist}`);
console.log();

// 期望值应该是多少？
// 等等，让我重新理解场景
// OBB: center(0,0), halfWidth=3, halfHeight=1
//      范围: x∈[-3,3], y∈[-1,1]
// Capsule: center(0, 1.5), rotation=0
//      胶囊rotation=0时，沿Y轴
//      端点: (0, 1.5-2)=(0,-0.5) 到 (0, 1.5+2)=(0,3.5)
//      半径: 0.2

// 胶囊轴线从(0,-0.5)到(0,3.5)
// OBB从y=-1到y=1
// 轴线下端-0.5在OBB内部(y∈[-1,1])
// 这是碰撞！

console.log('错误分析:');
console.log(`  胶囊轴线范围: y ∈ [${ep1y}, ${ep2y}]`);
console.log(`  OBB范围: y ∈ [${obbPos.y - obb.halfHeight}, ${obbPos.y + obb.halfHeight}]`);
console.log(`  轴线下端 ${ep1y} 在 OBB 范围内? ${ep1y >= -1 && ep1y <= 1}`);
console.log(`  这应该是碰撞情况！`);
console.log();

// 重新设计场景：让胶囊完全在OBB上方
const capsulePos2 = { x: 0, y: 3.5 };  // 更高的位置
const ep1y2 = capsulePos2.y - capsule.halfLength;  // 3.5 - 2 = 1.5
const ep2y2 = capsulePos2.y + capsule.halfLength;  // 3.5 + 2 = 5.5

console.log('修正后的场景:');
console.log(`  Capsule center: (0, ${capsulePos2.y})`);
console.log(`  胶囊轴线范围: y ∈ [${ep1y2}, ${ep2y2}]`);
console.log(`  OBB顶部 y = ${obbTop}`);
console.log(`  轴线到OBB距离 = ${ep1y2 - obbTop}`);
console.log(`  实际距离 = ${ep1y2 - obbTop - capsule.radius}`);

const distSq2 = ShapeDistance.distanceSq(obb, obbPos, 0, capsule, capsulePos2, 0);
const dist2 = Math.sqrt(Math.max(0, distSq2));

console.log(`  distSq = ${distSq2}`);
console.log(`  dist = ${dist2}`);
console.log(`  期望 = ${ep1y2 - obbTop - capsule.radius}`);
