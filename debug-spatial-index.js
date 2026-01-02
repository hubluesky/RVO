import { HashGrid2D, Vector2 } from './dist/rvo.js';

console.log('=== 空间索引测试 ===\n');

// 创建简单对象
const obj1 = {
  id: 1,
  position: new Vector2(-25, 0),
  radius: 10
};

const obj2 = {
  id: 2,
  position: new Vector2(25, 0),
  radius: 10
};

// 创建语义
const semantics = {
  getAABB: (obj) => ({
    min: { x: obj.position.x - obj.radius, y: obj.position.y - obj.radius },
    max: { x: obj.position.x + obj.radius, y: obj.position.y + obj.radius }
  }),
  getPosition: (obj) => obj.position,
  getRadius: (obj) => obj.radius
};

const grid = new HashGrid2D(semantics, { cellSize: 50 });

console.log('插入对象...');
const handle1 = grid.insert(obj1);
const handle2 = grid.insert(obj2);
console.log(`  handle1: ${handle1}`);
console.log(`  handle2: ${handle2}\n`);

// 测试查询
console.log('从(-25, 0)查询半径100:');
let count = 0;
grid.querySphere({x: -25, y: 0}, 100, (obj, distSq) => {
  count++;
  console.log(`  找到: id=${obj.id}, distSq=${distSq.toFixed(2)}, dist=${Math.sqrt(distSq).toFixed(2)}`);
});
console.log(`  总计: ${count}个对象\n`);

console.log('从(0, 0)查询半径100:');
count = 0;
grid.querySphere({x: 0, y: 0}, 100, (obj, distSq) => {
  count++;
  console.log(`  找到: id=${obj.id}, distSq=${distSq.toFixed(2)}, dist=${Math.sqrt(distSq).toFixed(2)}`);
});
console.log(`  总计: ${count}个对象\n`);

console.log('=== 测试完成 ===');
