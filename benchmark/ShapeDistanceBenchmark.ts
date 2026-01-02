/**
 * 形状碰撞检测 Benchmark
 *
 * 测试内容：
 * 1. 数学正确性验证（边缘情况）
 * 2. 性能测试
 * 3. 之前bug场景的回归测试
 */

import { BenchmarkRunner } from './BenchmarkRunner';
import { ShapeDistance } from '../src/algorithms/ShapeDistance';
import { ShapeSupport } from '../src/algorithms/ShapeSupport';
import { CircleShape } from '../src/shapes/Circle';
import { OBBShape } from '../src/shapes/OBB';
import { Capsule2DShape } from '../src/shapes/Capsule2D';
import { Vec2 } from '../packages/core/src/primitives/Vector2';

// ==================== 测试数据 ====================

// 形状实例
const circle1 = new CircleShape(1.0);
const circle2 = new CircleShape(0.5);
const obb1 = new OBBShape(1.0, 0.5);     // 2x1 矩形
const obb2 = new OBBShape(0.5, 1.0);     // 1x2 矩形
const capsule1 = new Capsule2DShape(0.3, 1.0);  // 半径0.3，半长1.0
const capsule2 = new Capsule2DShape(0.5, 0.5);  // 半径0.5，半长0.5

// 位置
const pos0 = { x: 0, y: 0 };
const pos1 = { x: 3, y: 0 };
const pos2 = { x: 0, y: 2 };
const pos3 = { x: 2, y: 2 };

// ==================== 正确性测试 ====================

interface CorrectnessTest {
  name: string;
  test: () => { passed: boolean; expected: number; actual: number; tolerance?: number };
}

const correctnessTests: CorrectnessTest[] = [
  // ===== Circle-Circle =====
  // 注意: distanceSq 返回 centerDistSq - combinedRadius²
  // 正值表示分离，负值表示穿透
  {
    name: 'Circle-Circle: 分离',
    test: () => {
      const distSq = ShapeDistance.distanceSq(circle1, pos0, 0, circle1, pos1, 0);
      // centerDist = 3, combinedRadius = 2
      // distSq = 9 - 4 = 5
      const expected = 5;
      return { passed: Math.abs(distSq - expected) < 0.001, expected, actual: distSq };
    }
  },
  {
    name: 'Circle-Circle: 接触',
    test: () => {
      const pos = { x: 2, y: 0 };
      const distSq = ShapeDistance.distanceSq(circle1, pos0, 0, circle1, pos, 0);
      // centerDist = 2, combinedRadius = 2
      // distSq = 4 - 4 = 0
      const expected = 0;
      return { passed: Math.abs(distSq - expected) < 0.001, expected, actual: distSq };
    }
  },
  {
    name: 'Circle-Circle: 重叠',
    test: () => {
      const pos = { x: 1, y: 0 };
      const distSq = ShapeDistance.distanceSq(circle1, pos0, 0, circle1, pos, 0);
      // centerDist = 1, combinedRadius = 2
      // distSq = 1 - 4 = -3
      const expected = -3;
      return { passed: Math.abs(distSq - expected) < 0.001, expected, actual: distSq };
    }
  },

  // ===== OBB-OBB: 之前的bug场景 =====
  {
    name: 'OBB-OBB: 平行边缘（之前bug场景）',
    test: () => {
      // 两个OBB水平放置，边缘平行
      // OBB1 在 (0,0)，halfWidth=1, halfHeight=0.5
      // OBB2 在 (2.5,0)，halfWidth=1, halfHeight=0.5
      // 最短距离在边-边之间: 2.5 - 1 - 1 = 0.5
      const distSq = ShapeDistance.distanceSq(
        obb1, pos0, 0,
        obb1, { x: 2.5, y: 0 }, 0
      );
      const expected = 0.5 * 0.5; // 0.25
      return { passed: Math.abs(distSq - expected) < 0.001, expected, actual: distSq };
    }
  },
  {
    name: 'OBB-OBB: 边-边最短距离',
    test: () => {
      // 两个OBB成45度角，边缘接近
      const obbA = new OBBShape(1, 1);
      const obbB = new OBBShape(1, 1);
      // OBB A 在 (0,0)，旋转0度
      // OBB B 在 (3,0)，旋转45度
      const distSq = ShapeDistance.distanceSq(
        obbA, pos0, 0,
        obbB, { x: 3, y: 0 }, Math.PI / 4
      );
      // 手动计算：OBB A 右边缘 x=1
      // OBB B 在45度旋转后，最左边点约在 3 - sqrt(2) ≈ 1.586
      // 距离约 0.586
      const actualDist = Math.sqrt(Math.max(0, distSq));
      return {
        passed: distSq > 0 && actualDist > 0.4 && actualDist < 0.8,
        expected: 0.586,
        actual: actualDist,
        tolerance: 0.2
      };
    }
  },
  {
    name: 'OBB-OBB: 碰撞检测（SAT）',
    test: () => {
      // 两个OBB重叠
      const distSq = ShapeDistance.distanceSq(
        obb1, pos0, 0,
        obb1, { x: 1, y: 0 }, 0
      );
      // 重叠，distSq 应该是负值
      return { passed: distSq < 0, expected: -1, actual: distSq };
    }
  },
  {
    name: 'OBB-OBB: 刚好接触',
    test: () => {
      // OBB1 右边缘 x=1，OBB2 左边缘 x=2 (center at 3)
      // 距离 = 0
      const distSq = ShapeDistance.distanceSq(
        obb1, pos0, 0,
        obb1, { x: 2, y: 0 }, 0
      );
      const expected = 0;
      return { passed: Math.abs(distSq - expected) < 0.01, expected, actual: distSq };
    }
  },

  // ===== OBB-Capsule: 之前的采样bug场景 =====
  {
    name: 'OBB-Capsule: 胶囊体平行于OBB边（分离）',
    test: () => {
      // 胶囊体在OBB上方，轴线与OBB边平行（水平放置）
      // OBB: center (0,0), halfWidth=1, halfHeight=0.5, 上边缘 y=0.5
      // Capsule: center (0, 2), halfLength=1, radius=0.3, 水平放置(rotation=PI/2)
      //          轴线端点 (-1, 2) 和 (1, 2)
      //          离OBB最近点的距离 = 2 - 0.5 = 1.5
      //          考虑radius后: 1.5 - 0.3 = 1.2
      //          distSq = 1.2² = 1.44
      const distSq = ShapeDistance.distanceSq(
        obb1, pos0, 0,
        capsule1, { x: 0, y: 2 }, Math.PI / 2
      );
      const expectedDist = 1.2;
      const actualDist = Math.sqrt(Math.max(0, distSq));
      return {
        passed: Math.abs(actualDist - expectedDist) < 0.05,
        expected: expectedDist,
        actual: actualDist
      };
    }
  },
  {
    name: 'OBB-Capsule: 胶囊体垂直于OBB边',
    test: () => {
      // 胶囊体垂直放置在OBB右边
      // OBB: halfWidth=1, 右边缘 x=1
      // Capsule: center (2.5, 0), halfLength=1, radius=0.3
      //          轴线端点 (2.5, 1) 和 (2.5, -1)
      //          离OBB右边缘距离 = 2.5 - 1 = 1.5
      //          考虑radius后: 1.5 - 0.3 = 1.2
      const distSq = ShapeDistance.distanceSq(
        obb1, pos0, 0,
        capsule1, { x: 2.5, y: 0 }, 0
      );
      const expectedDist = 1.2;
      const actualDist = Math.sqrt(Math.max(0, distSq));
      return {
        passed: Math.abs(actualDist - expectedDist) < 0.05,
        expected: expectedDist,
        actual: actualDist
      };
    }
  },
  {
    name: 'OBB-Capsule: 碰撞',
    test: () => {
      // 胶囊体与OBB重叠
      // Capsule center at (1, 0), 轴线端点 (1, 1) 和 (1, -1)
      // OBB右边缘 x=1，所以轴线刚好在边缘
      // 加上radius=0.3，肯定碰撞
      const distSq = ShapeDistance.distanceSq(
        obb1, pos0, 0,
        capsule1, { x: 1, y: 0 }, 0
      );
      // 应该返回负值（碰撞）
      return { passed: distSq < 0, expected: -1, actual: distSq };
    }
  },

  // ===== Capsule-Capsule =====
  {
    name: 'Capsule-Capsule: 平行分离',
    test: () => {
      // 两个胶囊体平行放置
      const distSq = ShapeDistance.distanceSq(
        capsule1, pos0, 0,
        capsule1, { x: 0, y: 2 }, 0
      );
      // 轴线距离 = 2, 实际距离 = 2 - 0.3 - 0.3 = 1.4
      const expectedDist = 1.4;
      const actualDist = Math.sqrt(Math.max(0, distSq));
      return {
        passed: Math.abs(actualDist - expectedDist) < 0.01,
        expected: expectedDist,
        actual: actualDist
      };
    }
  },
  {
    name: 'Capsule-Capsule: 交叉',
    test: () => {
      // 两个胶囊体交叉（一个水平一个垂直）
      const distSq = ShapeDistance.distanceSq(
        capsule1, pos0, 0,
        capsule1, pos0, Math.PI / 2
      );
      // 交叉点在原点，距离 = 0 - 0.3 - 0.3 = -0.6（重叠）
      return { passed: distSq < 0, expected: -1, actual: distSq };
    }
  },

  // ===== Circle-OBB =====
  {
    name: 'Circle-OBB: 分离',
    test: () => {
      const distSq = ShapeDistance.distanceSq(
        circle1, pos0, 0,
        obb1, { x: 3, y: 0 }, 0
      );
      // 圆心(0,0)到OBB(center 3,0, halfWidth 1)最近点(2,0)
      // 点到最近点距离 = 2
      // distSq = pointDistSq - radius² = 4 - 1 = 3
      const expected = 3;
      return { passed: Math.abs(distSq - expected) < 0.001, expected, actual: distSq };
    }
  },

  // ===== Circle-Capsule =====
  {
    name: 'Circle-Capsule: 分离',
    test: () => {
      // capsule1: radius=0.3, halfLength=1.0, 沿Y轴
      // 当rotation=0时，端点在 (3, -1) 和 (3, 1)
      // 圆心(0,0)到胶囊轴线最近点(3,0)距离 = 3
      // 轴线距离² = 9, combinedRadius = 1 + 0.3 = 1.3
      // distSq = 9 - 1.69 = 7.31
      const distSq = ShapeDistance.distanceSq(
        circle1, pos0, 0,
        capsule1, { x: 3, y: 0 }, 0
      );
      const expected = 9 - 1.3 * 1.3; // 7.31
      return {
        passed: Math.abs(distSq - expected) < 0.01,
        expected,
        actual: distSq
      };
    }
  },

  // ===== MTV测试 =====
  {
    name: 'MTV: Circle-Circle碰撞方向',
    test: () => {
      const mtv = ShapeSupport.computeMTV(
        circle1, pos0, 0,
        circle1, { x: 1.5, y: 0 }, 0
      );
      // 应该碰撞，方向指向右边
      const correctDir = mtv.colliding && mtv.directionX > 0.9;
      return {
        passed: correctDir,
        expected: 1,
        actual: mtv.directionX
      };
    }
  },
  {
    name: 'MTV: OBB-OBB穿透深度',
    test: () => {
      const mtv = ShapeSupport.computeMTV(
        obb1, pos0, 0,
        obb1, { x: 1.5, y: 0 }, 0
      );
      // OBB1 右边缘 x=1，OBB2 左边缘 x=0.5
      // 穿透深度 = 1 - 0.5 = 0.5
      const expectedPen = 0.5;
      return {
        passed: mtv.colliding && Math.abs(mtv.penetration - expectedPen) < 0.01,
        expected: expectedPen,
        actual: mtv.penetration
      };
    }
  }
];

/**
 * 运行正确性测试
 */
export function runCorrectnessTests(runner: BenchmarkRunner): void {
  runner.suite('形状碰撞检测 - 正确性验证');

  let passed = 0;
  let failed = 0;

  for (const test of correctnessTests) {
    const result = test.test();
    if (result.passed) {
      passed++;
      console.log(`  ✓ ${test.name}`);
    } else {
      failed++;
      const tolerance = result.tolerance ? ` (tolerance: ${result.tolerance})` : '';
      console.log(`  ✗ ${test.name}`);
      console.log(`    期望: ${result.expected}${tolerance}, 实际: ${result.actual}`);
    }
  }

  console.log(`\n正确性测试结果: ${passed}/${passed + failed} 通过`);
  if (failed > 0) {
    console.log(`⚠ 有 ${failed} 个测试失败！`);
  } else {
    console.log(`✓ 所有正确性测试通过！`);
  }
}

/**
 * 运行性能测试
 */
export function runPerformanceTests(runner: BenchmarkRunner): void {
  runner.suite('形状碰撞检测 - 性能测试');

  // 准备测试数据
  const shapes = [circle1, obb1, capsule1];
  const positions = [pos0, pos1, pos2, pos3];
  const rotations = [0, Math.PI / 4, Math.PI / 2];

  // Circle-Circle 性能
  runner.bench('Circle-Circle distanceSq', () => {
    ShapeDistance.distanceSq(circle1, pos0, 0, circle2, pos1, 0);
  }, { iterations: 100000 });

  // OBB-OBB 性能（包含SAT + 边-边）
  runner.bench('OBB-OBB distanceSq (完整算法)', () => {
    ShapeDistance.distanceSq(obb1, pos0, 0, obb2, pos1, Math.PI / 4);
  }, { iterations: 100000 });

  // OBB-OBB 碰撞情况
  runner.bench('OBB-OBB distanceSq (碰撞)', () => {
    ShapeDistance.distanceSq(obb1, pos0, 0, obb2, { x: 0.5, y: 0 }, 0);
  }, { iterations: 100000 });

  // OBB-Capsule 性能（精确线段-边计算）
  runner.bench('OBB-Capsule distanceSq (精确算法)', () => {
    ShapeDistance.distanceSq(obb1, pos0, 0, capsule1, pos2, Math.PI / 3);
  }, { iterations: 100000 });

  // Capsule-Capsule 性能
  runner.bench('Capsule-Capsule distanceSq', () => {
    ShapeDistance.distanceSq(capsule1, pos0, 0, capsule2, pos3, Math.PI / 4);
  }, { iterations: 100000 });

  // Circle-OBB 性能
  runner.bench('Circle-OBB distanceSq', () => {
    ShapeDistance.distanceSq(circle1, pos0, 0, obb1, pos1, Math.PI / 4);
  }, { iterations: 100000 });

  // Circle-Capsule 性能
  runner.bench('Circle-Capsule distanceSq', () => {
    ShapeDistance.distanceSq(circle1, pos0, 0, capsule1, pos2, 0);
  }, { iterations: 100000 });

  // 快速碰撞检测
  runner.bench('intersects (OBB-OBB)', () => {
    ShapeDistance.intersects(obb1, pos0, 0, obb2, { x: 0.5, y: 0 }, 0);
  }, { iterations: 100000 });

  // Support函数性能
  runner.bench('getSupportDistance (OBB)', () => {
    ShapeSupport.getSupportDistance(obb1, Math.PI / 4, { x: 1, y: 0 });
  }, { iterations: 100000 });

  // 等效半径
  runner.bench('getCombinedEquivalentRadius', () => {
    ShapeSupport.getCombinedEquivalentRadius(obb1, 0, capsule1, Math.PI / 4, pos1);
  }, { iterations: 100000 });

  // MTV计算
  runner.bench('computeMTV (OBB-OBB)', () => {
    ShapeSupport.computeMTV(obb1, pos0, 0, obb2, { x: 0.5, y: 0 }, 0);
  }, { iterations: 100000 });
}

/**
 * 运行边缘情况回归测试
 */
export function runEdgeCaseTests(runner: BenchmarkRunner): void {
  runner.suite('形状碰撞检测 - 边缘情况回归测试');

  console.log('\n--- 之前bug场景回归测试 ---\n');

  // Bug 1: OBB-OBB 只检查顶点
  {
    console.log('场景1: OBB-OBB平行边缘（之前只检查顶点导致错误）');

    // 创建两个水平放置的OBB，边缘平行
    const obbA = new OBBShape(2, 1);  // 4x2 矩形
    const obbB = new OBBShape(2, 1);  // 4x2 矩形

    // 放置OBB B在OBB A右边，只有边缘接近
    const posA = { x: 0, y: 0 };
    const posB = { x: 5, y: 0 };

    const distSq = ShapeDistance.distanceSq(obbA, posA, 0, obbB, posB, 0);
    const dist = Math.sqrt(Math.max(0, distSq));

    // 正确距离: 5 - 2 - 2 = 1
    const expectedDist = 1;

    console.log(`  OBB A: center(0,0), size(4x2)`);
    console.log(`  OBB B: center(5,0), size(4x2)`);
    console.log(`  期望距离: ${expectedDist}`);
    console.log(`  实际距离: ${dist.toFixed(4)}`);
    console.log(`  ${Math.abs(dist - expectedDist) < 0.01 ? '✓ 通过' : '✗ 失败'}\n`);
  }

  // Bug 2: OBB-Capsule 采样遗漏
  {
    console.log('场景2: OBB-Capsule胶囊体平行于边（之前采样遗漏）');

    // OBB
    const obb = new OBBShape(3, 1);  // 6x2 矩形

    // 长胶囊体平行放置在OBB上方
    const capsule = new Capsule2DShape(0.2, 2);  // 半径0.2，半长2（总长4）

    const obbPos = { x: 0, y: 0 };
    const capsulePos = { x: 0, y: 1.5 };  // 胶囊中心在OBB上方1.5

    // 胶囊底部 = 1.5 - 0.2 = 1.3
    // OBB顶部 = 1
    // 距离 = 1.3 - 1 = 0.3
    const distSq = ShapeDistance.distanceSq(obb, obbPos, 0, capsule, capsulePos, 0);
    const dist = Math.sqrt(Math.max(0, distSq));

    const expectedDist = 0.3;

    console.log(`  OBB: center(0,0), size(6x2), 顶部y=1`);
    console.log(`  Capsule: center(0,1.5), radius=0.2, halfLength=2`);
    console.log(`  胶囊底部 y = 1.5 - 0.2 = 1.3`);
    console.log(`  期望距离: ${expectedDist}`);
    console.log(`  实际距离: ${dist.toFixed(4)}`);
    console.log(`  ${Math.abs(dist - expectedDist) < 0.01 ? '✓ 通过' : '✗ 失败'}\n`);
  }

  // Bug 3: SAT穿透深度
  {
    console.log('场景3: OBB-OBB SAT穿透深度计算');

    const obbA = new OBBShape(1, 1);
    const obbB = new OBBShape(1, 1);

    const posA = { x: 0, y: 0 };
    const posB = { x: 1, y: 0 };  // 50%重叠

    const distSq = ShapeDistance.distanceSq(obbA, posA, 0, obbB, posB, 0);

    // 穿透深度 = 1（各自的halfWidth之和减去中心距离）= 1+1-1 = 1
    // distSq = -1 (负的穿透深度平方)
    const expectedDistSq = -1;

    console.log(`  OBB A: center(0,0), size(2x2)`);
    console.log(`  OBB B: center(1,0), size(2x2)`);
    console.log(`  期望 distSq: ${expectedDistSq} (穿透)`);
    console.log(`  实际 distSq: ${distSq.toFixed(4)}`);
    console.log(`  ${distSq < 0 && Math.abs(distSq - expectedDistSq) < 0.1 ? '✓ 通过' : '✗ 失败'}\n`);
  }
}

/**
 * 运行完整的形状碰撞检测benchmark
 */
export function runShapeDistanceBenchmark(runner: BenchmarkRunner): void {
  console.log('\n' + '='.repeat(60));
  console.log(' 形状碰撞检测系统 Benchmark');
  console.log('='.repeat(60) + '\n');

  // 1. 正确性测试
  runCorrectnessTests(runner);

  // 2. 边缘情况回归测试
  runEdgeCaseTests(runner);

  // 3. 性能测试
  runPerformanceTests(runner);

  console.log('\n' + '='.repeat(60));
  console.log(' Benchmark 完成');
  console.log('='.repeat(60) + '\n');
}
