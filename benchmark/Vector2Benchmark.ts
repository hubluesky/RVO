/**
 * Vector2 性能测试
 *
 * 测试目标：
 * 1. 验证零GC设计（静态方法 vs 实例方法）
 * 2. 对比新旧实现的性能差异
 * 3. 测量内存分配情况
 */

import { Vec2, Vector2 } from '../packages/core/src/primitives/Vector2';
import { BenchmarkRunner } from './BenchmarkRunner';

// ============== 模拟旧版 Vector2 实现（用于对比） ==============

/**
 * 旧版 Vector2 实现（每次操作创建新对象）
 */
class OldVector2 {
  constructor(public x: number = 0, public y: number = 0) {}

  add(other: OldVector2): OldVector2 {
    return new OldVector2(this.x + other.x, this.y + other.y);
  }

  subtract(other: OldVector2): OldVector2 {
    return new OldVector2(this.x - other.x, this.y - other.y);
  }

  multiply(scalar: number): OldVector2 {
    return new OldVector2(this.x * scalar, this.y * scalar);
  }

  normalize(): OldVector2 {
    const len = Math.sqrt(this.x * this.x + this.y * this.y);
    if (len > 0) {
      return new OldVector2(this.x / len, this.y / len);
    }
    return new OldVector2(0, 0);
  }

  dot(other: OldVector2): number {
    return this.x * other.x + this.y * other.y;
  }

  cross(other: OldVector2): number {
    return this.x * other.y - this.y * other.x;
  }

  lengthSq(): number {
    return this.x * this.x + this.y * this.y;
  }

  static distance(a: OldVector2, b: OldVector2): number {
    const dx = a.x - b.x;
    const dy = a.y - b.y;
    return Math.sqrt(dx * dx + dy * dy);
  }
}

// ============== Benchmark 实现 ==============

export function runVector2Benchmark(runner: BenchmarkRunner): void {
  runner.suite('Vector2 性能测试');

  // === 基础操作测试 ===

  // 预分配测试数据
  const v1 = new Vec2(3, 4);
  const v2 = new Vec2(1, 2);
  const out = new Vec2();

  const old1 = new OldVector2(3, 4);
  const old2 = new OldVector2(1, 2);

  // 1. 加法对比
  runner.compare(
    '向量加法 (1万次迭代)',
    [
      {
        name: '旧版 (每次创建新对象)',
        fn: () => {
          old1.add(old2);
        }
      },
      {
        name: '新版静态方法 (零GC)',
        fn: () => {
          Vec2.add(out, v1, v2);
        }
      },
      {
        name: '新版实例方法 (修改自身)',
        fn: () => {
          out.set(v1).add(v2);
        }
      }
    ],
    10000
  );

  // 2. 减法对比
  runner.compare(
    '向量减法',
    [
      {
        name: '旧版 (每次创建新对象)',
        fn: () => {
          old1.subtract(old2);
        }
      },
      {
        name: '新版静态方法 (零GC)',
        fn: () => {
          Vec2.subtract(out, v1, v2);
        }
      }
    ],
    10000
  );

  // 3. 标量乘法对比
  runner.compare(
    '标量乘法',
    [
      {
        name: '旧版 (每次创建新对象)',
        fn: () => {
          old1.multiply(2.5);
        }
      },
      {
        name: '新版静态方法 (零GC)',
        fn: () => {
          Vec2.multiplyScalar(out, v1, 2.5);
        }
      }
    ],
    10000
  );

  // 4. 归一化对比
  runner.compare(
    '向量归一化',
    [
      {
        name: '旧版 (每次创建新对象)',
        fn: () => {
          old1.normalize();
        }
      },
      {
        name: '新版静态方法 (零GC)',
        fn: () => {
          Vec2.normalize(out, v1);
        }
      }
    ],
    10000
  );

  // 5. 复合操作对比（模拟实际使用场景）
  const positions: Vec2[] = [];
  const oldPositions: OldVector2[] = [];
  for (let i = 0; i < 100; i++) {
    positions.push(new Vec2(Math.random() * 100, Math.random() * 100));
    oldPositions.push(new OldVector2(Math.random() * 100, Math.random() * 100));
  }

  const temp1 = new Vec2();
  const temp2 = new Vec2();

  runner.compare(
    '复合操作 (相对速度计算)',
    [
      {
        name: '旧版风格',
        fn: () => {
          for (let i = 0; i < positions.length - 1; i++) {
            const rel = oldPositions[i].subtract(oldPositions[i + 1]);
            rel.normalize();
          }
        }
      },
      {
        name: '新版零GC风格',
        fn: () => {
          for (let i = 0; i < positions.length - 1; i++) {
            Vec2.subtract(temp1, positions[i], positions[i + 1]);
            Vec2.normalize(temp1, temp1);
          }
        }
      }
    ],
    1000
  );

  // 6. 大规模操作（测试内存压力）
  runner.suite('Vector2 内存压力测试');

  const COUNT = 10000;

  runner.bench(
    `旧版风格: ${COUNT} 次加法+归一化操作`,
    () => {
      let result = new OldVector2(1, 1);
      for (let i = 0; i < 100; i++) {
        result = result.add(new OldVector2(i, i)).normalize();
      }
    },
    { iterations: 100 }
  );

  runner.bench(
    `新版风格: ${COUNT} 次加法+归一化操作`,
    () => {
      const result = new Vec2(1, 1);
      const temp = new Vec2();
      for (let i = 0; i < 100; i++) {
        temp.set(i, i);
        result.add(temp).normalize();
      }
    },
    { iterations: 100 }
  );

  // 7. 点积和叉积（纯计算，无内存分配）
  runner.suite('Vector2 纯计算操作');

  runner.bench(
    '点积 (10万次)',
    () => {
      Vec2.dot(v1, v2);
    },
    { iterations: 100000 }
  );

  runner.bench(
    '叉积 (10万次)',
    () => {
      Vec2.cross(v1, v2);
    },
    { iterations: 100000 }
  );

  runner.bench(
    '距离平方 (10万次)',
    () => {
      Vec2.squaredDistance(v1, v2);
    },
    { iterations: 100000 }
  );

  runner.bench(
    '向量长度 (10万次)',
    () => {
      Vec2.len(v1);
    },
    { iterations: 100000 }
  );
}
