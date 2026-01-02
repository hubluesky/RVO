/**
 * 形状碰撞检测测试 - 独立运行脚本
 *
 * 运行方式: npx ts-node benchmark/runShapeTest.ts
 */

import { BenchmarkRunner } from './BenchmarkRunner';
import { runShapeDistanceBenchmark } from './ShapeDistanceBenchmark';

// 创建 runner
const runner = new BenchmarkRunner(console.log);

// 运行测试
runShapeDistanceBenchmark(runner);

// 生成报告
console.log('\n--- Markdown 报告 ---\n');
console.log(runner.generateMarkdownReport());
