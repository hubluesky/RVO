/**
 * 形状碰撞检测测试 - 独立运行脚本 (ESM)
 *
 * 运行方式: node benchmark/testShapeDistance.mjs
 */

import { BenchmarkRunner } from './BenchmarkRunner.js';
import { runShapeDistanceBenchmark } from './ShapeDistanceBenchmark.js';

// 创建 runner
const runner = new BenchmarkRunner(console.log);

// 运行测试
runShapeDistanceBenchmark(runner);

// 生成报告
console.log('\n--- Markdown 报告 ---\n');
console.log(runner.generateMarkdownReport());
