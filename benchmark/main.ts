/**
 * Benchmark 主入口
 *
 * 运行所有性能测试并输出结果
 */

import { BenchmarkRunner } from './BenchmarkRunner';
import { runVector2Benchmark } from './Vector2Benchmark';
import { runSpatialIndexBenchmark, runSpecializedBenchmarks } from './SpatialIndexBenchmark';
import { runRVOSimulationBenchmark, runDoStepBreakdownBenchmark } from './RVOSimulationBenchmark';
import { runShapeDistanceBenchmark } from './ShapeDistanceBenchmark';

// ============== 全局状态 ==============

let outputElement: HTMLElement | null = null;
let isRunning = false;

// ============== 输出函数 ==============

function log(message: string): void {
  console.log(message);
  if (outputElement) {
    outputElement.textContent += message + '\n';
    outputElement.scrollTop = outputElement.scrollHeight;
  }
}

function clearOutput(): void {
  if (outputElement) {
    outputElement.textContent = '';
  }
}

// ============== Benchmark 运行器 ==============

async function runAllBenchmarks(): Promise<void> {
  if (isRunning) {
    log('测试正在运行中...');
    return;
  }

  isRunning = true;
  clearOutput();

  const runner = new BenchmarkRunner(log);

  log('╔══════════════════════════════════════════════════════════════╗');
  log('║              RVO V2.0 性能测试套件                           ║');
  log('║                                                              ║');
  log('║  测试项: Vector2、空间索引、RVO 模拟                         ║');
  log('╚══════════════════════════════════════════════════════════════╝\n');

  log(`平台: ${navigator.userAgent}`);
  log(`时间: ${new Date().toLocaleString('zh-CN')}\n`);

  try {
    // 等待一帧以更新 UI
    await sleep(50);

    // 0. 形状碰撞检测测试（新增）
    log('\n>>> 运行形状碰撞检测测试...');
    await sleep(10);
    runShapeDistanceBenchmark(runner);

    await sleep(50);

    // 1. Vector2 测试
    log('\n>>> 运行 Vector2 性能测试...');
    await sleep(10);
    runVector2Benchmark(runner);

    await sleep(50);

    // 2. 空间索引测试
    log('\n>>> 运行空间索引性能测试...');
    await sleep(10);
    runSpatialIndexBenchmark(runner);

    await sleep(50);

    // 3. 专项测试
    log('\n>>> 运行专项测试...');
    await sleep(10);
    runSpecializedBenchmarks(runner);

    await sleep(50);

    // 4. RVO 模拟测试
    log('\n>>> 运行 RVO 模拟性能测试...');
    await sleep(10);
    runRVOSimulationBenchmark(runner);

    await sleep(50);

    // 5. doStep 分解测试
    log('\n>>> 运行 doStep 分阶段分析...');
    await sleep(10);
    runDoStepBreakdownBenchmark(runner);

    // 生成报告
    log('\n\n');
    log('╔══════════════════════════════════════════════════════════════╗');
    log('║                      测试完成                                ║');
    log('╚══════════════════════════════════════════════════════════════╝\n');

    // 输出 Markdown 报告
    const report = runner.generateMarkdownReport();
    log('\n--- Markdown 报告 (可复制用于文档) ---\n');
    log(report);

  } catch (error) {
    log(`\n[错误] 测试失败: ${error}`);
    console.error(error);
  } finally {
    isRunning = false;
  }
}

async function runQuickBenchmark(): Promise<void> {
  if (isRunning) {
    log('测试正在运行中...');
    return;
  }

  isRunning = true;
  clearOutput();

  const runner = new BenchmarkRunner(log);

  log('╔══════════════════════════════════════════════════════════════╗');
  log('║              RVO V2.0 快速测试                               ║');
  log('╚══════════════════════════════════════════════════════════════╝\n');

  try {
    // 仅运行关键测试
    log('\n>>> 快速 Vector2 测试...');
    await sleep(10);

    // 简化的 Vector2 测试
    runner.suite('Vector2 快速测试');
    const v1 = { x: 3, y: 4 };
    const v2 = { x: 1, y: 2 };
    const out = { x: 0, y: 0 };

    const { Vec2 } = await import('../packages/core/src/primitives/Vector2');

    runner.bench('Vec2.add (静态方法, 10万次)', () => {
      Vec2.add(out, v1, v2);
    }, { iterations: 100000 });

    runner.bench('Vec2.normalize (静态方法, 10万次)', () => {
      Vec2.normalize(out, v1);
    }, { iterations: 100000 });

    await sleep(50);

    log('\n>>> 快速空间索引测试...');
    await sleep(10);

    // 简化的空间索引测试
    runner.suite('空间索引快速测试');

    const { HashGrid2D } = await import('../packages/2d/src/algorithms/hashgrid/HashGrid2D');
    const { KdTree2D } = await import('../packages/2d/src/algorithms/kdtree/KdTree2D');
    const { CircleSemantics } = await import('../packages/core/src/semantics/CircleSemantics');

    interface MockAgent { position: { x: number; y: number }; radius: number; }

    const agents: MockAgent[] = [];
    for (let i = 0; i < 200; i++) {
      agents.push({
        position: { x: Math.random() * 400, y: Math.random() * 400 },
        radius: 1
      });
    }

    const semantics = new CircleSemantics<MockAgent>();
    const hashGrid = new HashGrid2D<MockAgent>(semantics, { cellSize: 20 });
    const kdTree = new KdTree2D<MockAgent>(semantics);

    for (const a of agents) {
      hashGrid.insert(a);
      kdTree.insert(a);
    }
    kdTree.rebuild();

    let count = 0;
    const cb = () => { count++; };

    runner.compare('球形查询 (200 个代理)', [
      { name: 'HashGrid2D', fn: () => { hashGrid.querySphere({ x: 200, y: 200 }, 50, cb); } },
      { name: 'KdTree2D', fn: () => { kdTree.querySphere({ x: 200, y: 200 }, 50, cb); } }
    ], 1000);

    log('\n>>> 快速测试完成!\n');

  } catch (error) {
    log(`\n[错误] 测试失败: ${error}`);
    console.error(error);
  } finally {
    isRunning = false;
  }
}

// ============== 辅助函数 ==============

function sleep(ms: number): Promise<void> {
  return new Promise(resolve => setTimeout(resolve, ms));
}

// ============== 初始化 ==============

export function initBenchmark(): void {
  outputElement = document.getElementById('benchmark-output');

  const runAllBtn = document.getElementById('run-all-btn');
  const runQuickBtn = document.getElementById('run-quick-btn');

  if (runAllBtn) {
    runAllBtn.addEventListener('click', runAllBenchmarks);
  }

  if (runQuickBtn) {
    runQuickBtn.addEventListener('click', runQuickBenchmark);
  }

  log('性能测试已就绪。点击按钮开始测试。');
}

// 如果直接运行（非 HTML 页面）
if (typeof window !== 'undefined' && document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', initBenchmark);
} else if (typeof window !== 'undefined') {
  initBenchmark();
}

// 导出供外部调用
export { runAllBenchmarks, runQuickBenchmark };
