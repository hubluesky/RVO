/**
 * 简单的 Benchmark 运行器
 *
 * 提供性能测试的基础设施，支持：
 * - 预热（warmup）运行
 * - 多次迭代取平均值
 * - GC 估算（通过内存增长）
 * - 结果格式化输出
 */

export interface BenchmarkResult {
  name: string;
  iterations: number;
  totalTimeMs: number;
  averageTimeMs: number;
  opsPerSecond: number;
  memoryDeltaKB?: number;
}

export interface BenchmarkSuite {
  name: string;
  results: BenchmarkResult[];
}

export type BenchmarkFn = () => void;

export class BenchmarkRunner {
  private suites: BenchmarkSuite[] = [];
  private currentSuite: BenchmarkSuite | null = null;
  private logCallback: (message: string) => void = console.log;

  constructor(logCallback?: (message: string) => void) {
    if (logCallback) {
      this.logCallback = logCallback;
    }
  }

  /**
   * 开始一个新的测试套件
   */
  suite(name: string): this {
    this.currentSuite = { name, results: [] };
    this.suites.push(this.currentSuite);
    this.log(`\n${'═'.repeat(60)}`);
    this.log(`测试套件: ${name}`);
    this.log('═'.repeat(60));
    return this;
  }

  /**
   * 运行单个 benchmark
   */
  bench(
    name: string,
    fn: BenchmarkFn,
    options: {
      iterations?: number;
      warmupIterations?: number;
    } = {}
  ): this {
    const iterations = options.iterations ?? 10000;
    const warmupIterations = options.warmupIterations ?? Math.min(1000, iterations / 10);

    // 预热
    for (let i = 0; i < warmupIterations; i++) {
      fn();
    }

    // 尝试触发 GC（如果可用，仅限 Node.js 环境）
    // 浏览器环境无法手动触发 GC

    // 记录初始内存
    const memBefore = this.getMemoryUsage();

    // 正式运行
    const startTime = performance.now();
    for (let i = 0; i < iterations; i++) {
      fn();
    }
    const endTime = performance.now();

    // 记录最终内存
    const memAfter = this.getMemoryUsage();

    const totalTimeMs = endTime - startTime;
    const averageTimeMs = totalTimeMs / iterations;
    const opsPerSecond = Math.round(1000 / averageTimeMs);

    const result: BenchmarkResult = {
      name,
      iterations,
      totalTimeMs,
      averageTimeMs,
      opsPerSecond,
      memoryDeltaKB: memAfter !== null && memBefore !== null
        ? (memAfter - memBefore) / 1024
        : undefined
    };

    if (this.currentSuite) {
      this.currentSuite.results.push(result);
    }

    this.logResult(result);
    return this;
  }

  /**
   * 对比两个实现的性能
   */
  compare(
    name: string,
    implementations: { name: string; fn: BenchmarkFn }[],
    iterations: number = 10000
  ): this {
    this.log(`\n--- 对比测试: ${name} ---`);

    const results: BenchmarkResult[] = [];

    for (const impl of implementations) {
      // 预热
      for (let i = 0; i < 1000; i++) {
        impl.fn();
      }

      const startTime = performance.now();
      for (let i = 0; i < iterations; i++) {
        impl.fn();
      }
      const totalTimeMs = performance.now() - startTime;

      const result: BenchmarkResult = {
        name: impl.name,
        iterations,
        totalTimeMs,
        averageTimeMs: totalTimeMs / iterations,
        opsPerSecond: Math.round(iterations / (totalTimeMs / 1000))
      };

      results.push(result);
      if (this.currentSuite) {
        this.currentSuite.results.push(result);
      }
    }

    // 输出对比结果
    const fastest = results.reduce((a, b) =>
      a.averageTimeMs < b.averageTimeMs ? a : b
    );

    for (const result of results) {
      const speedup = result.averageTimeMs / fastest.averageTimeMs;
      const isFastest = result === fastest;
      this.log(
        `  ${result.name}: ${this.formatTime(result.averageTimeMs)} ` +
        `(${this.formatOps(result.opsPerSecond)})` +
        (isFastest ? ' [最快]' : ` [慢 ${speedup.toFixed(2)} 倍]`)
      );
    }

    return this;
  }

  /**
   * 获取所有结果
   */
  getResults(): BenchmarkSuite[] {
    return this.suites;
  }

  /**
   * 生成 Markdown 格式的报告
   */
  generateMarkdownReport(): string {
    let report = '# 性能测试报告\n\n';
    report += `生成时间: ${new Date().toISOString()}\n\n`;

    for (const suite of this.suites) {
      report += `## ${suite.name}\n\n`;
      report += '| 测试项 | 迭代次数 | 平均耗时 | 吞吐量 | 内存增长 |\n';
      report += '|--------|----------|----------|--------|----------|\n';

      for (const result of suite.results) {
        report += `| ${result.name} | ${result.iterations.toLocaleString()} `;
        report += `| ${this.formatTime(result.averageTimeMs)} `;
        report += `| ${this.formatOps(result.opsPerSecond)} `;
        report += `| ${result.memoryDeltaKB !== undefined ? result.memoryDeltaKB.toFixed(2) + ' KB' : '无数据'} |\n`;
      }

      report += '\n';
    }

    return report;
  }

  // === 私有方法 ===

  private getMemoryUsage(): number | null {
    if (typeof performance !== 'undefined' && (performance as any).memory) {
      return (performance as any).memory.usedJSHeapSize;
    }
    return null;
  }

  private log(message: string): void {
    this.logCallback(message);
  }

  private logResult(result: BenchmarkResult): void {
    const memInfo = result.memoryDeltaKB !== undefined
      ? `, 内存: ${result.memoryDeltaKB.toFixed(2)} KB`
      : '';
    this.log(
      `  ${result.name}: ` +
      `平均 ${this.formatTime(result.averageTimeMs)}, ` +
      `${this.formatOps(result.opsPerSecond)}${memInfo}`
    );
  }

  private formatTime(ms: number): string {
    if (ms < 0.001) {
      return `${(ms * 1000000).toFixed(2)} 纳秒`;
    } else if (ms < 1) {
      return `${(ms * 1000).toFixed(2)} 微秒`;
    } else if (ms < 1000) {
      return `${ms.toFixed(2)} 毫秒`;
    } else {
      return `${(ms / 1000).toFixed(2)} 秒`;
    }
  }

  private formatOps(ops: number): string {
    if (ops >= 1000000) {
      return `${(ops / 1000000).toFixed(2)}M 次/秒`;
    } else if (ops >= 1000) {
      return `${(ops / 1000).toFixed(2)}K 次/秒`;
    } else {
      return `${ops} 次/秒`;
    }
  }
}
