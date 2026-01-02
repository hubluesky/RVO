/**
 * Benchmark 模块导出
 */

export { BenchmarkRunner, BenchmarkResult, BenchmarkSuite, BenchmarkFn } from './BenchmarkRunner';
export { runVector2Benchmark } from './Vector2Benchmark';
export { runSpatialIndexBenchmark, runSpecializedBenchmarks } from './SpatialIndexBenchmark';
export { runRVOSimulationBenchmark, runDoStepBreakdownBenchmark } from './RVOSimulationBenchmark';
export { runShapeDistanceBenchmark, runCorrectnessTests, runPerformanceTests, runEdgeCaseTests } from './ShapeDistanceBenchmark';
export { initBenchmark, runAllBenchmarks, runQuickBenchmark } from './main';
