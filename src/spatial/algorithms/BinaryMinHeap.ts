/**
 * 二叉最小堆（优先队列）
 *
 * 用于 k 最近邻查询以高效维护 k 个最近的元素。
 *
 * 支持自定义比较器的通用堆实现。
 *
 * @template T - 元素类型
 */
export class BinaryMinHeap<T> {
  private heap: T[] = [];

  /**
   * 创建一个新的二叉最小堆
   * @param compareFn - 比较函数 (a, b) => 如果 a < b 返回负数，如果 a > b 返回正数，相等返回 0
   *                   默认值：最大堆（优先级较高的值先被移除）
   */
  constructor(
    private readonly compareFn: (a: T, b: T) => number = (a: any, b: any) => b - a
  ) {}

  /**
   * 获取堆中元素的数量
   */
  size(): number {
    return this.heap.length;
  }

  /**
   * 检查堆是否为空
   */
  isEmpty(): boolean {
    return this.heap.length === 0;
  }

  /**
   * 向堆中添加一个元素
   * @param element - 要添加的元素
   */
  push(element: T): void {
    this.heap.push(element);
    this.bubbleUp(this.heap.length - 1);
  }

  /**
   * 移除并返回顶部元素（根据 compareFn 决定是最小值还是最大值）
   * @returns 顶部元素，如果堆为空则返回 undefined
   */
  pop(): T | undefined {
    if (this.heap.length === 0) {
      return undefined;
    }

    if (this.heap.length === 1) {
      return this.heap.pop();
    }

    const top = this.heap[0];
    this.heap[0] = this.heap.pop()!;
    this.bubbleDown(0);
    return top;
  }

  /**
   * 返回顶部元素但不移除它
   * @returns 顶部元素，如果堆为空则返回 undefined
   */
  peek(): T | undefined {
    return this.heap[0];
  }

  /**
   * 清除堆中的所有元素
   */
  clear(): void {
    this.heap = [];
  }

  /**
   * 将所有元素作为数组返回（未排序）
   * @returns 所有元素的数组
   */
  toArray(): T[] {
    return [...this.heap];
  }

  /**
   * 将所有元素按优先级排序返回（堆顶元素在前）
   * @returns 排序后的元素数组
   */
  toSortedArray(): T[] {
    const result: T[] = [];
    const tempHeap = new BinaryMinHeap<T>(this.compareFn);
    tempHeap.heap = [...this.heap];
    while (!tempHeap.isEmpty()) {
      result.push(tempHeap.pop()!);
    }
    return result;
  }

  /**
   * 在堆中向上冒泡一个元素
   * @param index - 要向上冒泡的元素索引
   */
  private bubbleUp(index: number): void {
    const element = this.heap[index];

    while (index > 0) {
      const parentIndex = Math.floor((index - 1) / 2);
      const parent = this.heap[parentIndex];

      // 如果元素 >= 父节点，完成（满足最小堆属性）
      if (this.compareFn(element, parent) >= 0) {
        break;
      }

      // 与父节点交换
      this.heap[index] = parent;
      index = parentIndex;
    }

    this.heap[index] = element;
  }

  /**
   * 在堆中向下冒泡一个元素
   * @param index - 要向下冒泡的元素索引
   */
  private bubbleDown(index: number): void {
    const length = this.heap.length;
    const element = this.heap[index];

    while (true) {
      const leftChildIndex = 2 * index + 1;
      const rightChildIndex = 2 * index + 2;
      let swapIndex = -1;

      // 找到最小的子节点
      if (leftChildIndex < length) {
        const leftChild = this.heap[leftChildIndex];
        if (this.compareFn(leftChild, element) < 0) {
          swapIndex = leftChildIndex;
        }
      }

      if (rightChildIndex < length) {
        const rightChild = this.heap[rightChildIndex];
        const compareWith = swapIndex === -1 ? element : this.heap[swapIndex];
        if (this.compareFn(rightChild, compareWith) < 0) {
          swapIndex = rightChildIndex;
        }
      }

      // 如果不需要交换，完成
      if (swapIndex === -1) {
        break;
      }

      // 与最小的子节点交换
      this.heap[index] = this.heap[swapIndex];
      index = swapIndex;
    }

    this.heap[index] = element;
  }
}
