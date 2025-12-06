/**
 * Binary Min-Heap (Priority Queue)
 *
 * Used for k-nearest neighbor queries to efficiently maintain the k closest elements.
 *
 * Generic heap implementation with custom comparator support.
 *
 * @template T - Element type
 */
export class BinaryMinHeap<T> {
  private heap: T[] = [];

  /**
   * Creates a new binary min-heap
   * @param compareFn - Comparison function (a, b) => negative if a < b, positive if a > b, 0 if equal
   *                   Default: max heap (higher priority values are removed first)
   */
  constructor(
    private readonly compareFn: (a: T, b: T) => number = (a: any, b: any) => b - a
  ) {}

  /**
   * Gets the number of elements in the heap
   */
  size(): number {
    return this.heap.length;
  }

  /**
   * Checks if the heap is empty
   */
  isEmpty(): boolean {
    return this.heap.length === 0;
  }

  /**
   * Adds an element to the heap
   * @param element - Element to add
   */
  push(element: T): void {
    this.heap.push(element);
    this.bubbleUp(this.heap.length - 1);
  }

  /**
   * Removes and returns the top element (min/max depending on compareFn)
   * @returns Top element, or undefined if heap is empty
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
   * Returns the top element without removing it
   * @returns Top element, or undefined if heap is empty
   */
  peek(): T | undefined {
    return this.heap[0];
  }

  /**
   * Clears all elements from the heap
   */
  clear(): void {
    this.heap = [];
  }

  /**
   * Returns all elements as an array (not ordered)
   * @returns Array of all elements
   */
  toArray(): T[] {
    return [...this.heap];
  }

  /**
   * Bubbles an element up the heap
   * @param index - Index of element to bubble up
   */
  private bubbleUp(index: number): void {
    const element = this.heap[index];

    while (index > 0) {
      const parentIndex = Math.floor((index - 1) / 2);
      const parent = this.heap[parentIndex];

      // If element >= parent, we're done (min-heap property satisfied)
      if (this.compareFn(element, parent) >= 0) {
        break;
      }

      // Swap with parent
      this.heap[index] = parent;
      index = parentIndex;
    }

    this.heap[index] = element;
  }

  /**
   * Bubbles an element down the heap
   * @param index - Index of element to bubble down
   */
  private bubbleDown(index: number): void {
    const length = this.heap.length;
    const element = this.heap[index];

    while (true) {
      const leftChildIndex = 2 * index + 1;
      const rightChildIndex = 2 * index + 2;
      let swapIndex = -1;

      // Find the smallest child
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

      // If no swap needed, we're done
      if (swapIndex === -1) {
        break;
      }

      // Swap with smallest child
      this.heap[index] = this.heap[swapIndex];
      index = swapIndex;
    }

    this.heap[index] = element;
  }
}
