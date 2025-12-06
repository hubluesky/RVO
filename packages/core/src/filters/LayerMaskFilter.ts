import { IFilter } from '../interfaces/IFilter';

/**
 * Layer Mask Filter
 *
 * Unity-style layer collision filtering using bit masks.
 *
 * Enables efficient layer-based collision filtering similar to Unity's
 * physics layer collision matrix.
 *
 * **How it works:**
 * - Each element has a layer number (0-31)
 * - LayerMask defines which layers can interact with which
 * - Uses bitwise operations for O(1) filtering
 *
 * @template TElement - Element type with layer: number property
 *
 * @example
 * ```typescript
 * // Define layer collision matrix
 * const collisionMatrix = [
 *   [0, 1, 2],  // Layer 0 collides with layers 0, 1, 2
 *   [0, 1],     // Layer 1 collides with layers 0, 1
 *   [0, 2]      // Layer 2 collides with layers 0, 2
 * ];
 *
 * const layerMasks = LayerMaskFilter.createLayerMask(collisionMatrix);
 *
 * // Filter queries by layer
 * const filter = new LayerMaskFilter(myAgent.layer, layerMasks);
 * index.querySphere(pos, radius, callback, filter);
 * ```
 */
export class LayerMaskFilter<TElement extends { layer: number }>
  implements IFilter<TElement> {

  /**
   * Creates a layer mask filter
   * @param queryLayer - Layer of the querying element
   * @param layerMasks - Pre-computed layer collision masks
   */
  constructor(
    private readonly queryLayer: number,
    private readonly layerMasks: readonly number[]
  ) {}

  /**
   * Tests if element's layer can interact with query layer
   * @param element - Element to test
   * @returns True if layers can interact
   */
  test(element: TElement): boolean {
    const mask = this.layerMasks[this.queryLayer];
    return (mask & (1 << element.layer)) !== 0;
  }

  /**
   * Creates layer masks from a collision matrix
   *
   * Converts a human-readable collision matrix into efficient bit masks.
   *
   * @param collisionMatrix - collisionMatrix[i] = array of layers that layer i can collide with
   * @returns Array of bit masks for O(1) layer testing
   *
   * @example
   * ```typescript
   * // Layer 0 collides with 0, 1, 2
   * // Layer 1 collides with 0, 1
   * // Layer 2 collides with 0, 2
   * const matrix = [[0, 1, 2], [0, 1], [0, 2]];
   * const masks = LayerMaskFilter.createLayerMask(matrix);
   * // masks = [0b111, 0b011, 0b101] = [7, 3, 5]
   * ```
   */
  static createLayerMask(collisionMatrix: readonly number[][]): number[] {
    const masks: number[] = [];
    for (let i = 0; i < collisionMatrix.length; i++) {
      let mask = 0;
      for (const layer of collisionMatrix[i]) {
        mask |= 1 << layer;
      }
      masks[i] = mask;
    }
    return masks;
  }

  /**
   * Creates a layer mask that allows all layers to interact
   * @param numLayers - Number of layers
   * @returns Layer mask array where all layers interact
   */
  static createAllLayersMask(numLayers: number): number[] {
    const allMask = (1 << numLayers) - 1; // All bits set
    return new Array(numLayers).fill(allMask);
  }

  /**
   * Creates a layer mask where no layers interact
   * @param numLayers - Number of layers
   * @returns Layer mask array where no layers interact
   */
  static createNoLayersMask(numLayers: number): number[] {
    return new Array(numLayers).fill(0);
  }
}
