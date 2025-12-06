import { IVector2, Vector2 } from './Vector2';

/**
 * 2D Axis-Aligned Bounding Box
 *
 * Inspired by Unity's Bounds class:
 * - Immutable value type
 * - Stored as min/max for efficient intersection tests
 * - Provides both min/max and center/extents views
 *
 * @example
 * ```typescript
 * const aabb = new AABB2D(0, 0, 10, 10);
 * const circle = AABB2D.fromCircle(new Vector2(5, 5), 3);
 * const expanded = aabb.expand(1); // Add 1 unit margin
 * const merged = aabb.merge(circle);
 * ```
 */
export class AABB2D {
  /**
   * Creates a new AABB from min/max coordinates
   * @param minX - Minimum X coordinate
   * @param minY - Minimum Y coordinate
   * @param maxX - Maximum X coordinate
   * @param maxY - Maximum Y coordinate
   */
  constructor(
    public readonly minX: number,
    public readonly minY: number,
    public readonly maxX: number,
    public readonly maxY: number
  ) {
    // Ensure min <= max
    if (minX > maxX || minY > maxY) {
      throw new Error(
        `Invalid AABB: min(${minX}, ${minY}) must be <= max(${maxX}, ${maxY})`
      );
    }
  }

  // === Factory Methods ===

  /**
   * Creates an AABB from center point and extents (half-size)
   *
   * Unity-style construction
   *
   * @param center - Center point
   * @param extents - Half-size in each dimension
   * @returns New AABB
   *
   * @example
   * ```typescript
   * // Creates 10x10 box centered at (5, 5)
   * const aabb = AABB2D.fromCenterExtents(new Vector2(5, 5), new Vector2(5, 5));
   * ```
   */
  static fromCenterExtents(center: IVector2, extents: IVector2): AABB2D {
    return new AABB2D(
      center.x - extents.x,
      center.y - extents.y,
      center.x + extents.x,
      center.y + extents.y
    );
  }

  /**
   * Creates an AABB from center point and size
   * @param center - Center point
   * @param size - Full size in each dimension
   * @returns New AABB
   */
  static fromCenterSize(center: IVector2, size: IVector2): AABB2D {
    const halfWidth = size.x * 0.5;
    const halfHeight = size.y * 0.5;
    return new AABB2D(
      center.x - halfWidth,
      center.y - halfHeight,
      center.x + halfWidth,
      center.y + halfHeight
    );
  }

  /**
   * Creates an AABB that encloses a circle
   * @param center - Circle center
   * @param radius - Circle radius
   * @returns New AABB
   */
  static fromCircle(center: IVector2, radius: number): AABB2D {
    return new AABB2D(
      center.x - radius,
      center.y - radius,
      center.x + radius,
      center.y + radius
    );
  }

  /**
   * Creates an AABB that encloses all given points
   * @param points - Array of points
   * @returns New AABB, or null if points array is empty
   */
  static fromPoints(points: readonly IVector2[]): AABB2D | null {
    if (points.length === 0) {
      return null;
    }

    let minX = points[0].x;
    let minY = points[0].y;
    let maxX = points[0].x;
    let maxY = points[0].y;

    for (let i = 1; i < points.length; i++) {
      const p = points[i];
      minX = Math.min(minX, p.x);
      minY = Math.min(minY, p.y);
      maxX = Math.max(maxX, p.x);
      maxY = Math.max(maxY, p.y);
    }

    return new AABB2D(minX, minY, maxX, maxY);
  }

  /**
   * Creates an empty AABB at the origin
   * @returns Empty AABB (0, 0, 0, 0)
   */
  static empty(): AABB2D {
    return new AABB2D(0, 0, 0, 0);
  }

  // === Query Methods ===

  /**
   * Tests if this AABB contains a point
   * @param point - Point to test
   * @returns True if point is inside or on the boundary
   */
  contains(point: IVector2): boolean {
    return point.x >= this.minX &&
           point.x <= this.maxX &&
           point.y >= this.minY &&
           point.y <= this.maxY;
  }

  /**
   * Tests if this AABB intersects another AABB
   * @param other - Other AABB
   * @returns True if AABBs overlap
   */
  intersects(other: AABB2D): boolean {
    return this.minX <= other.maxX &&
           this.maxX >= other.minX &&
           this.minY <= other.maxY &&
           this.maxY >= other.minY;
  }

  /**
   * Tests if this AABB intersects a circle
   * @param center - Circle center
   * @param radius - Circle radius
   * @returns True if AABB and circle overlap
   */
  intersectsCircle(center: IVector2, radius: number): boolean {
    const distSq = this.distanceSqToPoint(center);
    return distSq <= radius * radius;
  }

  /**
   * Computes the squared distance from a point to this AABB
   *
   * **Critical performance method** - used extensively in spatial queries
   * for early rejection and k-nearest neighbor searches.
   *
   * @param point - Point to measure distance to
   * @returns Squared distance (0 if point is inside)
   *
   * @example
   * ```typescript
   * const aabb = new AABB2D(0, 0, 10, 10);
   * const distSq = aabb.distanceSqToPoint(new Vector2(15, 5)); // 25
   * const inside = aabb.distanceSqToPoint(new Vector2(5, 5)); // 0
   * ```
   */
  distanceSqToPoint(point: IVector2): number {
    // Compute distance for each axis
    const dx = Math.max(0, Math.max(this.minX - point.x, point.x - this.maxX));
    const dy = Math.max(0, Math.max(this.minY - point.y, point.y - this.maxY));
    return dx * dx + dy * dy;
  }

  /**
   * Computes the distance from a point to this AABB
   * @param point - Point to measure distance to
   * @returns Distance (0 if point is inside)
   */
  distanceToPoint(point: IVector2): number {
    return Math.sqrt(this.distanceSqToPoint(point));
  }

  /**
   * Returns the closest point on or inside this AABB to a given point
   * @param point - Reference point
   * @returns Closest point
   */
  closestPoint(point: IVector2): Vector2 {
    return new Vector2(
      Math.max(this.minX, Math.min(this.maxX, point.x)),
      Math.max(this.minY, Math.min(this.maxY, point.y))
    );
  }

  // === Properties ===

  /**
   * Gets the center point of this AABB
   */
  get center(): Vector2 {
    return new Vector2(
      (this.minX + this.maxX) * 0.5,
      (this.minY + this.maxY) * 0.5
    );
  }

  /**
   * Gets the extents (half-size) of this AABB
   */
  get extents(): Vector2 {
    return new Vector2(
      (this.maxX - this.minX) * 0.5,
      (this.maxY - this.minY) * 0.5
    );
  }

  /**
   * Gets the full size of this AABB
   */
  get size(): Vector2 {
    return new Vector2(
      this.maxX - this.minX,
      this.maxY - this.minY
    );
  }

  /**
   * Gets the width of this AABB
   */
  get width(): number {
    return this.maxX - this.minX;
  }

  /**
   * Gets the height of this AABB
   */
  get height(): number {
    return this.maxY - this.minY;
  }

  /**
   * Gets the area of this AABB
   */
  get area(): number {
    return this.width * this.height;
  }

  /**
   * Gets the minimum corner point
   */
  get min(): Vector2 {
    return new Vector2(this.minX, this.minY);
  }

  /**
   * Gets the maximum corner point
   */
  get max(): Vector2 {
    return new Vector2(this.maxX, this.maxY);
  }

  // === Transformation Methods ===

  /**
   * Expands this AABB by a given amount in all directions
   * @param amount - Amount to expand (can be negative to shrink)
   * @returns New expanded AABB
   *
   * @example
   * ```typescript
   * const aabb = new AABB2D(0, 0, 10, 10);
   * const expanded = aabb.expand(1); // AABB(-1, -1, 11, 11)
   * const shrunk = aabb.expand(-1); // AABB(1, 1, 9, 9)
   * ```
   */
  expand(amount: number): AABB2D {
    return new AABB2D(
      this.minX - amount,
      this.minY - amount,
      this.maxX + amount,
      this.maxY + amount
    );
  }

  /**
   * Merges this AABB with another AABB
   * @param other - Other AABB
   * @returns New AABB that encloses both AABBs
   */
  merge(other: AABB2D): AABB2D {
    return new AABB2D(
      Math.min(this.minX, other.minX),
      Math.min(this.minY, other.minY),
      Math.max(this.maxX, other.maxX),
      Math.max(this.maxY, other.maxY)
    );
  }

  /**
   * Computes the intersection of this AABB with another AABB
   * @param other - Other AABB
   * @returns New AABB representing the intersection, or null if they don't intersect
   */
  intersection(other: AABB2D): AABB2D | null {
    if (!this.intersects(other)) {
      return null;
    }

    return new AABB2D(
      Math.max(this.minX, other.minX),
      Math.max(this.minY, other.minY),
      Math.min(this.maxX, other.maxX),
      Math.min(this.maxY, other.maxY)
    );
  }

  /**
   * Translates this AABB by a given offset
   * @param offset - Translation offset
   * @returns New translated AABB
   */
  translate(offset: IVector2): AABB2D {
    return new AABB2D(
      this.minX + offset.x,
      this.minY + offset.y,
      this.maxX + offset.x,
      this.maxY + offset.y
    );
  }

  /**
   * Scales this AABB from its center
   * @param scale - Scale factor
   * @returns New scaled AABB
   */
  scale(scale: number): AABB2D {
    const center = this.center;
    const extents = this.extents.multiply(scale);
    return AABB2D.fromCenterExtents(center, extents);
  }

  // === Utility Methods ===

  /**
   * Creates a copy of this AABB
   * @returns New AABB with the same bounds
   */
  clone(): AABB2D {
    return new AABB2D(this.minX, this.minY, this.maxX, this.maxY);
  }

  /**
   * Checks if this AABB equals another AABB (within epsilon tolerance)
   * @param other - AABB to compare
   * @param epsilon - Tolerance (default: 1e-10)
   * @returns True if AABBs are equal within tolerance
   */
  equals(other: AABB2D, epsilon: number = 1e-10): boolean {
    return Math.abs(this.minX - other.minX) < epsilon &&
           Math.abs(this.minY - other.minY) < epsilon &&
           Math.abs(this.maxX - other.maxX) < epsilon &&
           Math.abs(this.maxY - other.maxY) < epsilon;
  }

  /**
   * Returns a string representation of this AABB
   * @returns String in format "AABB(minX, minY, maxX, maxY)"
   */
  toString(): string {
    return `AABB(${this.minX.toFixed(2)}, ${this.minY.toFixed(2)}, ${this.maxX.toFixed(2)}, ${this.maxY.toFixed(2)})`;
  }

  /**
   * Converts this AABB to a plain object
   * @returns Object with min/max properties
   */
  toJSON(): { minX: number; minY: number; maxX: number; maxY: number } {
    return {
      minX: this.minX,
      minY: this.minY,
      maxX: this.maxX,
      maxY: this.maxY
    };
  }
}
