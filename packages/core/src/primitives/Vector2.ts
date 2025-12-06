/**
 * Lightweight vector interface - allows {x,y} objects interoperability
 */
export interface IVector2 {
  readonly x: number;
  readonly y: number;
}

/**
 * 2D Vector - Immutable value type
 *
 * Inspired by Unity's Vector3 design philosophy:
 * - Value semantics (immutable)
 * - All operations return new instances
 * - Rich static utility methods
 * - Efficient primitive operations
 *
 * @example
 * ```typescript
 * const v1 = new Vector2(3, 4);
 * const v2 = v1.add(new Vector2(1, 2)); // Returns new instance
 * const length = v1.length; // 5
 * const normalized = v1.normalize(); // (0.6, 0.8)
 * ```
 */
export class Vector2 implements IVector2 {
  /**
   * Creates a new 2D vector
   * @param x - X component (default: 0)
   * @param y - Y component (default: 0)
   */
  constructor(
    public readonly x: number = 0,
    public readonly y: number = 0
  ) {}

  // === Static Constants ===

  /** Zero vector (0, 0) */
  static readonly zero: Vector2 = new Vector2(0, 0);

  /** One vector (1, 1) */
  static readonly one: Vector2 = new Vector2(1, 1);

  /** Up vector (0, 1) */
  static readonly up: Vector2 = new Vector2(0, 1);

  /** Down vector (0, -1) */
  static readonly down: Vector2 = new Vector2(0, -1);

  /** Left vector (-1, 0) */
  static readonly left: Vector2 = new Vector2(-1, 0);

  /** Right vector (1, 0) */
  static readonly right: Vector2 = new Vector2(1, 0);

  // === Immutable Operations (Return New Instance) ===

  /**
   * Adds another vector to this vector
   * @param other - Vector to add
   * @returns New vector representing the sum
   */
  add(other: IVector2): Vector2 {
    return new Vector2(this.x + other.x, this.y + other.y);
  }

  /**
   * Subtracts another vector from this vector
   * @param other - Vector to subtract
   * @returns New vector representing the difference
   */
  subtract(other: IVector2): Vector2 {
    return new Vector2(this.x - other.x, this.y - other.y);
  }

  /**
   * Multiplies this vector by a scalar
   * @param scalar - Scalar value
   * @returns New scaled vector
   */
  multiply(scalar: number): Vector2 {
    return new Vector2(this.x * scalar, this.y * scalar);
  }

  /**
   * Divides this vector by a scalar
   * @param scalar - Scalar value (must not be zero)
   * @returns New divided vector
   */
  divide(scalar: number): Vector2 {
    return new Vector2(this.x / scalar, this.y / scalar);
  }

  /**
   * Returns a normalized version of this vector (length = 1)
   * @returns Normalized vector, or zero vector if length is zero
   */
  normalize(): Vector2 {
    const len = this.length;
    if (len < 1e-10) {
      return Vector2.zero;
    }
    return this.divide(len);
  }

  /**
   * Negates this vector
   * @returns New vector with negated components
   */
  negate(): Vector2 {
    return new Vector2(-this.x, -this.y);
  }

  /**
   * Returns a perpendicular vector (rotated 90 degrees counter-clockwise)
   * @returns Perpendicular vector
   */
  perpendicular(): Vector2 {
    return new Vector2(-this.y, this.x);
  }

  // === Static Utility Methods ===

  /**
   * Computes the dot product of two vectors
   * @param a - First vector
   * @param b - Second vector
   * @returns Dot product (a.x * b.x + a.y * b.y)
   */
  static dot(a: IVector2, b: IVector2): number {
    return a.x * b.x + a.y * b.y;
  }

  /**
   * Computes the 2D cross product (scalar) of two vectors
   *
   * Returns the Z component of the 3D cross product (a × b).z
   * Useful for determining orientation (positive = counter-clockwise)
   *
   * @param a - First vector
   * @param b - Second vector
   * @returns Cross product magnitude (a.x * b.y - a.y * b.x)
   */
  static cross(a: IVector2, b: IVector2): number {
    return a.x * b.y - a.y * b.x;
  }

  /**
   * Computes the Euclidean distance between two points
   * @param a - First point
   * @param b - Second point
   * @returns Distance
   */
  static distance(a: IVector2, b: IVector2): number {
    return Math.sqrt(Vector2.distanceSq(a, b));
  }

  /**
   * Computes the squared distance between two points
   *
   * More efficient than distance() when you only need to compare distances
   * or don't need the actual distance value.
   *
   * @param a - First point
   * @param b - Second point
   * @returns Squared distance
   */
  static distanceSq(a: IVector2, b: IVector2): number {
    const dx = a.x - b.x;
    const dy = a.y - b.y;
    return dx * dx + dy * dy;
  }

  /**
   * Linear interpolation between two vectors
   * @param a - Start vector
   * @param b - End vector
   * @param t - Interpolation factor (0 = a, 1 = b)
   * @returns Interpolated vector
   */
  static lerp(a: IVector2, b: IVector2, t: number): Vector2 {
    return new Vector2(
      a.x + (b.x - a.x) * t,
      a.y + (b.y - a.y) * t
    );
  }

  /**
   * Returns the minimum components of two vectors
   * @param a - First vector
   * @param b - Second vector
   * @returns Vector with minimum components
   */
  static min(a: IVector2, b: IVector2): Vector2 {
    return new Vector2(
      Math.min(a.x, b.x),
      Math.min(a.y, b.y)
    );
  }

  /**
   * Returns the maximum components of two vectors
   * @param a - First vector
   * @param b - Second vector
   * @returns Vector with maximum components
   */
  static max(a: IVector2, b: IVector2): Vector2 {
    return new Vector2(
      Math.max(a.x, b.x),
      Math.max(a.y, b.y)
    );
  }

  /**
   * Clamps a vector between min and max vectors
   * @param value - Vector to clamp
   * @param min - Minimum bounds
   * @param max - Maximum bounds
   * @returns Clamped vector
   */
  static clamp(value: IVector2, min: IVector2, max: IVector2): Vector2 {
    return new Vector2(
      Math.max(min.x, Math.min(max.x, value.x)),
      Math.max(min.y, Math.min(max.y, value.y))
    );
  }

  /**
   * Reflects a vector off a surface with the given normal
   * @param vector - Vector to reflect
   * @param normal - Surface normal (should be normalized)
   * @returns Reflected vector
   */
  static reflect(vector: IVector2, normal: IVector2): Vector2 {
    const dot = Vector2.dot(vector, normal);
    return new Vector2(
      vector.x - 2 * dot * normal.x,
      vector.y - 2 * dot * normal.y
    );
  }

  /**
   * Creates a vector from an angle (in radians)
   * @param angle - Angle in radians
   * @param length - Vector length (default: 1)
   * @returns Vector pointing in the direction of the angle
   */
  static fromAngle(angle: number, length: number = 1): Vector2 {
    return new Vector2(
      Math.cos(angle) * length,
      Math.sin(angle) * length
    );
  }

  // === Properties ===

  /**
   * Gets the length (magnitude) of this vector
   */
  get length(): number {
    return Math.sqrt(this.lengthSq);
  }

  /**
   * Gets the squared length of this vector
   *
   * More efficient than length when you only need to compare lengths
   * or don't need the actual length value.
   */
  get lengthSq(): number {
    return this.x * this.x + this.y * this.y;
  }

  /**
   * Gets the angle of this vector in radians
   * @returns Angle in radians (range: -π to π)
   */
  get angle(): number {
    return Math.atan2(this.y, this.x);
  }

  // === Utility Methods ===

  /**
   * Creates a copy of this vector
   * @returns New vector with the same components
   */
  clone(): Vector2 {
    return new Vector2(this.x, this.y);
  }

  /**
   * Checks if this vector equals another vector (within epsilon tolerance)
   * @param other - Vector to compare
   * @param epsilon - Tolerance (default: 1e-10)
   * @returns True if vectors are equal within tolerance
   */
  equals(other: IVector2, epsilon: number = 1e-10): boolean {
    return Math.abs(this.x - other.x) < epsilon &&
           Math.abs(this.y - other.y) < epsilon;
  }

  /**
   * Returns a string representation of this vector
   * @returns String in format "(x, y)"
   */
  toString(): string {
    return `(${this.x.toFixed(2)}, ${this.y.toFixed(2)})`;
  }

  /**
   * Converts this vector to a plain object
   * @returns Object with x and y properties
   */
  toJSON(): { x: number; y: number } {
    return { x: this.x, y: this.y };
  }
}
