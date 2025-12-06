import { IVector2, Vector2 } from './Vector2';
import { AABB2D } from './AABB2D';

/**
 * 2D Circle
 *
 * Immutable value type representing a circle in 2D space
 *
 * @example
 * ```typescript
 * const circle = new Circle2D(new Vector2(5, 5), 3);
 * const contains = circle.contains(new Vector2(6, 6)); // true
 * const aabb = circle.toAABB(); // AABB(2, 2, 8, 8)
 * ```
 */
export class Circle2D {
  /**
   * Creates a new circle
   * @param center - Circle center point
   * @param radius - Circle radius (must be non-negative)
   */
  constructor(
    public readonly center: Vector2,
    public readonly radius: number
  ) {
    if (radius < 0) {
      throw new Error(`Invalid circle radius: ${radius} (must be >= 0)`);
    }
  }

  // === Query Methods ===

  /**
   * Tests if this circle contains a point
   * @param point - Point to test
   * @returns True if point is inside or on the boundary
   */
  contains(point: IVector2): boolean {
    return Vector2.distanceSq(this.center, point) <= this.radius * this.radius;
  }

  /**
   * Tests if this circle intersects another circle
   * @param other - Other circle
   * @returns True if circles overlap
   */
  intersects(other: Circle2D): boolean {
    const combinedRadius = this.radius + other.radius;
    return Vector2.distanceSq(this.center, other.center) <= combinedRadius * combinedRadius;
  }

  /**
   * Tests if this circle intersects an AABB
   * @param aabb - AABB to test
   * @returns True if circle and AABB overlap
   */
  intersectsAABB(aabb: AABB2D): boolean {
    return aabb.intersectsCircle(this.center, this.radius);
  }

  /**
   * Computes the squared distance from a point to the circle boundary
   * @param point - Point to measure distance to
   * @returns Squared distance (negative if inside circle)
   */
  distanceSqToBoundary(point: IVector2): number {
    const centerDistSq = Vector2.distanceSq(this.center, point);
    const centerDist = Math.sqrt(centerDistSq);
    const boundaryDist = centerDist - this.radius;
    return boundaryDist * boundaryDist;
  }

  /**
   * Returns the closest point on the circle boundary to a given point
   * @param point - Reference point
   * @returns Closest point on boundary
   */
  closestPointOnBoundary(point: IVector2): Vector2 {
    const direction = new Vector2(
      point.x - this.center.x,
      point.y - this.center.y
    ).normalize();

    return this.center.add(direction.multiply(this.radius));
  }

  // === Properties ===

  /**
   * Gets the area of this circle
   */
  get area(): number {
    return Math.PI * this.radius * this.radius;
  }

  /**
   * Gets the circumference of this circle
   */
  get circumference(): number {
    return 2 * Math.PI * this.radius;
  }

  /**
   * Gets the diameter of this circle
   */
  get diameter(): number {
    return 2 * this.radius;
  }

  // === Transformation Methods ===

  /**
   * Converts this circle to an enclosing AABB
   * @returns AABB that encloses this circle
   */
  toAABB(): AABB2D {
    return AABB2D.fromCircle(this.center, this.radius);
  }

  /**
   * Translates this circle by a given offset
   * @param offset - Translation offset
   * @returns New translated circle
   */
  translate(offset: IVector2): Circle2D {
    return new Circle2D(this.center.add(offset), this.radius);
  }

  /**
   * Scales this circle by a given factor
   * @param scale - Scale factor (must be non-negative)
   * @returns New scaled circle
   */
  scale(scale: number): Circle2D {
    if (scale < 0) {
      throw new Error(`Invalid scale factor: ${scale} (must be >= 0)`);
    }
    return new Circle2D(this.center, this.radius * scale);
  }

  /**
   * Expands this circle by a given amount
   * @param amount - Amount to expand radius (can be negative to shrink)
   * @returns New expanded circle
   */
  expand(amount: number): Circle2D {
    const newRadius = this.radius + amount;
    if (newRadius < 0) {
      throw new Error(`Cannot expand circle: resulting radius would be negative (${newRadius})`);
    }
    return new Circle2D(this.center, newRadius);
  }

  // === Utility Methods ===

  /**
   * Creates a copy of this circle
   * @returns New circle with the same properties
   */
  clone(): Circle2D {
    return new Circle2D(this.center.clone(), this.radius);
  }

  /**
   * Checks if this circle equals another circle (within epsilon tolerance)
   * @param other - Circle to compare
   * @param epsilon - Tolerance (default: 1e-10)
   * @returns True if circles are equal within tolerance
   */
  equals(other: Circle2D, epsilon: number = 1e-10): boolean {
    return this.center.equals(other.center, epsilon) &&
           Math.abs(this.radius - other.radius) < epsilon;
  }

  /**
   * Returns a string representation of this circle
   * @returns String in format "Circle(center, radius)"
   */
  toString(): string {
    return `Circle(${this.center.toString()}, r=${this.radius.toFixed(2)})`;
  }

  /**
   * Converts this circle to a plain object
   * @returns Object with center and radius properties
   */
  toJSON(): { center: { x: number; y: number }; radius: number } {
    return {
      center: this.center.toJSON(),
      radius: this.radius
    };
  }
}
