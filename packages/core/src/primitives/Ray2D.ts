import { IVector2, Vector2 } from './Vector2';
import { AABB2D } from './AABB2D';
import { Circle2D } from './Circle2D';

/**
 * Raycast hit information
 */
export interface RaycastHit {
  /** Distance along the ray where the hit occurred */
  readonly distance: number;

  /** World position of the hit point */
  readonly point: Vector2;

  /** Surface normal at the hit point */
  readonly normal: Vector2;
}

/**
 * 2D Ray
 *
 * Represents an infinite ray starting from an origin point and extending
 * in a direction.
 *
 * @example
 * ```typescript
 * const ray = new Ray2D(new Vector2(0, 0), new Vector2(1, 0));
 * const point = ray.getPoint(5); // (5, 0)
 * const hit = ray.intersectAABB(new AABB2D(3, -1, 7, 1));
 * if (hit) {
 *   console.log(`Hit at distance ${hit.distance}`);
 * }
 * ```
 */
export class Ray2D {
  /**
   * Creates a new ray
   * @param origin - Ray starting point
   * @param direction - Ray direction (will be normalized)
   */
  constructor(
    public readonly origin: Vector2,
    public readonly direction: Vector2
  ) {
    // Normalize direction
    const len = direction.length;
    if (len < 1e-10) {
      throw new Error('Ray direction must be non-zero');
    }
    this.direction = direction.divide(len);
  }

  /**
   * Gets a point along the ray at a given distance
   * @param distance - Distance from origin
   * @returns Point at the given distance
   */
  getPoint(distance: number): Vector2 {
    return this.origin.add(this.direction.multiply(distance));
  }

  /**
   * Intersects this ray with an AABB
   *
   * Uses the slab method for efficient AABB-ray intersection
   *
   * @param aabb - AABB to test
   * @returns Hit information, or null if no intersection
   */
  intersectAABB(aabb: AABB2D): RaycastHit | null {
    // Slab method
    let tmin = 0;
    let tmax = Infinity;
    let normalAxis: 'x' | 'y' | null = null;
    let normalSign = 1;

    // X axis
    if (Math.abs(this.direction.x) > 1e-10) {
      const invDirX = 1 / this.direction.x;
      let t1 = (aabb.minX - this.origin.x) * invDirX;
      let t2 = (aabb.maxX - this.origin.x) * invDirX;

      if (t1 > t2) {
        [t1, t2] = [t2, t1];
      }

      if (t1 > tmin) {
        tmin = t1;
        normalAxis = 'x';
        normalSign = this.direction.x > 0 ? -1 : 1;
      }
      tmax = Math.min(tmax, t2);

      if (tmin > tmax) return null;
    } else {
      // Ray parallel to X axis
      if (this.origin.x < aabb.minX || this.origin.x > aabb.maxX) {
        return null;
      }
    }

    // Y axis
    if (Math.abs(this.direction.y) > 1e-10) {
      const invDirY = 1 / this.direction.y;
      let t1 = (aabb.minY - this.origin.y) * invDirY;
      let t2 = (aabb.maxY - this.origin.y) * invDirY;

      if (t1 > t2) {
        [t1, t2] = [t2, t1];
      }

      if (t1 > tmin) {
        tmin = t1;
        normalAxis = 'y';
        normalSign = this.direction.y > 0 ? -1 : 1;
      }
      tmax = Math.min(tmax, t2);

      if (tmin > tmax) return null;
    } else {
      // Ray parallel to Y axis
      if (this.origin.y < aabb.minY || this.origin.y > aabb.maxY) {
        return null;
      }
    }

    // We have an intersection
    if (tmin < 0) {
      // Ray origin is inside AABB
      return null;
    }

    const point = this.getPoint(tmin);
    const normal = normalAxis === 'x'
      ? new Vector2(normalSign, 0)
      : new Vector2(0, normalSign);

    return {
      distance: tmin,
      point,
      normal
    };
  }

  /**
   * Intersects this ray with a circle
   *
   * @param circle - Circle to test
   * @returns Hit information, or null if no intersection
   */
  intersectCircle(circle: Circle2D): RaycastHit | null {
    // Vector from ray origin to circle center
    const oc = this.origin.subtract(circle.center);

    // Quadratic equation coefficients: at^2 + bt + c = 0
    const a = Vector2.dot(this.direction, this.direction); // Should be 1 (normalized)
    const b = 2 * Vector2.dot(oc, this.direction);
    const c = Vector2.dot(oc, oc) - circle.radius * circle.radius;

    // Discriminant
    const discriminant = b * b - 4 * a * c;

    if (discriminant < 0) {
      // No intersection
      return null;
    }

    // Two solutions (entry and exit points)
    const sqrtDiscriminant = Math.sqrt(discriminant);
    const t1 = (-b - sqrtDiscriminant) / (2 * a);
    const t2 = (-b + sqrtDiscriminant) / (2 * a);

    // We want the closest positive t
    let t: number;
    if (t1 >= 0) {
      t = t1; // Entry point
    } else if (t2 >= 0) {
      t = t2; // Ray origin inside circle, use exit point
    } else {
      // Both intersections behind ray origin
      return null;
    }

    const point = this.getPoint(t);
    const normal = point.subtract(circle.center).normalize();

    return {
      distance: t,
      point,
      normal
    };
  }

  /**
   * Tests if this ray intersects an AABB (faster than full intersection)
   * @param aabb - AABB to test
   * @param maxDistance - Maximum ray distance (default: Infinity)
   * @returns True if ray intersects AABB within maxDistance
   */
  intersectsAABB(aabb: AABB2D, maxDistance: number = Infinity): boolean {
    const hit = this.intersectAABB(aabb);
    return hit !== null && hit.distance <= maxDistance;
  }

  /**
   * Tests if this ray intersects a circle (faster than full intersection)
   * @param circle - Circle to test
   * @param maxDistance - Maximum ray distance (default: Infinity)
   * @returns True if ray intersects circle within maxDistance
   */
  intersectsCircle(circle: Circle2D, maxDistance: number = Infinity): boolean {
    const hit = this.intersectCircle(circle);
    return hit !== null && hit.distance <= maxDistance;
  }

  // === Utility Methods ===

  /**
   * Creates a copy of this ray
   * @returns New ray with the same properties
   */
  clone(): Ray2D {
    return new Ray2D(this.origin.clone(), this.direction.clone());
  }

  /**
   * Returns a string representation of this ray
   * @returns String in format "Ray(origin, direction)"
   */
  toString(): string {
    return `Ray(origin: ${this.origin.toString()}, dir: ${this.direction.toString()})`;
  }

  /**
   * Converts this ray to a plain object
   * @returns Object with origin and direction properties
   */
  toJSON(): { origin: { x: number; y: number }; direction: { x: number; y: number } } {
    return {
      origin: this.origin.toJSON(),
      direction: this.direction.toJSON()
    };
  }
}
