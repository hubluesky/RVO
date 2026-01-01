import { IVec2Like } from "../src/index";
import {
    TrapDefinition,
    TrapShapeType,
    CircleTrapDefinition,
    RectangleTrapDefinition,
    SectorTrapDefinition
} from "./types";

/**
 * Check if a point is inside a rotated rectangle
 *
 * Algorithm: Transform point to rectangle's local space, then check AABB
 */
export function pointInRotatedRect(
    point: IVec2Like,
    center: IVec2Like,
    width: number,
    height: number,
    rotation: number
): boolean {
    // Translate point relative to rectangle center
    const dx = point.x - center.x;
    const dy = point.y - center.y;

    // Rotate point to rectangle's local coordinate system (inverse rotation)
    const cos = Math.cos(-rotation);
    const sin = Math.sin(-rotation);
    const localX = dx * cos - dy * sin;
    const localY = dx * sin + dy * cos;

    // Check if point is within half-extents
    const halfWidth = width / 2;
    const halfHeight = height / 2;

    return Math.abs(localX) <= halfWidth && Math.abs(localY) <= halfHeight;
}

/**
 * Check if a circle intersects with a rotated rectangle
 *
 * Algorithm:
 * 1. Transform circle center to rectangle's local coordinate system
 * 2. Find closest point on AABB to circle center
 * 3. Check if distance from circle center to closest point <= circle radius
 */
export function circleIntersectsRotatedRect(
    circleCenter: IVec2Like,
    circleRadius: number,
    rectCenter: IVec2Like,
    width: number,
    height: number,
    rotation: number
): boolean {
    // Translate circle center relative to rectangle center
    const dx = circleCenter.x - rectCenter.x;
    const dy = circleCenter.y - rectCenter.y;

    // Rotate to rectangle's local coordinate system (inverse rotation)
    const cos = Math.cos(-rotation);
    const sin = Math.sin(-rotation);
    const localX = dx * cos - dy * sin;
    const localY = dx * sin + dy * cos;

    // Find closest point on AABB to circle center
    const halfWidth = width / 2;
    const halfHeight = height / 2;
    const closestX = Math.max(-halfWidth, Math.min(localX, halfWidth));
    const closestY = Math.max(-halfHeight, Math.min(localY, halfHeight));

    // Check distance from circle center to closest point
    const distX = localX - closestX;
    const distY = localY - closestY;
    const distSq = distX * distX + distY * distY;

    return distSq <= circleRadius * circleRadius;
}

/**
 * Check if an angle is within a sector's angular range
 * Handles wraparound and both positive/negative sweep angles
 */
function isAngleInSector(angle: number, startAngle: number, sweepAngle: number): boolean {
    const TWO_PI = Math.PI * 2;

    // Normalize angle to [0, 2PI)
    let normalizedAngle = ((angle % TWO_PI) + TWO_PI) % TWO_PI;
    let normalizedStart = ((startAngle % TWO_PI) + TWO_PI) % TWO_PI;

    // Handle negative sweep (clockwise)
    let effectiveStart = normalizedStart;
    let effectiveSweep = sweepAngle;
    if (sweepAngle < 0) {
        effectiveStart = ((normalizedStart + sweepAngle) % TWO_PI + TWO_PI) % TWO_PI;
        effectiveSweep = -sweepAngle;
    }

    const endAngle = effectiveStart + effectiveSweep;

    if (endAngle <= TWO_PI) {
        // No wraparound
        return normalizedAngle >= effectiveStart && normalizedAngle <= endAngle;
    } else {
        // Wraparound case
        return normalizedAngle >= effectiveStart || normalizedAngle <= (endAngle % TWO_PI);
    }
}

/**
 * Check if a point is inside a sector (fan shape)
 *
 * Algorithm:
 * 1. Check if distance from center <= radius
 * 2. Check if angle from center is within [startAngle, startAngle + sweepAngle]
 */
export function pointInSector(
    point: IVec2Like,
    center: IVec2Like,
    radius: number,
    startAngle: number,
    sweepAngle: number
): boolean {
    // Check distance
    const dx = point.x - center.x;
    const dy = point.y - center.y;
    const distSq = dx * dx + dy * dy;

    if (distSq > radius * radius) {
        return false;
    }

    // Check angle
    const angle = Math.atan2(dy, dx);

    return isAngleInSector(angle, startAngle, sweepAngle);
}

/**
 * Check if a circle intersects with a line segment
 * Used for checking circle intersection with sector edges
 */
function circleIntersectsLineSegment(
    circleCenter: IVec2Like,
    circleRadius: number,
    lineStart: IVec2Like,
    lineEnd: IVec2Like
): boolean {
    // Vector from line start to end
    const ldx = lineEnd.x - lineStart.x;
    const ldy = lineEnd.y - lineStart.y;

    // Vector from line start to circle center
    const cdx = circleCenter.x - lineStart.x;
    const cdy = circleCenter.y - lineStart.y;

    // Project circle center onto line
    const lineLenSq = ldx * ldx + ldy * ldy;
    if (lineLenSq === 0) {
        // Degenerate line segment (point)
        return cdx * cdx + cdy * cdy <= circleRadius * circleRadius;
    }

    // Parameter t for closest point on infinite line
    let t = (cdx * ldx + cdy * ldy) / lineLenSq;

    // Clamp to segment
    t = Math.max(0, Math.min(1, t));

    // Closest point on segment
    const closestX = lineStart.x + t * ldx;
    const closestY = lineStart.y + t * ldy;

    // Check distance
    const distX = circleCenter.x - closestX;
    const distY = circleCenter.y - closestY;
    const distSq = distX * distX + distY * distY;

    return distSq <= circleRadius * circleRadius;
}

/**
 * Check if a circle intersects with a sector (fan shape)
 *
 * Algorithm:
 * 1. Quick reject: if circle is too far from sector center
 * 2. If circle center is within sector angle, check distance
 * 3. Check intersection with sector's two edge lines
 * 4. Check intersection with sector's arc
 */
export function circleIntersectsSector(
    circleCenter: IVec2Like,
    circleRadius: number,
    sectorCenter: IVec2Like,
    sectorRadius: number,
    startAngle: number,
    sweepAngle: number
): boolean {
    const dx = circleCenter.x - sectorCenter.x;
    const dy = circleCenter.y - sectorCenter.y;
    const dist = Math.sqrt(dx * dx + dy * dy);

    // Quick reject: too far from sector center
    if (dist > sectorRadius + circleRadius) {
        return false;
    }

    // If circle overlaps sector center, definitely intersects
    if (dist <= circleRadius) {
        return true;
    }

    // Check if circle center's angle is within sector
    const angle = Math.atan2(dy, dx);
    if (isAngleInSector(angle, startAngle, sweepAngle)) {
        // Circle center is within angular range, check distance to arc
        if (dist <= sectorRadius + circleRadius) {
            return true;
        }
    }

    // Check intersection with sector's two edge lines
    const endAngle = startAngle + sweepAngle;

    // Edge 1: from center to startAngle direction
    const edge1End = {
        x: sectorCenter.x + Math.cos(startAngle) * sectorRadius,
        y: sectorCenter.y + Math.sin(startAngle) * sectorRadius
    };
    if (circleIntersectsLineSegment(circleCenter, circleRadius, sectorCenter, edge1End)) {
        return true;
    }

    // Edge 2: from center to endAngle direction
    const edge2End = {
        x: sectorCenter.x + Math.cos(endAngle) * sectorRadius,
        y: sectorCenter.y + Math.sin(endAngle) * sectorRadius
    };
    if (circleIntersectsLineSegment(circleCenter, circleRadius, sectorCenter, edge2End)) {
        return true;
    }

    // Check if circle intersects with the arc
    // The arc can be approximated by checking if the closest point on the arc is within circle radius
    // Closest point on arc: if circle center's angle is within sector, it's on the arc at that angle
    // Otherwise, it's one of the edge endpoints
    if (dist > circleRadius && dist <= sectorRadius + circleRadius) {
        // Circle might intersect the arc
        if (isAngleInSector(angle, startAngle, sweepAngle)) {
            // Point on arc at circle center's angle
            const arcPointDist = Math.abs(dist - sectorRadius);
            if (arcPointDist <= circleRadius) {
                return true;
            }
        }
    }

    return false;
}

/**
 * Check if a point is inside any trap shape (legacy, for backwards compatibility)
 */
export function isPointInTrap(point: IVec2Like, trap: TrapDefinition): boolean {
    return isAgentInTrap(point, 0, trap);
}

/**
 * Check if an agent (circle) intersects with any trap shape
 * This properly considers the agent's radius, not just the center point
 *
 * @param agentPos - Agent center position
 * @param agentRadius - Agent radius
 * @param trap - Trap definition
 * @returns true if agent circle intersects with trap shape
 */
export function isAgentInTrap(agentPos: IVec2Like, agentRadius: number, trap: TrapDefinition): boolean {
    switch (trap.shape) {
        case TrapShapeType.Circle: {
            // Circle-Circle intersection: distance <= sum of radii
            const dx = agentPos.x - trap.position.x;
            const dy = agentPos.y - trap.position.y;
            const distSq = dx * dx + dy * dy;
            const combinedRadius = trap.radius + agentRadius;
            return distSq <= combinedRadius * combinedRadius;
        }

        case TrapShapeType.Rectangle:
            // Circle-RotatedRect intersection
            return circleIntersectsRotatedRect(
                agentPos,
                agentRadius,
                trap.position,
                trap.width,
                trap.height,
                trap.rotation
            );

        case TrapShapeType.Sector:
            // Circle-Sector intersection
            return circleIntersectsSector(
                agentPos,
                agentRadius,
                trap.position,
                trap.radius,
                trap.startAngle,
                trap.sweepAngle
            );
    }
}

/**
 * Get the bounding radius for any trap shape (for spatial query optimization)
 */
export function getTrapBoundingRadius(trap: TrapDefinition): number {
    switch (trap.shape) {
        case TrapShapeType.Circle:
            return trap.radius;

        case TrapShapeType.Rectangle:
            // Bounding circle radius for rotated rectangle
            return Math.sqrt(
                (trap.width / 2) * (trap.width / 2) +
                (trap.height / 2) * (trap.height / 2)
            );

        case TrapShapeType.Sector:
            return trap.radius;
    }
}

/**
 * Get the direction vector for sector trap (for querySector)
 */
export function getSectorDirection(trap: SectorTrapDefinition): { x: number; y: number } {
    // Direction is the center of the sector arc
    const centerAngle = trap.startAngle + trap.sweepAngle / 2;
    return {
        x: Math.cos(centerAngle),
        y: Math.sin(centerAngle)
    };
}

/**
 * Get half angle for sector trap (for querySector)
 */
export function getSectorHalfAngle(trap: SectorTrapDefinition): number {
    return Math.abs(trap.sweepAngle) / 2;
}
