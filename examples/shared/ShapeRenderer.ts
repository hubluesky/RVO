import { Agent, Simulator, Vec2, ShapeType } from "rvo";
import { drawCircle, drawPath, drawFilledCircle, drawRotatedRect, drawSector } from "./CanvasDrawing";
import { AgentRender, MultiShapeAgentRender, SightRender, TrapDefinition, TrapShapeType } from "./types";

/**
 * Draw an OBB (Oriented Bounding Box) shape
 */
export function drawOBB(
    context: CanvasRenderingContext2D,
    centerX: number,
    centerY: number,
    halfWidth: number,
    halfHeight: number,
    rotation: number,
    color: string
): void {
    context.save();
    context.translate(centerX, centerY);
    context.rotate(rotation);

    context.beginPath();
    context.rect(-halfWidth, -halfHeight, halfWidth * 2, halfHeight * 2);
    context.strokeStyle = color;
    context.stroke();

    // Draw direction indicator (front arrow)
    context.beginPath();
    context.moveTo(halfWidth, 0);
    context.lineTo(halfWidth + 5, 0);
    context.lineTo(halfWidth + 2, -3);
    context.moveTo(halfWidth + 5, 0);
    context.lineTo(halfWidth + 2, 3);
    context.stroke();

    context.restore();
}

/**
 * Draw a Capsule2D shape (two semicircles connected by lines)
 */
export function drawCapsule2D(
    context: CanvasRenderingContext2D,
    centerX: number,
    centerY: number,
    radius: number,
    halfLength: number,
    rotation: number,
    color: string
): void {
    context.save();
    context.translate(centerX, centerY);
    context.rotate(rotation);

    context.strokeStyle = color;
    context.beginPath();

    // Top semicircle (at -halfLength)
    context.arc(0, -halfLength, radius, Math.PI, 0, false);
    // Right line
    context.lineTo(radius, halfLength);
    // Bottom semicircle (at +halfLength)
    context.arc(0, halfLength, radius, 0, Math.PI, false);
    // Left line (close path)
    context.closePath();
    context.stroke();

    // Draw direction indicator (front arrow at top)
    context.beginPath();
    context.moveTo(0, -halfLength - radius);
    context.lineTo(0, -halfLength - radius - 5);
    context.lineTo(-3, -halfLength - radius - 2);
    context.moveTo(0, -halfLength - radius - 5);
    context.lineTo(3, -halfLength - radius - 2);
    context.stroke();

    context.restore();
}

/**
 * Render a single trap based on its shape type
 */
export function renderTrap(
    context: CanvasRenderingContext2D,
    trap: TrapDefinition,
    offsetX: number,
    offsetY: number
): void {
    const cx = trap.position.x + offsetX;
    const cy = trap.position.y + offsetY;

    // Derive stroke color from fill (slightly more opaque)
    const strokeColor = trap.color.replace(/[\d.]+\)$/, '0.5)');

    switch (trap.shape) {
        case TrapShapeType.Circle:
            drawFilledCircle(context, cx, cy, trap.radius, trap.color, strokeColor);
            break;

        case TrapShapeType.Rectangle:
            drawRotatedRect(
                context, cx, cy,
                trap.width, trap.height, trap.rotation,
                trap.color, strokeColor
            );
            break;

        case TrapShapeType.Sector:
            drawSector(
                context, cx, cy,
                trap.radius, trap.startAngle, trap.sweepAngle,
                trap.color, strokeColor
            );
            break;
    }
}

/**
 * Render all agents and obstacles
 */
export function renderAgents(
    context: CanvasRenderingContext2D,
    center: Vec2,
    simulator: Simulator,
    agentRender: AgentRender[],
    obstacleRender: Vec2[][] | null,
    sightRender: SightRender[] | null,
    traps?: TrapDefinition[] | null
): void {
    // Render traps first (background) - multi-shape support
    if (traps) {
        for (const trap of traps) {
            if (trap.enabled) {
                renderTrap(context, trap, center.x, center.y);
            }
        }
    }

    // Render sight ranges (for non-trap examples)
    if (sightRender) {
        for (const render of sightRender) {
            drawCircle(
                context,
                render.position.x + center.x,
                render.position.y + center.y,
                render.radius,
                render.color
            );
        }
    }

    // Render obstacles
    if (obstacleRender) {
        for (const obstacle of obstacleRender) {
            drawPath(context, obstacle, center, "#883300");
        }
    }

    // Render agents
    for (const render of agentRender) {
        if (!render) continue;  // 跳过被删除的agent
        const agent = simulator.getAgent(render.id);
        const x = agent.position.x + center.x;
        const y = agent.position.y + center.y;

        // Check if this is a multi-shape agent render
        const multiRender = render as MultiShapeAgentRender;
        if (multiRender.shapeType !== undefined) {
            switch (multiRender.shapeType) {
                case ShapeType.Circle:
                    drawCircle(context, x, y, multiRender.radius!, render.color);
                    break;
                case ShapeType.OBB:
                    drawOBB(context, x, y, multiRender.halfWidth!, multiRender.halfHeight!, agent.rotation, render.color);
                    break;
                case ShapeType.Capsule2D:
                    drawCapsule2D(context, x, y, multiRender.radius!, multiRender.halfLength!, agent.rotation, render.color);
                    break;
            }
        } else {
            // Fallback to circle rendering for backward compatibility
            drawCircle(context, x, y, agent.getBoundingRadius(), render.color);
        }
    }
}
