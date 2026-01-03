import { Vec2 } from "rvo";

/**
 * Draw a circle on canvas
 */
export function drawCircle(
    context: CanvasRenderingContext2D,
    x: number,
    y: number,
    radius: number,
    color: string = "#ffff00"
): void {
    context.beginPath();
    context.arc(x, y, radius, 0, Math.PI * 2, false);
    context.strokeStyle = color;
    context.stroke();
}

/**
 * Draw a path/polygon on canvas
 */
export function drawPath(
    context: CanvasRenderingContext2D,
    path: Vec2[],
    offset: Vec2,
    color: string = "#ffff00"
): void {
    context.strokeStyle = color;
    context.beginPath();
    context.moveTo(path[0].x + offset.x, path[0].y + offset.y);
    for (let i = 0; i < path.length; i++) {
        context.lineTo(path[i].x + offset.x, path[i].y + offset.y);
    }
    context.closePath();
    context.stroke();
}

/**
 * Draw a filled circle
 */
export function drawFilledCircle(
    context: CanvasRenderingContext2D,
    x: number,
    y: number,
    radius: number,
    fillColor: string,
    strokeColor?: string
): void {
    context.beginPath();
    context.arc(x, y, radius, 0, Math.PI * 2, false);
    context.fillStyle = fillColor;
    context.fill();
    if (strokeColor) {
        context.strokeStyle = strokeColor;
        context.stroke();
    }
}

/**
 * Draw a filled rotated rectangle
 */
export function drawRotatedRect(
    context: CanvasRenderingContext2D,
    centerX: number,
    centerY: number,
    width: number,
    height: number,
    rotation: number,
    fillColor: string,
    strokeColor?: string
): void {
    context.save();
    context.translate(centerX, centerY);
    context.rotate(rotation);

    const hw = width / 2;
    const hh = height / 2;

    context.beginPath();
    context.rect(-hw, -hh, width, height);
    context.fillStyle = fillColor;
    context.fill();

    if (strokeColor) {
        context.strokeStyle = strokeColor;
        context.stroke();
    }

    context.restore();
}

/**
 * Draw a filled sector (fan/pie shape)
 */
export function drawSector(
    context: CanvasRenderingContext2D,
    centerX: number,
    centerY: number,
    radius: number,
    startAngle: number,
    sweepAngle: number,
    fillColor: string,
    strokeColor?: string
): void {
    context.beginPath();
    context.moveTo(centerX, centerY);
    context.arc(centerX, centerY, radius, startAngle, startAngle + sweepAngle, sweepAngle < 0);
    context.closePath();

    context.fillStyle = fillColor;
    context.fill();

    if (strokeColor) {
        context.strokeStyle = strokeColor;
        context.stroke();
    }
}
