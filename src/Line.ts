import { Vec2 } from "../packages/core/src/primitives/Vector2";

/**
 * 定义有向直线。
 */
export class Line {
    public constructor(private _point: Vec2 = new Vec2(), private _direction: Vec2 = new Vec2()) { }
    public get direction(): Vec2 { return this._direction; }
    public set direction(value: Vec2) { this._direction.set(value); }
    public get point(): Vec2 { return this._point; }
    public set point(value: Vec2) { this._point.set(value); }
}