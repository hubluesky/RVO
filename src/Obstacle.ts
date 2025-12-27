import { IVec2Like, Vec2 } from "../packages/core/src/primitives/Vector2";

/**
 * 定义模拟中的静态障碍物。
 */
export class Obstacle {
    next: Obstacle;
    previous: Obstacle;
    convex: boolean;

    public constructor(public readonly id: number, public layer: number) { }

    private _direction_: Vec2 = new Vec2();
    public get direction(): IVec2Like { return this._direction_; }
    public set direction(value: IVec2Like) { this._direction_.set(value); }
    private _point_: Vec2 = new Vec2();
    public get point(): IVec2Like { return this._point_; }
    public set point(value: IVec2Like) { this._point_.set(value); }
}