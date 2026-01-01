import { IVector2, Vector2 } from "../../packages/core/src/primitives/Vector2";
import { FlowFieldMap } from "./FlowFieldMap";

/**
 * 网格方向枚举
 */
enum GridIndex { Center, Up, Down, Left, Right }

/** 方向偏移量 */
const gridIndexOffset: readonly IVector2[] = [
    { x: 0, y: 0 },   // Center
    { x: 0, y: +1 },  // Up
    { x: 0, y: -1 },  // Down
    { x: -1, y: 0 },  // Left
    { x: +1, y: 0 }   // Right
];

/** 邻域方向（基于来源方向优化） */
const gridIndexNeighbors: GridIndex[][] = [];
gridIndexNeighbors[GridIndex.Center] = [GridIndex.Up, GridIndex.Down, GridIndex.Left, GridIndex.Right];
gridIndexNeighbors[GridIndex.Up] = [GridIndex.Up, GridIndex.Left, GridIndex.Right];
gridIndexNeighbors[GridIndex.Down] = [GridIndex.Down, GridIndex.Left, GridIndex.Right];
gridIndexNeighbors[GridIndex.Left] = [GridIndex.Left, GridIndex.Up, GridIndex.Down];
gridIndexNeighbors[GridIndex.Right] = [GridIndex.Right, GridIndex.Up, GridIndex.Down];

/** 8方向邻域偏移 */
const gridIndex8Neighbors: readonly IVector2[] = [
    { x: -1, y: -1 }, { x: 0, y: -1 }, { x: +1, y: -1 },
    { x: -1, y: 0 },                   { x: +1, y: 0 },
    { x: -1, y: +1 }, { x: 0, y: +1 }, { x: +1, y: +1 }
];

/** 障碍物距离值标记 */
const OBSTACLE_VALUE = 0xFFFF0000;

/** BFS队列元素 */
interface QueueItem {
    col: number;
    row: number;
    index: number;
    neighborTypes: readonly GridIndex[];
}

/**
 * FlowFieldVelocity - 流场速度计算
 *
 * 计算从任意位置到目标点的导航速度
 * - heatMap: 距离场（BFS计算）
 * - velocityMap: 速度场（梯度下降）
 * - linearSightMap: 直线通视图
 */
export class FlowFieldVelocity {
    /** 直线通视图 */
    public readonly linearSightMap: boolean[];
    /** 热力图（距离场） */
    public readonly heatMap: number[];
    /** 速度图（方向场） */
    public readonly velocityMap: Vector2[];

    /** 当前目标列 */
    private targetCol: number = -1;
    /** 当前目标行 */
    private targetRow: number = -1;

    /** BFS队列（复用以减少GC） */
    private readonly queue: QueueItem[] = [];
    private readonly queueObstacle: QueueItem[] = [];

    /**
     * 创建流场速度计算器
     */
    public constructor(readonly map: FlowFieldMap) {
        const length = map.mapArrayLength;
        this.heatMap = new Array(length).fill(0);
        this.linearSightMap = new Array(length).fill(false);
        this.velocityMap = new Array(length);
        for (let i = 0; i < length; i++) {
            this.velocityMap[i] = new Vector2(0, 0);
        }
    }

    /**
     * 获取指定网格坐标的速度向量
     */
    public getVelocity(col: number, row: number): Vector2 | null {
        if (!this.map.isCoordValid(col, row)) return null;
        return this.velocityMap[this.map.coordToIndex(col, row)];
    }

    /**
     * 获取指定世界坐标的速度向量
     */
    public getVelocityAtPosition(position: IVector2): Vector2 | null {
        const coord = this.map.positionToCoord(position);
        return this.getVelocity(coord.col, coord.row);
    }

    /**
     * 检查指定位置是否有直线通视到目标
     */
    public hasLineOfSight(position: IVector2): boolean {
        const coord = this.map.positionToCoord(position);
        if (!this.map.isCoordValid(coord.col, coord.row)) return false;
        return this.linearSightMap[this.map.coordToIndex(coord.col, coord.row)];
    }

    /**
     * 获取指定位置的热力值（距离）
     */
    public getHeat(position: IVector2): number {
        const coord = this.map.positionToCoord(position);
        if (!this.map.isCoordValid(coord.col, coord.row)) return Infinity;
        return this.heatMap[this.map.coordToIndex(coord.col, coord.row)];
    }

    /**
     * 更新目标位置（世界坐标）
     */
    public updateTarget(targetPosition: IVector2): void {
        const coord = this.map.positionToCoord(targetPosition);
        this.updateTargetCoord(coord.col, coord.row);
    }

    /**
     * 更新目标位置（网格坐标）
     */
    public updateTargetCoord(col: number, row: number): void {
        // 如果目标没变，跳过计算
        if (this.targetCol === col && this.targetRow === row) return;

        this.targetCol = col;
        this.targetRow = row;

        if (!this.map.isCoordValid(col, row)) return;

        this.updateHeatMap(col, row);
        this.updateVelocityMap();
    }

    /**
     * 强制重新计算（用于障碍物变化后）
     */
    public forceUpdate(): void {
        if (this.targetCol >= 0 && this.targetRow >= 0) {
            this.updateHeatMap(this.targetCol, this.targetRow);
            this.updateVelocityMap();
        }
    }

    /**
     * 使用BFS计算热力图（距离场）
     */
    protected updateHeatMap(col: number, row: number): void {
        // 初始化
        this.heatMap.fill(Infinity);
        this.linearSightMap.fill(false);
        this.queue.length = 0;
        this.queueObstacle.length = 0;

        const index = this.map.coordToIndex(col, row);

        // 起点（目标点）
        this.queue.push({
            col,
            row,
            index,
            neighborTypes: gridIndexNeighbors[GridIndex.Center]
        });
        this.heatMap[index] = 0;
        this.linearSightMap[index] = true;
        this.velocityMap[index].set(0, 0);

        // BFS循环
        do {
            const current = this.queue.shift()!;

            for (const nType of current.neighborTypes) {
                const curCol = current.col + gridIndexOffset[nType].x;
                const curRow = current.row + gridIndexOffset[nType].y;

                if (!this.map.isCoordValid(curCol, curRow)) continue;

                const curIndex = this.map.coordToIndex(curCol, curRow);
                if (this.heatMap[curIndex] !== Infinity) continue;

                // 计算到目标的方向
                const dirCol = Math.sign(col - curCol);
                const dirRow = Math.sign(row - curRow);

                if (this.map.obstacleMap[curIndex] > 0) {
                    // 障碍物格子
                    this.heatMap[curIndex] = OBSTACLE_VALUE;
                    this.queueObstacle.push({
                        col: curCol,
                        row: curRow,
                        index: curIndex,
                        neighborTypes: gridIndexNeighbors[nType]
                    });
                } else {
                    // 普通格子
                    // 检查直线通视性
                    if (!this.map.checkObliqueObstacle(curCol, curRow, dirCol, dirRow)) {
                        const sightIndex = this.map.coordToIndex(curCol + dirCol, curRow + dirRow);
                        this.linearSightMap[curIndex] = this.linearSightMap[sightIndex];
                    } else {
                        this.linearSightMap[curIndex] = false;
                    }

                    // 计算距离
                    this.heatMap[curIndex] = this.heatMap[current.index] >= OBSTACLE_VALUE
                        ? 1
                        : this.heatMap[current.index] + 1;

                    this.queue.push({
                        col: curCol,
                        row: curRow,
                        index: curIndex,
                        neighborTypes: gridIndexNeighbors[nType]
                    });
                }
            }

            // 普通队列空了，处理障碍物队列
            if (this.queue.length === 0 && this.queueObstacle.length > 0) {
                this.queue.push(...this.queueObstacle);
                this.queueObstacle.length = 0;
            }
        } while (this.queue.length > 0);
    }

    /**
     * 计算速度图（梯度下降）
     */
    protected updateVelocityMap(): void {
        for (let r = 0; r < this.map.rowCount; ++r) {
            for (let c = 0; c < this.map.colCount; ++c) {
                const index = this.map.coordToIndex(c, r);
                const velocity = this.velocityMap[index];

                const heat = this.heatMap[index];
                let minHeat = heat;

                // 检查8个邻域，找到热值最低的方向
                for (const n of gridIndex8Neighbors) {
                    const nx = c + n.x;
                    const ny = r + n.y;

                    if (!this.map.isCoordValid(nx, ny)) continue;
                    if (this.map.checkObliqueObstacle(c, r, n.x, n.y)) continue;

                    const nIndex = this.map.coordToIndex(nx, ny);
                    if (this.heatMap[nIndex] < minHeat) {
                        minHeat = this.heatMap[nIndex];
                        velocity.set(n.x, n.y);
                    }
                }
            }
        }
    }

    /**
     * 获取双线性插值的速度（更平滑的移动）
     */
    public getBilinearVelocity(position: IVector2, out?: Vector2): Vector2 | null {
        const result = out || new Vector2();
        const coord = this.map.positionToCoord(position);

        if (!this.map.isCoordValid(coord.col, coord.row)) return null;

        // 获取当前格子中心
        const cellCenter = this.map.coordToPosition(coord.col, coord.row);

        // 计算插值权重
        const fx = (position.x - cellCenter.x) / this.map.cellSize + 0.5;
        const fy = (position.y - cellCenter.y) / this.map.cellSize + 0.5;

        // 确定四个角的网格坐标
        const x0 = fx < 0.5 ? coord.col - 1 : coord.col;
        const x1 = x0 + 1;
        const y0 = fy < 0.5 ? coord.row - 1 : coord.row;
        const y1 = y0 + 1;

        // 调整权重
        const tx = fx < 0.5 ? fx + 0.5 : fx - 0.5;
        const ty = fy < 0.5 ? fy + 0.5 : fy - 0.5;

        // 获取四个角的速度
        const v00 = this.getVelocity(x0, y0);
        const v10 = this.getVelocity(x1, y0);
        const v01 = this.getVelocity(x0, y1);
        const v11 = this.getVelocity(x1, y1);

        // 双线性插值
        result.x = 0;
        result.y = 0;

        const w00 = (1 - tx) * (1 - ty);
        const w10 = tx * (1 - ty);
        const w01 = (1 - tx) * ty;
        const w11 = tx * ty;

        if (v00) { result.x += v00.x * w00; result.y += v00.y * w00; }
        if (v10) { result.x += v10.x * w10; result.y += v10.y * w10; }
        if (v01) { result.x += v01.x * w01; result.y += v01.y * w01; }
        if (v11) { result.x += v11.x * w11; result.y += v11.y * w11; }

        // 归一化
        const len = Math.sqrt(result.x * result.x + result.y * result.y);
        if (len > 0.001) {
            result.x /= len;
            result.y /= len;
        }

        return result;
    }
}
