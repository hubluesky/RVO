import { IVector2, Vector2 } from "../../packages/core/src/primitives/Vector2";

/**
 * FlowFieldMap - 流场网格地图
 *
 * 管理网格地图和障碍物信息
 * - 世界坐标与网格坐标转换
 * - 障碍物计数（支持重叠）
 * - 多边形障碍物光栅化
 */
export class FlowFieldMap {
    /** 障碍物计数数组 */
    public readonly obstacleMap: number[];

    /** 网格列偏移（用于居中） */
    private readonly colOffset: number;
    /** 网格行偏移（用于居中） */
    private readonly rowOffset: number;

    public get mapArrayLength(): number {
        return this.obstacleMap.length;
    }

    /**
     * 创建流场地图
     * @param colCount 列数
     * @param rowCount 行数
     * @param cellSize 单元格大小
     */
    public constructor(
        readonly colCount: number,
        readonly rowCount: number,
        readonly cellSize: number
    ) {
        const totalCount = this.colCount * this.rowCount;
        this.obstacleMap = new Array(totalCount).fill(0);

        // 计算偏移量，使网格居中（原点在中心）
        this.colOffset = -colCount * cellSize * 0.5;
        this.rowOffset = -rowCount * cellSize * 0.5;
    }

    /**
     * 世界坐标转网格坐标
     */
    public positionToCoord(position: IVector2): { col: number; row: number } {
        return {
            col: Math.floor((position.x - this.colOffset) / this.cellSize),
            row: Math.floor((position.y - this.rowOffset) / this.cellSize)
        };
    }

    /**
     * 网格坐标转世界坐标（返回单元格中心）
     */
    public coordToPosition(col: number, row: number, out?: Vector2): Vector2 {
        const result = out || new Vector2();
        result.x = col * this.cellSize + this.colOffset + this.cellSize * 0.5;
        result.y = row * this.cellSize + this.rowOffset + this.cellSize * 0.5;
        return result;
    }

    /**
     * 网格坐标转线性索引
     */
    public coordToIndex(col: number, row: number): number {
        return row * this.colCount + col;
    }

    /**
     * 线性索引转网格坐标
     */
    public indexToCoord(index: number): { col: number; row: number } {
        return {
            col: index % this.colCount,
            row: Math.floor(index / this.colCount)
        };
    }

    /**
     * 检查网格坐标是否有效
     */
    public isCoordValid(col: number, row: number): boolean {
        return col >= 0 && row >= 0 && col < this.colCount && row < this.rowCount;
    }

    /**
     * 添加障碍物
     */
    public addObstacle(col: number, row: number): void {
        if (!this.isCoordValid(col, row)) return;
        this.addObstacleAtIndex(this.coordToIndex(col, row));
    }

    /**
     * 按索引添加障碍物
     */
    public addObstacleAtIndex(index: number): void {
        if (index < 0 || index >= this.mapArrayLength) return;
        this.obstacleMap[index] += 1;
    }

    /**
     * 移除障碍物
     */
    public removeObstacle(col: number, row: number): void {
        if (!this.isCoordValid(col, row)) return;
        this.removeObstacleAtIndex(this.coordToIndex(col, row));
    }

    /**
     * 按索引移除障碍物
     */
    public removeObstacleAtIndex(index: number): void {
        if (index < 0 || index >= this.mapArrayLength) return;
        this.obstacleMap[index] -= 1;
    }

    /**
     * 修改障碍物状态
     */
    public modifyObstacle(col: number, row: number, isObstacle: boolean): void {
        if (!this.isCoordValid(col, row)) return;
        this.modifyObstacleAtIndex(this.coordToIndex(col, row), isObstacle);
    }

    /**
     * 按索引修改障碍物状态
     */
    public modifyObstacleAtIndex(index: number, isObstacle: boolean): void {
        if (index < 0 || index >= this.mapArrayLength) return;
        this.obstacleMap[index] += isObstacle ? +1 : -1;
    }

    /**
     * 检查是否是障碍物
     */
    public isObstacle(col: number, row: number): boolean {
        if (!this.isCoordValid(col, row)) return false;
        return this.isObstacleAtIndex(this.coordToIndex(col, row));
    }

    /**
     * 按索引检查是否是障碍物
     */
    public isObstacleAtIndex(index: number): boolean {
        return this.obstacleMap[index] > 0;
    }

    /**
     * 检查斜向移动是否被阻挡
     * 防止穿过对角线相邻的两个障碍物
     */
    public checkObliqueObstacle(col: number, row: number, offsetCol: number, offsetRow: number): boolean {
        if (offsetCol * offsetRow === 0) return false;
        return this.isObstacleAtIndex(this.coordToIndex(col + offsetCol, row)) ||
               this.isObstacleAtIndex(this.coordToIndex(col, row + offsetRow));
    }

    /**
     * 光栅化多边形障碍物到网格
     * @param vertices 多边形顶点（世界坐标）
     * @param add true添加障碍物，false移除障碍物
     */
    public rasterizePolygon(vertices: readonly IVector2[], add: boolean = true): void {
        if (vertices.length < 3) return;

        // 计算多边形的边界框
        let minX = Infinity, minY = Infinity;
        let maxX = -Infinity, maxY = -Infinity;

        for (const v of vertices) {
            minX = Math.min(minX, v.x);
            minY = Math.min(minY, v.y);
            maxX = Math.max(maxX, v.x);
            maxY = Math.max(maxY, v.y);
        }

        // 转换为网格坐标范围
        const minCoord = this.positionToCoord({ x: minX, y: minY });
        const maxCoord = this.positionToCoord({ x: maxX, y: maxY });

        // 扩展一格以确保覆盖边界
        const startCol = Math.max(0, minCoord.col - 1);
        const endCol = Math.min(this.colCount - 1, maxCoord.col + 1);
        const startRow = Math.max(0, minCoord.row - 1);
        const endRow = Math.min(this.rowCount - 1, maxCoord.row + 1);

        // 遍历边界框内的所有网格
        const cellRadius = this.cellSize * Math.SQRT2 * 0.5;

        for (let row = startRow; row <= endRow; row++) {
            for (let col = startCol; col <= endCol; col++) {
                const cellCenter = this.coordToPosition(col, row);

                // 检查网格中心是否在多边形内或与多边形边相交
                if (this.cellIntersectsPolygon(cellCenter, cellRadius, vertices)) {
                    this.modifyObstacle(col, row, add);
                }
            }
        }
    }

    /**
     * 检查圆形是否与多边形相交
     */
    private cellIntersectsPolygon(center: Vector2, radius: number, vertices: readonly IVector2[]): boolean {
        // 首先检查圆心是否在多边形内
        if (this.pointInPolygon(center, vertices)) {
            return true;
        }

        // 检查圆是否与多边形的任一边相交
        for (let i = 0; i < vertices.length; i++) {
            const j = (i + 1) % vertices.length;
            const distSq = this.distSqPointLineSegment(center, vertices[i], vertices[j]);
            if (distSq <= radius * radius) {
                return true;
            }
        }

        return false;
    }

    /**
     * 点是否在多边形内（射线法）
     */
    private pointInPolygon(point: IVector2, vertices: readonly IVector2[]): boolean {
        let inside = false;
        const n = vertices.length;

        for (let i = 0, j = n - 1; i < n; j = i++) {
            const vi = vertices[i];
            const vj = vertices[j];

            if (((vi.y > point.y) !== (vj.y > point.y)) &&
                (point.x < (vj.x - vi.x) * (point.y - vi.y) / (vj.y - vi.y) + vi.x)) {
                inside = !inside;
            }
        }

        return inside;
    }

    /**
     * 点到线段的距离平方
     */
    private distSqPointLineSegment(point: IVector2, a: IVector2, b: IVector2): number {
        const dx = b.x - a.x;
        const dy = b.y - a.y;
        const lenSq = dx * dx + dy * dy;

        if (lenSq === 0) {
            // a和b是同一点
            const px = point.x - a.x;
            const py = point.y - a.y;
            return px * px + py * py;
        }

        // 计算投影参数t
        let t = ((point.x - a.x) * dx + (point.y - a.y) * dy) / lenSq;
        t = Math.max(0, Math.min(1, t));

        // 计算最近点
        const nearestX = a.x + t * dx;
        const nearestY = a.y + t * dy;

        const distX = point.x - nearestX;
        const distY = point.y - nearestY;

        return distX * distX + distY * distY;
    }

    /**
     * 清空所有障碍物
     */
    public clear(): void {
        this.obstacleMap.fill(0);
    }
}
