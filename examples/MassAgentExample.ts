import { Simulator, Vector2, FlowFieldMap, FlowFieldVelocity } from "../src/index";
import {
    Layer,
    AgentRender,
    SightRender,
    TrapDefinition,
    TrapShapeType,
    MassAgentExampleConfig,
    ExtendedExampleSetupResult
} from "./types";
import { isAgentInTrap, getTrapBoundingRadius } from "./TrapGeometry";

/**
 * Mass Agent Example - 大规模Agent测试示例
 *
 * 功能：
 * - 1000个Agent（可动态调节）
 * - 多个不同形状、旋转、大小的障碍物
 * - 点击画布控制所有Agent移动到目标点
 * - 使用流场寻路算法导航
 * - 陷阱区域检测（实时变色）
 */

// ==================== 示例状态管理 ====================

interface MassAgentExampleState {
    simulator: Simulator;
    flowFieldMap: FlowFieldMap;
    flowFieldVelocity: FlowFieldVelocity;
    traps: TrapDefinition[];
    goals: Vector2[];
    agentRender: AgentRender[];
    config: MassAgentExampleConfig;
}

let exampleState: MassAgentExampleState | null = null;

/**
 * 获取当前示例状态（供外部访问）
 */
export function getMassAgentExampleState(): MassAgentExampleState | null {
    return exampleState;
}

// ==================== 障碍物创建 ====================

/**
 * 创建旋转矩形
 */
function createRotatedRectangle(
    center: Vector2,
    width: number,
    height: number,
    rotation: number
): Vector2[] {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);
    const hw = width / 2;
    const hh = height / 2;

    const corners = [
        { x: -hw, y: -hh },
        { x: +hw, y: -hh },
        { x: +hw, y: +hh },
        { x: -hw, y: +hh }
    ];

    return corners.map(c => new Vector2(
        center.x + c.x * cos - c.y * sin,
        center.y + c.x * sin + c.y * cos
    ));
}

/**
 * 创建正多边形
 */
function createRegularPolygon(
    center: Vector2,
    radius: number,
    sides: number,
    rotation: number
): Vector2[] {
    const vertices: Vector2[] = [];
    for (let i = 0; i < sides; i++) {
        const angle = rotation + (i / sides) * Math.PI * 2;
        vertices.push(new Vector2(
            center.x + radius * Math.cos(angle),
            center.y + radius * Math.sin(angle)
        ));
    }
    return vertices;
}

/**
 * 创建L形障碍物
 */
function createLShape(
    position: Vector2,
    width: number,
    height: number,
    thickness: number
): Vector2[] {
    return [
        new Vector2(position.x, position.y),
        new Vector2(position.x + width, position.y),
        new Vector2(position.x + width, position.y + thickness),
        new Vector2(position.x + thickness, position.y + thickness),
        new Vector2(position.x + thickness, position.y + height),
        new Vector2(position.x, position.y + height)
    ];
}

/**
 * 创建所有障碍物
 */
function createObstacles(): Vector2[][] {
    const obstacles: Vector2[][] = [];

    // 1. 大矩形（旋转15度）- 位置(-150, 100)
    obstacles.push(createRotatedRectangle(
        new Vector2(-150, 100), 80, 40, Math.PI / 12
    ));

    // 2. 小正方形 - 位置(100, -80)
    obstacles.push(createRotatedRectangle(
        new Vector2(100, -80), 50, 50, 0
    ));

    // 3. 六边形 - 位置(0, -150)
    obstacles.push(createRegularPolygon(
        new Vector2(0, -150), 45, 6, Math.PI / 6
    ));

    // 4. L形障碍 - 位置(150, 30)
    obstacles.push(createLShape(
        new Vector2(150, 30), 70, 60, 20
    ));

    // 5. 三角形 - 位置(-100, -100)
    obstacles.push(createRegularPolygon(
        new Vector2(-100, -100), 40, 3, -Math.PI / 2
    ));

    // 6. 八边形（旋转22.5度）- 位置(50, 160)
    obstacles.push(createRegularPolygon(
        new Vector2(50, 160), 40, 8, Math.PI / 8
    ));

    return obstacles;
}

// ==================== 陷阱创建 ====================

/**
 * 创建所有陷阱 - 多样化形状
 */
function createTraps(): TrapDefinition[] {
    return [
        // 圆形陷阱 - 左上
        {
            id: 0,
            shape: TrapShapeType.Circle,
            position: new Vector2(-180, 180),
            radius: 60,
            color: "rgba(255, 0, 0, 0.2)",
            trapColor: "#ff0000",
            enabled: true
        },
        // 旋转长方形陷阱 - 右下
        {
            id: 1,
            shape: TrapShapeType.Rectangle,
            position: new Vector2(200, -150),
            width: 100,
            height: 50,
            rotation: Math.PI / 6,  // 30度
            color: "rgba(255, 136, 0, 0.2)",
            trapColor: "#ff8800",
            enabled: true
        },
        // 扇形陷阱 - 中心偏右上
        {
            id: 2,
            shape: TrapShapeType.Sector,
            position: new Vector2(80, 80),
            radius: 70,
            startAngle: -Math.PI / 4,       // -45度
            sweepAngle: Math.PI / 2,        // 90度张角
            color: "rgba(255, 0, 255, 0.2)",
            trapColor: "#ff00ff",
            enabled: true
        },
        // 另一个圆形陷阱 - 左下
        {
            id: 3,
            shape: TrapShapeType.Circle,
            position: new Vector2(-100, -180),
            radius: 45,
            color: "rgba(0, 255, 255, 0.2)",
            trapColor: "#00ffff",
            enabled: true
        }
    ];
}

// ==================== 辅助函数 ====================

/**
 * 检查位置是否在障碍物内
 */
function isPositionInObstacles(position: Vector2, obstacles: Vector2[][]): boolean {
    for (const obstacle of obstacles) {
        if (pointInPolygon(position, obstacle)) {
            return true;
        }
    }
    return false;
}

/**
 * 点是否在多边形内（射线法）
 */
function pointInPolygon(point: Vector2, vertices: Vector2[]): boolean {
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
 * 生成随机位置（避开障碍物）
 */
function generateRandomPosition(
    spawnRadius: number,
    obstacles: Vector2[][],
    maxAttempts: number = 100
): Vector2 {
    for (let i = 0; i < maxAttempts; i++) {
        const angle = Math.random() * Math.PI * 2;
        const dist = Math.random() * spawnRadius;
        const position = new Vector2(
            Math.cos(angle) * dist,
            Math.sin(angle) * dist
        );

        if (!isPositionInObstacles(position, obstacles)) {
            return position;
        }
    }

    // 如果找不到合适位置，返回边缘位置
    const angle = Math.random() * Math.PI * 2;
    return new Vector2(
        Math.cos(angle) * spawnRadius,
        Math.sin(angle) * spawnRadius
    );
}

// ==================== 主设置函数 ====================

/**
 * 设置大规模Agent示例
 */
export function setupMassAgentExample(
    simulator: Simulator,
    config: MassAgentExampleConfig = { agentCount: 1600, trapsEnabled: true }
): ExtendedExampleSetupResult {
    const goals: Vector2[] = [];
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vector2[][] = [];
    const sightRender: SightRender[] = [];

    const agentRadius = 4;
    const speed = 60.0;
    const spawnRadius = 280;

    // ==================== 流场初始化 ====================

    const mapSize = 800;
    const cellSize = 10;
    const colCount = Math.ceil(mapSize / cellSize);
    const rowCount = Math.ceil(mapSize / cellSize);

    const flowFieldMap = new FlowFieldMap(colCount, rowCount, cellSize);
    const flowFieldVelocity = new FlowFieldVelocity(flowFieldMap);

    // ==================== 创建障碍物 ====================

    const obstacles = createObstacles();
    for (const obs of obstacles) {
        simulator.addObstacle(Layer.Layer1, obs);
        obstacleRender.push(obs);

        // 光栅化到流场
        flowFieldMap.rasterizePolygon(obs, true);
    }

    // ==================== 初始化流场（默认目标为中心） ====================

    const defaultTarget = new Vector2(0, 0);
    flowFieldVelocity.updateTarget(defaultTarget);

    // ==================== 创建Agents ====================

    const agentColors = ["#00ff00", "#00ee00", "#00dd00", "#00cc00", "#00bb00"];

    for (let i = 0; i < config.agentCount; i++) {
        const position = generateRandomPosition(spawnRadius, obstacles);
        const agentId = simulator.addCircleAgent(
            Layer.Layer1,
            position,
            agentRadius,
            speed,
            0.5,      // timeHorizon
            0.5,    // timeHorizonObst - 增加以更早检测障碍物
            10      // maxNeighbors
        );

        goals[agentId] = defaultTarget.clone();
        agentRender[agentId] = {
            id: agentId,
            color: agentColors[i % agentColors.length]
        };
    }

    // ==================== 创建陷阱 ====================

    const traps = createTraps();
    for (const trap of traps) {
        trap.enabled = config.trapsEnabled;
    }
    // 注意：不再使用 sightRender 来渲染陷阱
    // 陷阱渲染现在直接在 main.ts 中根据 trap.shape 进行

    // ==================== 保存状态 ====================

    exampleState = {
        simulator,
        flowFieldMap,
        flowFieldVelocity,
        traps,
        goals,
        agentRender,
        config
    };

    // ==================== 回调处理 ====================

    /**
     * 点击处理：更新所有Agent的目标
     */
    const onClickHandler = (worldPosition: Vector2): void => {
        if (!exampleState) return;

        // 更新流场目标
        exampleState.flowFieldVelocity.updateTarget(worldPosition);

        // 更新所有Agent的目标
        for (let i = 0; i < exampleState.goals.length; i++) {
            if (exampleState.goals[i]) {
                exampleState.goals[i].set(worldPosition.x, worldPosition.y);
            }
        }

        // 解冻所有Agent
        exampleState.simulator.forEachAgent((agentNo) => {
            exampleState!.simulator.unfreezeAgent(agentNo);
            // 恢复颜色
            const render = exampleState!.agentRender[agentNo];
            if (render && render.oldColor) {
                render.color = render.oldColor;
                delete render.oldColor;
            }
        });

        console.log(`目标更新到: (${worldPosition.x.toFixed(0)}, ${worldPosition.y.toFixed(0)})`);
    };

    /**
     * Agent数量变化处理
     */
    const onAgentCountChange = (count: number): void => {
        if (!exampleState) return;

        const currentCount = exampleState.agentRender.filter(r => r != null).length;
        const diff = count - currentCount;

        if (diff > 0) {
            // 添加Agent
            for (let i = 0; i < diff; i++) {
                const position = generateRandomPosition(spawnRadius, obstacles);
                const agentId = exampleState.simulator.addCircleAgent(
                    Layer.Layer1,
                    position,
                    agentRadius,
                    speed,
                    1, 1.5, 10
                );

                exampleState.goals[agentId] = exampleState.goals[0]?.clone() || new Vector2(0, 0);
                exampleState.agentRender[agentId] = {
                    id: agentId,
                    color: agentColors[agentId % agentColors.length]
                };
            }
            console.log(`添加了 ${diff} 个Agent，当前总数: ${count}`);
        } else if (diff < 0) {
            // 移除Agent（从后往前移除）
            let removed = 0;
            for (let i = exampleState.agentRender.length - 1; i >= 0 && removed < -diff; i--) {
                if (exampleState.agentRender[i]) {
                    exampleState.simulator.freezeAgent(i);
                    delete exampleState.agentRender[i];
                    delete exampleState.goals[i];
                    removed++;
                }
            }
            console.log(`移除了 ${removed} 个Agent，当前总数: ${count}`);
        }

        exampleState.config.agentCount = count;
    };

    /**
     * 陷阱开关处理
     */
    const onTrapsToggle = (enabled: boolean): void => {
        if (!exampleState) return;

        exampleState.config.trapsEnabled = enabled;
        for (const trap of exampleState.traps) {
            trap.enabled = enabled;
        }

        // 如果关闭陷阱，恢复所有Agent的颜色
        if (!enabled) {
            for (const render of exampleState.agentRender) {
                if (render && render.oldColor) {
                    render.color = render.oldColor;
                    delete render.oldColor;
                }
            }
        }

        console.log(`陷阱已${enabled ? '启用' : '禁用'}`);
    };

    return {
        goals,
        agentRender,
        obstacleRender,
        sightRender,
        traps,
        flowFieldVelocity,
        onClickHandler,
        onAgentCountChange,
        onTrapsToggle
    };
}

/**
 * 更新陷阱检测（每帧调用）- 支持多形状
 * 正确考虑Agent半径进行相交检测
 */
export function updateTrapDetection(
    simulator: Simulator,
    agentRender: AgentRender[],
    traps: TrapDefinition[]
): void {
    if (!exampleState || !exampleState.config.trapsEnabled) return;

    // 记录当前在陷阱中的Agent
    const agentsInTraps = new Set<number>();

    for (const trap of traps) {
        if (!trap.enabled) continue;

        // 使用包围半径进行空间查询（粗筛）
        // 需要加上最大Agent半径以确保不会遗漏边缘情况
        const maxAgentRadius = 4; // 与创建Agent时使用的半径一致
        const boundingRadius = getTrapBoundingRadius(trap) + maxAgentRadius;

        // 使用空间查询检测陷阱中的Agent
        (simulator as any).queryNearAgent(
            trap.position,
            boundingRadius,
            (agentId: number) => {
                // 获取Agent位置和半径进行精确形状检测
                const agentPos = simulator.getAgentPosition(agentId);
                const agentRadius = simulator.getAgentBoundingRadius(agentId);

                // 精确形状检测（考虑Agent半径）
                if (isAgentInTrap(agentPos, agentRadius, trap)) {
                    agentsInTraps.add(agentId);

                    const render = agentRender[agentId];
                    if (render && render.color !== trap.trapColor) {
                        // 保存原始颜色
                        if (!render.oldColor) {
                            render.oldColor = render.color;
                        }
                        render.color = trap.trapColor;
                    }
                }
            }
        );
    }

    // 恢复离开陷阱的Agent颜色
    for (const render of agentRender) {
        if (render && render.oldColor && !agentsInTraps.has(render.id)) {
            render.color = render.oldColor;
            delete render.oldColor;
        }
    }
}
