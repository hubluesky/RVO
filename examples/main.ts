import {
    Agent,
    ShapeSemantics,
    HashGrid2D,
    HashGrid2DOptimized,
    HashGrid2DFast,
    HashGrid2DUltra,
    HashGrid2DPro,
    KdTree2D,
    BinarySpaceTree2D,
    AxisAlignedSplit,
    IVector2,
    ISpatialIndex2D,
    RVOObstacleAdapter,
    Simulator,
    Vector2,
    FlowFieldVelocity,
    ShapeType
} from "../src/index";
import {
    Layer,
    SpatialIndexType,
    AgentRender,
    MultiShapeAgentRender,
    SightRender,
    ExampleSetupResult,
    ExampleSetupFunc,
    VisualizationState,
    VisualizationConfig,
    TrapDefinition,
    TrapShapeType,
    ExtendedExampleSetupResult
} from "./types";
import {
    isAgentInTrap,
    getTrapBoundingRadius,
    getSectorDirection,
    getSectorHalfAngle
} from "./TrapGeometry";

// Re-export types for convenience
export * from "./types";

// ==================== Agent Semantics for Spatial Index ====================

/**
 * Agent semantics implementation for HashGrid2D spatial index
 * Extends CircleSemantics to add isValid check for frozen agents
 */
export class AgentSemantics extends ShapeSemantics<Agent> {
    isValid(agent: Agent): boolean {
        return !agent.isFreeze;
    }
}

// ==================== Drawing Utilities ====================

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
    path: Vector2[],
    offset: Vector2,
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
    center: Vector2,
    simulator: Simulator,
    agentRender: AgentRender[],
    obstacleRender: Vector2[][] | null,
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
        const position = simulator.getAgentPosition(render.id);
        const x = position.x + center.x;
        const y = position.y + center.y;

        // Check if this is a multi-shape agent render
        const multiRender = render as MultiShapeAgentRender;
        if (multiRender.shapeType !== undefined) {
            const rotation = simulator.getAgentRotation(render.id);
            switch (multiRender.shapeType) {
                case ShapeType.Circle:
                    drawCircle(context, x, y, multiRender.radius!, render.color);
                    break;
                case ShapeType.OBB:
                    drawOBB(context, x, y, multiRender.halfWidth!, multiRender.halfHeight!, rotation, render.color);
                    break;
                case ShapeType.Capsule2D:
                    drawCapsule2D(context, x, y, multiRender.radius!, multiRender.halfLength!, rotation, render.color);
                    break;
            }
        } else {
            // Fallback to circle rendering for backward compatibility
            const radius = simulator.getAgentBoundingRadius(render.id);
            drawCircle(context, x, y, radius, render.color);
        }
    }
}

// ==================== Simulation Control ====================

/**
 * Set preferred velocities for all agents toward their goals
 */
const __vecTemp = new Vector2();
export function setPreferredVelocities(simulator: Simulator, goals: Vector2[]): void {
    simulator.forEachAgent((agentNo) => {
        if (goals[agentNo] == null) return;
        const position = simulator.getAgentPosition(agentNo);
        Vector2.subtract(__vecTemp, goals[agentNo], position);

        // Normalize direction and scale to maxSpeed
        const distSq = __vecTemp.lengthSqr();
        if (distSq > 0.0001) {
            const maxSpeed = simulator.getAgentMaxSpeed(agentNo);
            const dist = Math.sqrt(distSq);
            __vecTemp.x *= maxSpeed / dist;
            __vecTemp.y *= maxSpeed / dist;
        }

        simulator.setAgentPrefVelocity(agentNo, __vecTemp);
    });
}

/**
 * Update agent rotations based on velocity direction
 * OBB and Capsule agents should face their movement direction
 */
export function updateAgentRotations(
    simulator: Simulator,
    agentRender: AgentRender[],
    deltaTime: number
): void {
    const rotationSpeed = 8.0; // radians per second

    for (const render of agentRender) {
        if (!render) continue;

        // Check if this is a multi-shape agent
        const multiRender = render as MultiShapeAgentRender;
        if (multiRender.shapeType === undefined) continue;
        if (multiRender.shapeType === ShapeType.Circle) continue;

        const velocity = simulator.getAgentVelocity(render.id);
        const speed = Math.sqrt(velocity.x * velocity.x + velocity.y * velocity.y);

        // Only update rotation if moving
        if (speed > 0.5) {
            // Calculate target rotation from velocity
            // For OBB: x-axis is forward, so use atan2(y, x)
            // For Capsule: y-axis is forward (upward), so use atan2(y, x) - PI/2
            let targetRotation: number;
            if (multiRender.shapeType === ShapeType.Capsule2D) {
                targetRotation = Math.atan2(velocity.y, velocity.x) + Math.PI / 2;
            } else {
                targetRotation = Math.atan2(velocity.y, velocity.x);
            }

            const currentRotation = simulator.getAgentRotation(render.id);

            // Calculate shortest rotation delta
            let deltaRotation = targetRotation - currentRotation;
            while (deltaRotation > Math.PI) deltaRotation -= Math.PI * 2;
            while (deltaRotation < -Math.PI) deltaRotation += Math.PI * 2;

            // Limit rotation speed
            const maxDelta = rotationSpeed * deltaTime;
            if (Math.abs(deltaRotation) > maxDelta) {
                deltaRotation = Math.sign(deltaRotation) * maxDelta;
            }

            simulator.setAgentRotation(render.id, currentRotation + deltaRotation);
        }
    }
}

/**
 * Set preferred velocities using flow field for pathfinding
 */
const __flowVecTemp = new Vector2();
export function setPreferredVelocitiesWithFlowField(
    simulator: Simulator,
    goals: Vector2[],
    flowFieldVelocity: FlowFieldVelocity | null
): void {
    simulator.forEachAgent((agentNo) => {
        if (goals[agentNo] == null) return;

        const position = simulator.getAgentPosition(agentNo);
        const maxSpeed = simulator.getAgentMaxSpeed(agentNo);

        // 如果有流场，尝试使用流场速度
        if (flowFieldVelocity) {
            const velocity = flowFieldVelocity.getVelocityAtPosition(position);

            if (velocity && (velocity.x !== 0 || velocity.y !== 0)) {
                // 如果不在直线通视范围内，使用流场速度
                if (!flowFieldVelocity.hasLineOfSight(position)) {
                    __flowVecTemp.set(velocity.x * maxSpeed, velocity.y * maxSpeed);
                    // 归一化（流场速度可能不是单位向量）
                    const len = __flowVecTemp.length();
                    if (len > 0.001) {
                        __flowVecTemp.x = __flowVecTemp.x / len * maxSpeed;
                        __flowVecTemp.y = __flowVecTemp.y / len * maxSpeed;
                    }
                    simulator.setAgentPrefVelocity(agentNo, __flowVecTemp);
                    return;
                }
            }
        }

        // 直接指向目标（直线通视或无流场）
        Vector2.subtract(__flowVecTemp, goals[agentNo], position);
        const distSq = __flowVecTemp.lengthSqr();
        if (distSq > 0.0001) {
            const dist = Math.sqrt(distSq);
            __flowVecTemp.x *= maxSpeed / dist;
            __flowVecTemp.y *= maxSpeed / dist;
        }

        simulator.setAgentPrefVelocity(agentNo, __flowVecTemp);
    });
}

/**
 * Check if agents have reached their goals and freeze them
 */
export function reachedGoal(
    simulator: Simulator,
    goals: Vector2[],
    agentRender: AgentRender[],
    deltaTime: number
): boolean {
    const vec2Temp = new Vector2();
    let result = true;

    simulator.forEachAgent((agentNo) => {
        const goalPosition = goals[agentNo];
        if (goalPosition == null) return;

        const position = simulator.getAgentPosition(agentNo);
        Vector2.subtract(vec2Temp, position, goalPosition);
        const direction = vec2Temp;
        const moveOffset = deltaTime * simulator.getAgentMaxSpeed(agentNo);

        if (direction.lengthSqr() > moveOffset * moveOffset) {
            result = false;
        } else {
            simulator.setAgentPosition(agentNo, goalPosition);
            simulator.freezeAgent(agentNo);
            if (agentRender[agentNo]) {
                agentRender[agentNo].color = "#ff0000";
            }
        }
    });

    return result;
}

// ==================== Visualization Engine ====================

/**
 * Main visualization engine class
 */
export class VisualizationEngine {
    private canvas: HTMLCanvasElement;
    private ctx: CanvasRenderingContext2D;
    private center: Vector2;
    private frameInfoElement: HTMLElement | null;

    private animationId: number | null = null;
    private visualizationState: VisualizationState | null = null;
    private frameCount: number = 0;
    private lastFpsTime: number = Date.now();
    private fps: number = 0;

    private currentAgentHandles: Map<number, any> = new Map();
    private currentAgentIndex: ISpatialIndex2D<any> | null = null;

    // Spatial index type
    private spatialIndexType: SpatialIndexType = SpatialIndexType.HashGrid;

    // Current example for restart on index change
    private currentExampleName: string | null = null;
    private currentSetupFunc: ExampleSetupFunc | null = null;

    // Collision detection state
    private collisionAgentIds: number[] = [];

    // Callbacks
    private onComplete?: (elapsedTime: number, fps: number, agentCount: number) => void;
    private onFrame?: (fps: number, agentCount: number, elapsedTime: number) => void;

    // Flow field and trap support
    private flowFieldVelocity: FlowFieldVelocity | null = null;
    private traps: TrapDefinition[] | null = null;
    private clickHandler: ((pos: Vector2) => void) | null = null;
    private onAgentCountChange: ((count: number) => void) | null = null;
    private onTrapsToggle: ((enabled: boolean) => void) | null = null;
    private trappedAgents: Map<number, string> = new Map();

    constructor(config: VisualizationConfig) {
        this.canvas = config.canvas;
        this.ctx = config.canvas.getContext('2d')!;
        this.center = new Vector2(config.canvas.width / 2, config.canvas.height / 2);
        this.frameInfoElement = config.frameInfoElement || null;
        this.onComplete = config.onComplete;
        this.onFrame = config.onFrame;
    }

    /**
     * Initialize a new simulator with spatial indexes
     */
    initSimulator(): Simulator {
        // Create spatial indexes based on type
        const agentSemantics = new AgentSemantics();
        let agentIndex: ISpatialIndex2D<Agent>;

        switch (this.spatialIndexType) {
            case SpatialIndexType.KdTree:
                agentIndex = new KdTree2D(agentSemantics);
                console.log('Using KdTree2D spatial index');
                break;
            case SpatialIndexType.BinarySpaceTree:
                agentIndex = new BinarySpaceTree2D(agentSemantics, new AxisAlignedSplit(agentSemantics));
                console.log('Using BinarySpaceTree2D spatial index');
                break;
            case SpatialIndexType.HashGridOptimized:
                // 对于高密度场景，cellSize 应该基于 Agent 密度而非查询半径
                const densityCellSize = 25;
                agentIndex = new HashGrid2DOptimized(agentSemantics, { cellSize: densityCellSize });
                console.log(`Using HashGrid2DOptimized (cellSize=${densityCellSize})`);
                break;
            case SpatialIndexType.HashGridFast:
                // 高性能版本：使用 Int32Array 直接索引替代 Map
                // 消除 Map.get() 开销，极大提升 cache 局部性
                agentIndex = new HashGrid2DFast(agentSemantics, {
                    cellSize: 25,
                    gridCols: 64,
                    gridRows: 64,
                    originX: -500,
                    originY: -500
                });
                console.log('Using HashGrid2DFast (TypedArray direct indexing)');
                break;
            case SpatialIndexType.HashGridUltra:
                // Ultra 性能版本：借鉴 KDTree 的排序思想
                // 核心优化：
                // 1. 大 cellSize (>= queryRadius) → 每次只检查 1-4 个单元格
                // 2. 按单元格排序存储 → cache 友好的内存访问
                // 3. O(n) 计数排序 → 比 KDTree 的 O(n log n) 更快
                // 4. 完全基于 TypedArray → 零 Map 操作
                {
                    // 计算最优 cellSize: queryRadius = timeHorizon × maxSpeed + agentRadius = 0.5 × 90 + 4 = 49
                    const optimalCellSize = HashGrid2DUltra.calculateOptimalCellSize(0.5, 90, 4);
                    const worldSize = 800;  // 场景大小
                    const gridSize = HashGrid2DUltra.calculateGridSize(worldSize, optimalCellSize);

                    agentIndex = new HashGrid2DUltra(agentSemantics, {
                        cellSize: optimalCellSize,  // ~54
                        gridCols: gridSize,
                        gridRows: gridSize,
                        originX: -worldSize / 2,
                        originY: -worldSize / 2,
                        initialCapacity: 2048
                    });
                    console.log(`Using HashGrid2DUltra (cellSize=${optimalCellSize}, grid=${gridSize}×${gridSize})`);
                }
                break;
            case SpatialIndexType.HashGridPro:
                // Pro 版本：原地重排 + 零复制
                // 核心优化：
                // 1. 原地 cycle sort，不复制数据到 sorted 数组
                // 2. 内存带宽减少 50%
                // 3. O(n) 计数排序 + 惰性重建
                {
                    const optimalCellSize = HashGrid2DPro.calculateOptimalCellSize(0.5, 90, 4);
                    const worldSize = 800;
                    const gridSize = HashGrid2DPro.calculateGridSize(worldSize, optimalCellSize);

                    agentIndex = new HashGrid2DPro(agentSemantics, {
                        cellSize: optimalCellSize,
                        gridCols: gridSize,
                        gridRows: gridSize,
                        originX: -worldSize / 2,
                        originY: -worldSize / 2,
                        initialCapacity: 2048
                    });
                    console.log(`Using HashGrid2DPro (cellSize=${optimalCellSize}, grid=${gridSize}×${gridSize})`);
                }
                break;
            case SpatialIndexType.HashGrid:
            default:
                agentIndex = new HashGrid2D(agentSemantics, { cellSize: 100 });
                console.log('Using HashGrid2D spatial index (cellSize=100)');
                break;
        }

        const obstacleIndex = new RVOObstacleAdapter();

        // Store for later use
        this.currentAgentIndex = agentIndex;
        this.currentAgentHandles = new Map();

        const simulator = new Simulator({ agentIndex, obstacleIndex });

        // Initialize layer collision matrix
        simulator.initLayerMatrix([
            [Layer.Layer1, Layer.Layer3],
            [Layer.Layer2, Layer.Layer3],
            [Layer.Layer3, Layer.Layer2, Layer.Layer1],
            [],
        ]);

        // Wrap addCircleAgent to also add to spatial index
        const originalAddCircleAgent = simulator.addCircleAgent.bind(simulator);
        const self = this;
        (simulator as any).addCircleAgent = function (
            layer: number,
            position: IVector2,
            radius: number,
            maxSpeed: number,
            timeHorizon?: number,
            timeHorizonObst?: number,
            maxNeighbors?: number
        ) {
            const agentNo = originalAddCircleAgent(layer, position, radius, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
            const agent = simulator.getAgent(agentNo);
            const handle = agentIndex.insert(agent);
            self.currentAgentHandles.set(agentNo, handle);
            return agentNo;
        };

        // Wrap addOBBAgent to also add to spatial index
        const originalAddOBBAgent = simulator.addOBBAgent.bind(simulator);
        (simulator as any).addOBBAgent = function (
            layer: number,
            position: IVector2,
            halfWidth: number,
            halfHeight: number,
            rotation: number,
            maxSpeed: number,
            timeHorizon?: number,
            timeHorizonObst?: number,
            maxNeighbors?: number
        ) {
            const agentNo = originalAddOBBAgent(layer, position, halfWidth, halfHeight, rotation, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
            const agent = simulator.getAgent(agentNo);
            const handle = agentIndex.insert(agent);
            self.currentAgentHandles.set(agentNo, handle);
            return agentNo;
        };

        // Wrap addCapsuleAgent to also add to spatial index
        const originalAddCapsuleAgent = simulator.addCapsuleAgent.bind(simulator);
        (simulator as any).addCapsuleAgent = function (
            layer: number,
            position: IVector2,
            radius: number,
            halfLength: number,
            rotation: number,
            maxSpeed: number,
            timeHorizon?: number,
            timeHorizonObst?: number,
            maxNeighbors?: number
        ) {
            const agentNo = originalAddCapsuleAgent(layer, position, radius, halfLength, rotation, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
            const agent = simulator.getAgent(agentNo);
            const handle = agentIndex.insert(agent);
            self.currentAgentHandles.set(agentNo, handle);
            return agentNo;
        };

        // Add removeAgent method to remove agent from both simulator and spatial index
        (simulator as any).removeAgent = (agentNo: number) => {
            const agent = simulator.getAgent(agentNo);
            if (!agent) return;

            // Remove from spatial index
            const handle = this.currentAgentHandles.get(agentNo);
            if (handle !== undefined) {
                agentIndex.remove(handle);
                this.currentAgentHandles.delete(agentNo);
            }

            // Remove from simulator agents array
            const agents = (simulator as any).agents;
            if (agents && agents[agentNo]) {
                delete agents[agentNo];
                (simulator as any)._agentCount--;
            }
        };

        // Add helper to update all agents in spatial index
        (simulator as any).updateSpatialIndex = () => {
            for (const [agentNo, handle] of this.currentAgentHandles) {
                const agent = simulator.getAgent(agentNo);
                if (agent && !agent.isFreeze) {
                    agentIndex.update(handle, agent);
                }
            }
            // Static indexes (KdTree, BinarySpaceTree) need rebuild after updates
            // HashGrid variants are dynamic and don't need rebuild
            if (this.spatialIndexType !== SpatialIndexType.HashGrid &&
                this.spatialIndexType !== SpatialIndexType.HashGridOptimized &&
                this.spatialIndexType !== SpatialIndexType.HashGridFast) {
                agentIndex.rebuild();
            }
        };

        // Add queryNearAgent for backward compatibility
        (simulator as any).queryNearAgent = (point: Vector2, radius: number, callback: (agentId: number) => void) => {
            agentIndex.querySphere(point, radius, (agent: any) => {
                callback(agent.id);
            });
        };

        return simulator;
    }

    /**
     * Render sight agents (highlight agents in query range)
     */
    private renderSightAgent(
        simulator: Simulator,
        agentRender: AgentRender[],
        sightRender: SightRender[] | null
    ): void {
        if (!sightRender) return;

        // Restore previous colors
        for (const agentNo of this.collisionAgentIds) {
            if (agentRender[agentNo]) {
                agentRender[agentNo].color = agentRender[agentNo].oldColor || "#eeeeee";
            }
        }

        // Find agents in sight range
        this.collisionAgentIds.length = 0;
        for (const render of sightRender) {
            (simulator as any).queryNearAgent(render.position, render.radius, (agentId: number) => {
                this.collisionAgentIds.push(agentId);
            });
        }

        // Highlight found agents
        for (const agentNo of this.collisionAgentIds) {
            if (agentRender[agentNo]) {
                if (!agentRender[agentNo].oldColor) {
                    agentRender[agentNo].oldColor = agentRender[agentNo].color;
                }
                agentRender[agentNo].color = "#00ff00";
            }
        }
    }

    /**
     * Animation loop
     */
    private animationLoop = (): void => {
        if (!this.visualizationState) return;

        const { simulator, goals, agentRender, obstacleRender, sightRender, startTime } = this.visualizationState;

        // Clear canvas
        this.ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);

        // Calculate delta time
        const curTime = Date.now();
        const deltaTime = Math.min(0.1, (curTime - this.visualizationState.lastTime) / 1000);
        this.visualizationState.lastTime = curTime;

        // Simulation step - use flow field if available
        if (this.flowFieldVelocity) {
            setPreferredVelocitiesWithFlowField(simulator, goals, this.flowFieldVelocity);
        } else {
            setPreferredVelocities(simulator, goals);
        }
        (simulator as any).updateSpatialIndex();
        simulator.doStep(deltaTime);

        // Update agent rotations for OBB/Capsule agents
        updateAgentRotations(simulator, agentRender, deltaTime);

        // Update trap detection
        if (this.traps && this.traps.length > 0) {
            this.updateTrapDetection(simulator, agentRender);
        } else {
            // Render sight agents (for non-trap examples)
            this.renderSightAgent(simulator, agentRender, sightRender);
        }

        // Check goal reached (skip for Mass Agent example which uses click-to-move)
        let isFinished = false;
        if (!this.clickHandler) {
            isFinished = reachedGoal(simulator, goals, agentRender, deltaTime);
        }

        // Render
        renderAgents(this.ctx, this.center, simulator, agentRender, obstacleRender, sightRender, this.traps);

        // FPS calculation
        this.frameCount++;
        if (curTime - this.lastFpsTime >= 1000) {
            this.fps = Math.round(this.frameCount / ((curTime - this.lastFpsTime) / 1000));
            this.frameCount = 0;
            this.lastFpsTime = curTime;
        }

        // Update frame info
        const agentCount = agentRender.filter(r => r != null).length;
        const elapsedTime = (curTime - startTime) / 1000;

        if (this.frameInfoElement) {
            this.frameInfoElement.textContent = `Time: ${elapsedTime.toFixed(1)}s | FPS: ${this.fps} | Agents: ${agentCount}`;
        }

        // Callback
        if (this.onFrame) {
            this.onFrame(this.fps, agentCount, elapsedTime);
        }

        // Continue or complete
        if (!isFinished) {
            this.animationId = requestAnimationFrame(this.animationLoop);
        } else {
            console.log(`Visualization completed in ${elapsedTime.toFixed(1)}s`);
            if (this.frameInfoElement) {
                this.frameInfoElement.textContent = `Completed in ${elapsedTime.toFixed(1)}s | Final FPS: ${this.fps} | Agents: ${agentCount}`;
            }
            if (this.onComplete) {
                this.onComplete(elapsedTime, this.fps, agentCount);
            }
        }
    };

    /**
     * Update trap detection and agent colors
     */
    private updateTrapDetection(simulator: Simulator, agentRender: AgentRender[]): void {
        if (!this.traps) return;

        const currentlyInTrap = new Set<number>();

        for (const trap of this.traps) {
            if (!trap.enabled) continue;

            // Use bounding radius for spatial query (coarse filter)
            // Add max agent radius to ensure edge cases are not missed
            const maxAgentRadius = 4; // Same as agent creation radius
            const boundingRadius = getTrapBoundingRadius(trap) + maxAgentRadius;

            (simulator as any).queryNearAgent(trap.position, boundingRadius, (agentId: number) => {
                // Get agent position and radius for precise shape test
                const agentPos = simulator.getAgentPosition(agentId);
                const agentRadius = simulator.getAgentBoundingRadius(agentId);

                // Precise shape test (considering agent radius)
                if (isAgentInTrap(agentPos, agentRadius, trap)) {
                    currentlyInTrap.add(agentId);

                    const render = agentRender[agentId];
                    if (render && !this.trappedAgents.has(agentId)) {
                        // Save original color and change to trap color
                        this.trappedAgents.set(agentId, render.color);
                        render.color = trap.trapColor;
                    }
                }
            });
        }

        // Restore colors for agents that left traps
        for (const [agentId, originalColor] of this.trappedAgents) {
            if (!currentlyInTrap.has(agentId)) {
                const render = agentRender[agentId];
                if (render) {
                    render.color = originalColor;
                }
                this.trappedAgents.delete(agentId);
            }
        }
    }

    /**
     * Start visualization with a setup function
     */
    startVisualization(exampleName: string, setupFunc: ExampleSetupFunc): void {
        this.stopVisualization();

        // Save current example for restart on index change
        this.currentExampleName = exampleName;
        this.currentSetupFunc = setupFunc;

        console.log(`\n=== Starting ${exampleName} ===`);

        const simulator = this.initSimulator();
        const result = setupFunc(simulator) as ExtendedExampleSetupResult;
        const { goals, agentRender, obstacleRender, sightRender } = result;

        // Build obstacle tree if obstacles exist
        if (obstacleRender && obstacleRender.length > 0) {
            (simulator.getObstacleIndex() as RVOObstacleAdapter).buildTree((simulator as any).obstacles);
        }

        // Store extended result properties
        this.flowFieldVelocity = result.flowFieldVelocity || null;
        this.traps = result.traps || null;
        this.clickHandler = result.onClickHandler || null;
        this.onAgentCountChange = result.onAgentCountChange || null;
        this.onTrapsToggle = result.onTrapsToggle || null;
        this.trappedAgents.clear();

        this.visualizationState = {
            simulator,
            goals,
            agentRender,
            obstacleRender: obstacleRender || null,
            sightRender: sightRender || null,
            lastTime: Date.now(),
            startTime: Date.now()
        };

        console.log(`Created ${agentRender.length} agents`);
        if (obstacleRender && obstacleRender.length > 0) {
            console.log(`Created ${obstacleRender.length} obstacles`);
        }
        if (this.flowFieldVelocity) {
            console.log('Flow field pathfinding enabled');
        }
        if (this.traps && this.traps.length > 0) {
            console.log(`Created ${this.traps.length} traps`);
        }
        console.log('Starting animation loop...');

        this.animationId = requestAnimationFrame(this.animationLoop);
    }

    /**
     * Stop current visualization
     */
    stopVisualization(): void {
        if (this.animationId) {
            cancelAnimationFrame(this.animationId);
            this.animationId = null;
        }
        this.visualizationState = null;
        this.frameCount = 0;
        this.ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
    }

    /**
     * Set spatial index type and optionally restart current visualization
     */
    setSpatialIndexType(type: SpatialIndexType, restart: boolean = true): void {
        if (this.spatialIndexType === type) return;

        this.spatialIndexType = type;
        console.log(`Spatial index changed to: ${type}`);

        // Restart current visualization if requested and one is running
        if (restart && this.currentExampleName && this.currentSetupFunc) {
            this.startVisualization(this.currentExampleName, this.currentSetupFunc);
        }
    }

    /**
     * Get current spatial index type
     */
    getSpatialIndexType(): SpatialIndexType {
        return this.spatialIndexType;
    }

    /**
     * Get current FPS
     */
    getFps(): number {
        return this.fps;
    }

    /**
     * Check if visualization is running
     */
    isRunning(): boolean {
        return this.animationId !== null;
    }

    /**
     * Update canvas size and recalculate center
     */
    resize(width: number, height: number): void {
        this.canvas.width = width;
        this.canvas.height = height;
        this.center.x = width / 2;
        this.center.y = height / 2;
    }

    /**
     * Get canvas center
     */
    getCenter(): Vector2 {
        return this.center;
    }

    /**
     * Handle canvas click (for examples with click-to-move)
     */
    handleClick(canvasX: number, canvasY: number): void {
        if (!this.clickHandler) return;

        // Convert canvas coordinates to world coordinates
        const worldX = canvasX - this.center.x;
        const worldY = canvasY - this.center.y;

        this.clickHandler(new Vector2(worldX, worldY));
    }

    /**
     * Check if click handler is available
     */
    hasClickHandler(): boolean {
        return this.clickHandler !== null;
    }

    /**
     * Set traps enabled/disabled
     */
    setTrapsEnabled(enabled: boolean): void {
        if (this.onTrapsToggle) {
            this.onTrapsToggle(enabled);
        }

        // Also restore all trapped agents' colors if disabling
        if (!enabled && this.visualizationState) {
            for (const [agentId, originalColor] of this.trappedAgents) {
                const render = this.visualizationState.agentRender[agentId];
                if (render) {
                    render.color = originalColor;
                }
            }
            this.trappedAgents.clear();
        }
    }

    /**
     * Update agent count
     */
    updateAgentCount(count: number): void {
        if (this.onAgentCountChange) {
            this.onAgentCountChange(count);
        }
    }

    /**
     * Get current click handler
     */
    getClickHandler(): ((pos: Vector2) => void) | null {
        return this.clickHandler;
    }
}

// ==================== Factory Function ====================

/**
 * Create a visualization engine instance
 */
export function createVisualizationEngine(config: VisualizationConfig): VisualizationEngine {
    return new VisualizationEngine(config);
}
