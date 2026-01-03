import {
    Agent,
    HashGrid2D,
    KdTree2D,
    BinarySpaceTree2D,
    AxisAlignedSplit,
    ISpatialIndex2D,
    RVOObstacleAdapter,
    Simulator,
    Vec2,
    FlowFieldVelocity
} from "rvo";
import { AgentSemantics } from "./AgentSemantics";
import { renderAgents } from "./ShapeRenderer";
import { setPreferredVelocities, setPreferredVelocitiesWithFlowField, updateAgentRotations } from "./VelocityController";
import { reachedGoal } from "./GoalManager";
import { isAgentInTrap, getTrapBoundingRadius } from "./TrapGeometry";
import {
    Layer,
    SpatialIndexType,
    AgentRender,
    SightRender,
    ExampleSetupFunc,
    VisualizationState,
    VisualizationConfig,
    TrapDefinition,
    ExtendedExampleSetupResult
} from "./types";

/**
 * Main visualization engine class
 */
export class VisualizationEngine {
    private canvas: HTMLCanvasElement;
    private ctx: CanvasRenderingContext2D;
    private center: Vec2;
    private frameInfoElement: HTMLElement | null;

    private animationId: number | null = null;
    private visualizationState: VisualizationState | null = null;
    private frameCount: number = 0;
    private lastFpsTime: number = Date.now();
    private fps: number = 0;

    // 保存空间索引引用用于直接查询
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
    private clickHandler: ((pos: Vec2) => void) | null = null;
    private onAgentCountChange: ((count: number) => void) | null = null;
    private onTrapsToggle: ((enabled: boolean) => void) | null = null;
    private trappedAgents: Map<number, string> = new Map();

    constructor(config: VisualizationConfig) {
        this.canvas = config.canvas;
        this.ctx = config.canvas.getContext('2d')!;
        this.center = new Vec2(config.canvas.width / 2, config.canvas.height / 2);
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
            case SpatialIndexType.HashGrid:
            default:
                // 高性能版本：借鉴 KDTree 的排序思想
                // 核心优化：
                // 1. 大 cellSize (>= queryRadius) → 每次只检查 1-4 个单元格
                // 2. 按单元格排序存储 → cache 友好的内存访问
                // 3. O(n) 计数排序 → 比 KDTree 的 O(n log n) 更快
                // 4. 完全基于 TypedArray → 零 Map 操作
                {
                    // 计算最优 cellSize: queryRadius = timeHorizon × maxSpeed + agentRadius = 0.5 × 90 + 4 = 49
                    const optimalCellSize = HashGrid2D.calculateOptimalCellSize(0.5, 90, 4);
                    const worldSize = 800;  // 场景大小
                    const gridSize = HashGrid2D.calculateGridSize(worldSize, optimalCellSize);

                    agentIndex = new HashGrid2D(agentSemantics, {
                        cellSize: optimalCellSize,  // ~54
                        gridCols: gridSize,
                        gridRows: gridSize,
                        originX: -worldSize / 2,
                        originY: -worldSize / 2,
                        initialCapacity: 2048
                    });
                    console.log(`Using HashGrid2D (cellSize=${optimalCellSize}, grid=${gridSize}×${gridSize})`);
                }
                break;
        }

        const obstacleIndex = new RVOObstacleAdapter();

        // 保存空间索引引用用于直接查询
        this.currentAgentIndex = agentIndex;

        const simulator = new Simulator({ agentIndex, obstacleIndex });

        // Initialize layer collision matrix
        simulator.initLayerMatrix([
            [Layer.Layer1, Layer.Layer3],
            [Layer.Layer2, Layer.Layer3],
            [Layer.Layer3, Layer.Layer2, Layer.Layer1],
            [],
        ]);

        return simulator;
    }

    /**
     * Render sight agents (highlight agents in query range)
     */
    private renderSightAgent(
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
            // 直接使用空间索引查询
            this.currentAgentIndex?.querySphere(render.position, render.radius, (agent: Agent) => {
                this.collisionAgentIds.push(agent.id);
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
        // 先执行模拟，更新 Agent 位置
        simulator.doStep(deltaTime);
        // 再重建空间索引 (HashGrid 是空操作, KdTree 会惰性重建)
        this.currentAgentIndex?.rebuild();

        // Update agent rotations for OBB/Capsule agents
        updateAgentRotations(simulator, agentRender, deltaTime);

        // Update trap detection
        if (this.traps && this.traps.length > 0) {
            this.updateTrapDetection(agentRender);
        } else {
            // Render sight agents (for non-trap examples)
            this.renderSightAgent(agentRender, sightRender);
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
    private updateTrapDetection(agentRender: AgentRender[]): void {
        if (!this.traps) return;

        const currentlyInTrap = new Set<number>();

        for (const trap of this.traps) {
            if (!trap.enabled) continue;

            // Use bounding radius for spatial query (coarse filter)
            // Add max agent radius to ensure edge cases are not missed
            const maxAgentRadius = 4; // Same as agent creation radius
            const boundingRadius = getTrapBoundingRadius(trap) + maxAgentRadius;

            // 直接使用空间索引查询
            this.currentAgentIndex?.querySphere(trap.position, boundingRadius, (agent: Agent) => {
                // Get agent position and radius for precise shape test
                const agentPos = agent.position;
                const agentRadius = agent.getBoundingRadius();

                // Precise shape test (considering agent radius)
                if (isAgentInTrap(agentPos, agentRadius, trap)) {
                    currentlyInTrap.add(agent.id);

                    const render = agentRender[agent.id];
                    if (render && !this.trappedAgents.has(agent.id)) {
                        // Save original color and change to trap color
                        this.trappedAgents.set(agent.id, render.color);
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
            (simulator.getObstacleIndex() as RVOObstacleAdapter).buildTree(simulator.obstacles);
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
    getCenter(): Vec2 {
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

        this.clickHandler(new Vec2(worldX, worldY));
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
    getClickHandler(): ((pos: Vec2) => void) | null {
        return this.clickHandler;
    }
}

/**
 * Create a visualization engine instance
 */
export function createVisualizationEngine(config: VisualizationConfig): VisualizationEngine {
    return new VisualizationEngine(config);
}
