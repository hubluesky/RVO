import {
    Agent,
    CircleSemantics,
    HashGrid2D,
    KdTree2D,
    BinarySpaceTree2D,
    AxisAlignedSplit,
    IVector2,
    ISpatialIndex2D,
    RVOObstacleAdapter,
    Simulator,
    Vector2
} from "../src/index";
import {
    Layer,
    SpatialIndexType,
    AgentRender,
    SightRender,
    ExampleSetupResult,
    ExampleSetupFunc,
    VisualizationState,
    VisualizationConfig
} from "./types";

// Re-export types for convenience
export * from "./types";

// ==================== Agent Semantics for Spatial Index ====================

/**
 * Agent semantics implementation for HashGrid2D spatial index
 * Extends CircleSemantics to add isValid check for frozen agents
 */
export class AgentSemantics extends CircleSemantics<Agent> {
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
 * Render all agents and obstacles
 */
export function renderAgents(
    context: CanvasRenderingContext2D,
    center: Vector2,
    simulator: Simulator,
    agentRender: AgentRender[],
    obstacleRender: Vector2[][] | null,
    sightRender: SightRender[] | null
): void {
    // Render sight ranges first (background)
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
        const position = simulator.getAgentPosition(render.id);
        const radius = simulator.getAgentRadius(render.id);
        drawCircle(
            context,
            position.x + center.x,
            position.y + center.y,
            radius,
            render.color
        );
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
            agentRender[agentNo].color = "#ff0000";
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
            case SpatialIndexType.HashGrid:
            default:
                agentIndex = new HashGrid2D(agentSemantics, { cellSize: 20 });
                console.log('Using HashGrid2D spatial index');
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

        // Wrap addAgent to also add to spatial index
        const originalAddAgent = simulator.addAgent.bind(simulator);
        const self = this;
        (simulator as any).addAgent = function (
            layer: number,
            position: IVector2,
            radius: number,
            maxSpeed: number,
            timeHorizon?: number,
            timeHorizonObst?: number,
            maxNeighbors?: number
        ) {
            const agentNo = originalAddAgent(layer, position, radius, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
            const agent = simulator.getAgent(agentNo);
            const handle = agentIndex.insert(agent);
            self.currentAgentHandles.set(agentNo, handle);
            return agentNo;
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
            if (this.spatialIndexType !== SpatialIndexType.HashGrid) {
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

        // Simulation step
        setPreferredVelocities(simulator, goals);
        (simulator as any).updateSpatialIndex();
        simulator.doStep(deltaTime);

        // Render sight agents
        this.renderSightAgent(simulator, agentRender, sightRender);

        // Check goal reached
        const isFinished = reachedGoal(simulator, goals, agentRender, deltaTime);

        // Render
        renderAgents(this.ctx, this.center, simulator, agentRender, obstacleRender, sightRender);

        // FPS calculation
        this.frameCount++;
        if (curTime - this.lastFpsTime >= 1000) {
            this.fps = Math.round(this.frameCount / ((curTime - this.lastFpsTime) / 1000));
            this.frameCount = 0;
            this.lastFpsTime = curTime;
        }

        // Update frame info
        const agentCount = agentRender.length;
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
     * Start visualization with a setup function
     */
    startVisualization(exampleName: string, setupFunc: ExampleSetupFunc): void {
        this.stopVisualization();

        // Save current example for restart on index change
        this.currentExampleName = exampleName;
        this.currentSetupFunc = setupFunc;

        console.log(`\n=== Starting ${exampleName} ===`);

        const simulator = this.initSimulator();
        const { goals, agentRender, obstacleRender, sightRender } = setupFunc(simulator);

        // Build obstacle tree if obstacles exist
        if (obstacleRender && obstacleRender.length > 0) {
            (simulator.getObstacleIndex() as RVOObstacleAdapter).buildTree((simulator as any).obstacles);
        }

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
}

// ==================== Factory Function ====================

/**
 * Create a visualization engine instance
 */
export function createVisualizationEngine(config: VisualizationConfig): VisualizationEngine {
    return new VisualizationEngine(config);
}
