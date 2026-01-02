import { Simulator, Vector2, ShapeType } from "../src/index";

/**
 * Spatial index type enumeration
 */
export enum SpatialIndexType {
    HashGrid = 'HashGrid2D',
    HashGridOptimized = 'HashGrid2DOptimized',
    HashGridFast = 'HashGrid2DFast',
    HashGridUltra = 'HashGrid2DUltra',
    HashGridPro = 'HashGrid2DPro',
    KdTree = 'KdTree2D',
    BinarySpaceTree = 'BinarySpaceTree2D'
}

/**
 * Layer enumeration for collision filtering
 */
export enum Layer {
    Layer1 = 0,
    Layer2 = 1,
    Layer3 = 2,
    Layer4 = 3,
}

/**
 * Agent rendering information
 */
export interface AgentRender {
    id: number;
    color: string;
    oldColor?: string;
}

/**
 * Multi-shape agent rendering information
 * Extends AgentRender with shape-specific properties
 */
export interface MultiShapeAgentRender extends AgentRender {
    shapeType: ShapeType;
    halfWidth?: number;   // OBB
    halfHeight?: number;  // OBB
    radius?: number;      // Circle/Capsule
    halfLength?: number;  // Capsule
}

/**
 * Sight/Query range rendering information
 */
export interface SightRender {
    position: Vector2;
    radius: number;
    color: string;
}

/**
 * Example setup function return type
 */
export interface ExampleSetupResult {
    goals: Vector2[];
    agentRender: AgentRender[];
    obstacleRender?: Vector2[][];
    sightRender?: SightRender[];
}

/**
 * Setup function type for examples
 */
export type ExampleSetupFunc = (simulator: Simulator) => ExampleSetupResult;

/**
 * Visualization state during animation
 */
export interface VisualizationState {
    simulator: Simulator;
    goals: Vector2[];
    agentRender: AgentRender[];
    obstacleRender: Vector2[][] | null;
    sightRender: SightRender[] | null;
    lastTime: number;
    startTime: number;
}

/**
 * Visualization engine configuration
 */
export interface VisualizationConfig {
    canvas: HTMLCanvasElement;
    frameInfoElement?: HTMLElement;
    onComplete?: (elapsedTime: number, fps: number, agentCount: number) => void;
    onFrame?: (fps: number, agentCount: number, elapsedTime: number) => void;
}

/**
 * Trap shape type enumeration
 */
export enum TrapShapeType {
    Circle = 'circle',
    Rectangle = 'rectangle',
    Sector = 'sector'
}

/**
 * Base trap definition with common properties
 */
export interface TrapDefinitionBase {
    id: number;
    position: Vector2;
    color: string;           // Trap area color (for rendering)
    trapColor: string;       // Agent color when inside trap
    enabled: boolean;
}

/**
 * Circle trap definition
 */
export interface CircleTrapDefinition extends TrapDefinitionBase {
    shape: TrapShapeType.Circle;
    radius: number;
}

/**
 * Rectangle trap definition with rotation support
 */
export interface RectangleTrapDefinition extends TrapDefinitionBase {
    shape: TrapShapeType.Rectangle;
    width: number;           // Full width
    height: number;          // Full height
    rotation: number;        // Rotation angle in radians
}

/**
 * Sector (fan/pie) trap definition
 */
export interface SectorTrapDefinition extends TrapDefinitionBase {
    shape: TrapShapeType.Sector;
    radius: number;
    startAngle: number;      // Start angle in radians
    sweepAngle: number;      // Sweep angle in radians (positive = CCW)
}

/**
 * Union type for all trap shapes
 */
export type TrapDefinition = CircleTrapDefinition | RectangleTrapDefinition | SectorTrapDefinition;

/**
 * Mass Agent Example configuration
 */
export interface MassAgentExampleConfig {
    agentCount: number;      // Default: 1000
    trapsEnabled: boolean;   // Default: true
}

/**
 * Extended example setup result with interactive features
 */
export interface ExtendedExampleSetupResult extends ExampleSetupResult {
    traps?: TrapDefinition[];
    flowFieldVelocity?: any;  // FlowFieldVelocity instance
    onClickHandler?: (worldPosition: Vector2) => void;
    onAgentCountChange?: (count: number) => void;
    onTrapsToggle?: (enabled: boolean) => void;
}
