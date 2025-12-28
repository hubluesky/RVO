import { Simulator, Vector2 } from "../src/index";

/**
 * Spatial index type enumeration
 */
export enum SpatialIndexType {
    HashGrid = 'HashGrid2D',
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
