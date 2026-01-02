import { Simulator, Vector2, ShapeType } from "../src/index";
import {
    Layer,
    MultiShapeAgentRender,
    ExtendedExampleSetupResult,
    TrapDefinition,
    TrapShapeType
} from "./types";
import { isAgentInTrap, getTrapBoundingRadius } from "./TrapGeometry";

/**
 * Multi-Shape Example Configuration
 */
export interface MultiShapeExampleConfig {
    agentCount: number;  // Total agent count
    trapsEnabled: boolean;  // Enable trap detection
}

// ==================== Obstacle Helper Functions ====================

/**
 * Create a rotated rectangle obstacle
 */
function createRotatedRectangle(center: Vector2, width: number, height: number, rotation: number): Vector2[] {
    const cos = Math.cos(rotation);
    const sin = Math.sin(rotation);
    const hw = width / 2, hh = height / 2;

    return [
        new Vector2(center.x + (-hw) * cos - (-hh) * sin, center.y + (-hw) * sin + (-hh) * cos),
        new Vector2(center.x + (hw) * cos - (-hh) * sin, center.y + (hw) * sin + (-hh) * cos),
        new Vector2(center.x + (hw) * cos - (hh) * sin, center.y + (hw) * sin + (hh) * cos),
        new Vector2(center.x + (-hw) * cos - (hh) * sin, center.y + (-hw) * sin + (hh) * cos),
    ];
}

/**
 * Create a regular polygon obstacle (triangle, hexagon, etc.)
 */
function createRegularPolygon(center: Vector2, radius: number, sides: number, rotation: number): Vector2[] {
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
 * Create an L-shaped obstacle
 */
function createLShape(position: Vector2, width: number, height: number, thickness: number): Vector2[] {
    return [
        new Vector2(position.x, position.y),
        new Vector2(position.x + width, position.y),
        new Vector2(position.x + width, position.y + thickness),
        new Vector2(position.x + thickness, position.y + thickness),
        new Vector2(position.x + thickness, position.y + height),
        new Vector2(position.x, position.y + height)
    ];
}

// ==================== Position Generation ====================

/**
 * Check if a position is inside any obstacle
 */
function isInsideObstacle(pos: Vector2, obstacles: Vector2[][], margin: number): boolean {
    for (const obstacle of obstacles) {
        // Simple AABB check with margin
        let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (const v of obstacle) {
            minX = Math.min(minX, v.x);
            maxX = Math.max(maxX, v.x);
            minY = Math.min(minY, v.y);
            maxY = Math.max(maxY, v.y);
        }
        if (pos.x >= minX - margin && pos.x <= maxX + margin &&
            pos.y >= minY - margin && pos.y <= maxY + margin) {
            return true;
        }
    }
    return false;
}

/**
 * Existing agent position info for collision avoidance
 */
interface AgentPositionInfo {
    position: Vector2;
    radius: number;  // bounding radius
}

/**
 * Check if a position collides with existing agents
 */
function collidesWithAgents(pos: Vector2, radius: number, existingAgents: AgentPositionInfo[]): boolean {
    for (const agent of existingAgents) {
        const dx = pos.x - agent.position.x;
        const dy = pos.y - agent.position.y;
        const minDist = radius + agent.radius + 5; // 5 extra spacing
        if (dx * dx + dy * dy < minDist * minDist) {
            return true;
        }
    }
    return false;
}

/**
 * Generate a random position that avoids obstacles and existing agents
 */
function generateRandomPosition(
    boundingRadius: number,
    obstacles: Vector2[][],
    margin: number,
    spawnRadius: number,
    existingAgents: AgentPositionInfo[]
): Vector2 {
    const maxAttempts = 200;
    for (let i = 0; i < maxAttempts; i++) {
        const angle = Math.random() * Math.PI * 2;
        const dist = 80 + Math.random() * (spawnRadius - 80);
        const pos = new Vector2(
            Math.cos(angle) * dist,
            Math.sin(angle) * dist
        );
        if (!isInsideObstacle(pos, obstacles, margin) &&
            !collidesWithAgents(pos, boundingRadius, existingAgents)) {
            return pos;
        }
    }
    // Fallback: return a position on the edge with random offset
    const angle = Math.random() * Math.PI * 2;
    const offset = Math.random() * 50;
    return new Vector2(Math.cos(angle) * (spawnRadius + offset), Math.sin(angle) * (spawnRadius + offset));
}

// ==================== Trap Creation ====================

/**
 * Create traps with various shapes for the multi-shape example
 */
function createTraps(): TrapDefinition[] {
    return [
        // Circle trap - right side
        {
            id: 0,
            shape: TrapShapeType.Circle,
            position: new Vector2(180, -100),
            radius: 50,
            color: "rgba(255, 0, 0, 0.2)",
            trapColor: "#ff0000",
            enabled: true
        },
        // Rotated rectangle trap - left side
        {
            id: 1,
            shape: TrapShapeType.Rectangle,
            position: new Vector2(-180, -80),
            width: 80,
            height: 45,
            rotation: Math.PI / 5,  // 36 degrees
            color: "rgba(255, 136, 0, 0.2)",
            trapColor: "#ff8800",
            enabled: true
        },
        // Sector trap - bottom center, pointing upward
        {
            id: 2,
            shape: TrapShapeType.Sector,
            position: new Vector2(0, 180),
            radius: 60,
            startAngle: -Math.PI * 3 / 4,  // -135 degrees
            sweepAngle: Math.PI / 2,        // 90 degree sweep
            color: "rgba(255, 0, 255, 0.2)",
            trapColor: "#ff00ff",
            enabled: true
        },
        // Another circle trap - bottom-right corner
        {
            id: 3,
            shape: TrapShapeType.Circle,
            position: new Vector2(180, 150),
            radius: 40,
            color: "rgba(0, 255, 255, 0.2)",
            trapColor: "#00ffff",
            enabled: true
        }
    ];
}

// ==================== Main Setup Function ====================

/**
 * Setup Multi-Shape Example
 * Creates agents with different shapes (Circle, OBB, Capsule2D)
 * Supports click-to-move and dynamic agent count adjustment
 */
export function setupMultiShapeExample(
    simulator: Simulator,
    config: MultiShapeExampleConfig = { agentCount: 30, trapsEnabled: true }
): ExtendedExampleSetupResult {
    const goals: Vector2[] = [];
    const agentRender: MultiShapeAgentRender[] = [];
    const obstacleRender: Vector2[][] = [];

    const speed = 50.0;
    const spawnRadius = 250;
    const defaultGoal = new Vector2(0, 0);

    // ==================== Create Obstacles ====================
    const obstacles = [
        // Center rectangle
        createRotatedRectangle(new Vector2(0, 0), 80, 40, 0),
        // Bottom-left triangle
        createRegularPolygon(new Vector2(-120, 100), 45, 3, Math.PI / 6),
        // Bottom-right hexagon
        createRegularPolygon(new Vector2(120, 100), 40, 6, 0),
        // Top L-shape
        createLShape(new Vector2(-80, -140), 60, 50, 18),
    ];

    for (const obs of obstacles) {
        simulator.addObstacle(Layer.Layer1, obs);
        obstacleRender.push(obs);
    }

    // ==================== Shape Distribution ====================
    // Randomly distribute shapes with varying proportions
    const circleRatio = 0.3 + Math.random() * 0.2;  // 30-50%
    const obbRatio = 0.25 + Math.random() * 0.15;   // 25-40%
    // capsule gets the rest

    const circleCount = Math.floor(config.agentCount * circleRatio);
    const obbCount = Math.floor(config.agentCount * obbRatio);
    const capsuleCount = config.agentCount - circleCount - obbCount;

    // Track existing agent positions to avoid overlapping
    const existingAgents: AgentPositionInfo[] = [];

    // ==================== Create Circle Agents ====================
    const circleColors = ["#00ff00", "#00dd00", "#00bb00", "#009900"];
    for (let i = 0; i < circleCount; i++) {
        const radius = 6 + Math.random() * 4;  // 6-10
        const position = generateRandomPosition(radius, obstacles, radius + 5, spawnRadius, existingAgents);
        const color = circleColors[i % circleColors.length];

        const agentId = simulator.addCircleAgent(
            Layer.Layer1, position, radius, speed, 1, 1, 10
        );
        goals[agentId] = defaultGoal.clone();
        agentRender[agentId] = {
            id: agentId,
            color: color,
            shapeType: ShapeType.Circle,
            radius: radius
        };
        existingAgents.push({ position: position.clone(), radius: radius });
    }

    // ==================== Create OBB Agents ====================
    const obbColors = ["#0088ff", "#0066dd", "#0044bb", "#002299"];
    for (let i = 0; i < obbCount; i++) {
        const halfWidth = 8 + Math.random() * 6;   // 8-14
        const halfHeight = 4 + Math.random() * 3;  // 4-7
        const rotation = Math.random() * Math.PI * 2;
        const boundingRadius = Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
        const position = generateRandomPosition(boundingRadius, obstacles, boundingRadius + 5, spawnRadius, existingAgents);
        const color = obbColors[i % obbColors.length];

        const agentId = simulator.addOBBAgent(
            Layer.Layer1, position, halfWidth, halfHeight, rotation, speed, 1, 1, 10
        );
        goals[agentId] = defaultGoal.clone();
        agentRender[agentId] = {
            id: agentId,
            color: color,
            shapeType: ShapeType.OBB,
            halfWidth: halfWidth,
            halfHeight: halfHeight
        };
        existingAgents.push({ position: position.clone(), radius: boundingRadius });
    }

    // ==================== Create Capsule Agents ====================
    const capsuleColors = ["#ff00ff", "#dd00dd", "#bb00bb", "#990099"];
    for (let i = 0; i < capsuleCount; i++) {
        const radius = 4 + Math.random() * 3;      // 4-7
        const halfLength = 8 + Math.random() * 6;  // 8-14
        const rotation = Math.random() * Math.PI * 2;
        const boundingRadius = radius + halfLength;
        const position = generateRandomPosition(boundingRadius, obstacles, boundingRadius + 5, spawnRadius, existingAgents);
        const color = capsuleColors[i % capsuleColors.length];

        const agentId = simulator.addCapsuleAgent(
            Layer.Layer1, position, radius, halfLength, rotation, speed, 1, 1, 10
        );
        goals[agentId] = defaultGoal.clone();
        agentRender[agentId] = {
            id: agentId,
            color: color,
            shapeType: ShapeType.Capsule2D,
            radius: radius,
            halfLength: halfLength
        };
        existingAgents.push({ position: position.clone(), radius: boundingRadius });
    }

    console.log(`Multi-Shape Example: Created ${circleCount} circles, ${obbCount} OBBs, ${capsuleCount} capsules`);

    // ==================== Create Traps ====================
    const traps = createTraps();
    for (const trap of traps) {
        trap.enabled = config.trapsEnabled;
    }

    // ==================== State for callbacks ====================
    interface ExampleState {
        simulator: Simulator;
        goals: Vector2[];
        agentRender: MultiShapeAgentRender[];
        config: MultiShapeExampleConfig;
        obstacles: Vector2[][];
        traps: TrapDefinition[];
    }

    const exampleState: ExampleState = {
        simulator,
        goals,
        agentRender,
        config,
        obstacles,
        traps
    };

    // ==================== Click Handler ====================
    const onClickHandler = (worldPosition: Vector2): void => {
        // Update all agent goals to the click position
        for (let i = 0; i < exampleState.goals.length; i++) {
            if (exampleState.goals[i]) {
                exampleState.goals[i].set(worldPosition.x, worldPosition.y);
            }
        }

        console.log(`Target updated to: (${worldPosition.x.toFixed(0)}, ${worldPosition.y.toFixed(0)})`);
    };

    // ==================== Agent Count Change Handler ====================
    const onAgentCountChange = (count: number): void => {
        const currentCount = exampleState.agentRender.filter(r => r != null).length;

        if (count > currentCount) {
            // Build list of existing agent positions
            const existingPositions: AgentPositionInfo[] = [];
            for (const render of exampleState.agentRender) {
                if (render) {
                    const pos = exampleState.simulator.getAgentPosition(render.id);
                    const boundingRadius = exampleState.simulator.getAgentBoundingRadius(render.id);
                    existingPositions.push({ position: new Vector2(pos.x, pos.y), radius: boundingRadius });
                }
            }

            // Add more agents (distribute among shapes randomly)
            const toAdd = count - currentCount;
            for (let i = 0; i < toAdd; i++) {
                const shapeChoice = Math.random();
                let agentId: number;
                let render: MultiShapeAgentRender;
                let newBoundingRadius: number;

                if (shapeChoice < 0.33) {
                    // Circle
                    const radius = 6 + Math.random() * 4;
                    const position = generateRandomPosition(radius, exampleState.obstacles, radius + 5, spawnRadius, existingPositions);
                    agentId = exampleState.simulator.addCircleAgent(
                        Layer.Layer1, position, radius, speed, 1, 1, 10
                    );
                    render = {
                        id: agentId,
                        color: "#00ff00",
                        shapeType: ShapeType.Circle,
                        radius: radius
                    };
                    newBoundingRadius = radius;
                    existingPositions.push({ position: position.clone(), radius: newBoundingRadius });
                } else if (shapeChoice < 0.66) {
                    // OBB
                    const halfWidth = 8 + Math.random() * 6;
                    const halfHeight = 4 + Math.random() * 3;
                    const rotation = Math.random() * Math.PI * 2;
                    const boundingRadius = Math.sqrt(halfWidth * halfWidth + halfHeight * halfHeight);
                    const position = generateRandomPosition(boundingRadius, exampleState.obstacles, boundingRadius + 5, spawnRadius, existingPositions);
                    agentId = exampleState.simulator.addOBBAgent(
                        Layer.Layer1, position, halfWidth, halfHeight, rotation, speed, 1, 1, 10
                    );
                    render = {
                        id: agentId,
                        color: "#0088ff",
                        shapeType: ShapeType.OBB,
                        halfWidth: halfWidth,
                        halfHeight: halfHeight
                    };
                    newBoundingRadius = boundingRadius;
                    existingPositions.push({ position: position.clone(), radius: newBoundingRadius });
                } else {
                    // Capsule
                    const radius = 4 + Math.random() * 3;
                    const halfLength = 8 + Math.random() * 6;
                    const rotation = Math.random() * Math.PI * 2;
                    const boundingRadius = radius + halfLength;
                    const position = generateRandomPosition(boundingRadius, exampleState.obstacles, boundingRadius + 5, spawnRadius, existingPositions);
                    agentId = exampleState.simulator.addCapsuleAgent(
                        Layer.Layer1, position, radius, halfLength, rotation, speed, 1, 1, 10
                    );
                    render = {
                        id: agentId,
                        color: "#ff00ff",
                        shapeType: ShapeType.Capsule2D,
                        radius: radius,
                        halfLength: halfLength
                    };
                    newBoundingRadius = boundingRadius;
                    existingPositions.push({ position: position.clone(), radius: newBoundingRadius });
                }

                exampleState.goals[agentId] = exampleState.goals[0]?.clone() || new Vector2(0, 0);
                exampleState.agentRender[agentId] = render;
            }
            console.log(`Added ${toAdd} agents, total: ${count}`);
        } else if (count < currentCount) {
            // Remove agents completely (remove from spatial index and simulator)
            let removed = 0;
            const toRemove = currentCount - count;
            for (let i = exampleState.agentRender.length - 1; i >= 0 && removed < toRemove; i--) {
                if (exampleState.agentRender[i]) {
                    (exampleState.simulator as any).removeAgent(exampleState.agentRender[i].id);
                    delete exampleState.agentRender[i];
                    delete exampleState.goals[i];
                    removed++;
                }
            }
            console.log(`Removed ${removed} agents, total: ${count}`);
        }

        exampleState.config.agentCount = count;
    };

    // ==================== Traps Toggle Handler ====================
    const onTrapsToggle = (enabled: boolean): void => {
        exampleState.config.trapsEnabled = enabled;
        for (const trap of exampleState.traps) {
            trap.enabled = enabled;
        }

        // Restore all agent colors when traps are disabled
        if (!enabled) {
            for (const render of exampleState.agentRender) {
                if (render && render.oldColor) {
                    render.color = render.oldColor;
                    delete render.oldColor;
                }
            }
        }

        console.log(`Traps ${enabled ? 'enabled' : 'disabled'}`);
    };

    return {
        goals,
        agentRender: agentRender as any[],
        obstacleRender,
        traps,
        onClickHandler,
        onAgentCountChange,
        onTrapsToggle
    };
}
