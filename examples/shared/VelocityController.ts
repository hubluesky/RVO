import { Simulator, Vec2, FlowFieldVelocity } from "rvo";

/**
 * Set preferred velocities for all agents toward their goals
 */
const __vecTemp = new Vec2();
export function setPreferredVelocities(simulator: Simulator, goals: Vec2[]): void {
    simulator.forEachAgent((agentNo: number) => {
        if (goals[agentNo] == null) return;
        const agent = simulator.getAgent(agentNo);
        Vec2.subtract(__vecTemp, goals[agentNo], agent.position);

        // Normalize direction and scale to maxSpeed
        const distSq = __vecTemp.lengthSqr();
        if (distSq > 0.0001) {
            const dist = Math.sqrt(distSq);
            __vecTemp.x *= agent.maxSpeed / dist;
            __vecTemp.y *= agent.maxSpeed / dist;
        }

        agent.prefVelocity.set(__vecTemp);
    });
}

/**
 * Set preferred velocities using flow field for pathfinding
 */
const __flowVecTemp = new Vec2();
export function setPreferredVelocitiesWithFlowField(
    simulator: Simulator,
    goals: Vec2[],
    flowFieldVelocity: FlowFieldVelocity | null
): void {
    simulator.forEachAgent((agentNo: number) => {
        if (goals[agentNo] == null) return;

        const agent = simulator.getAgent(agentNo);

        // 如果有流场，尝试使用流场速度
        if (flowFieldVelocity) {
            const velocity = flowFieldVelocity.getVelocityAtPosition(agent.position);

            if (velocity && (velocity.x !== 0 || velocity.y !== 0)) {
                // 如果不在直线通视范围内，使用流场速度
                if (!flowFieldVelocity.hasLineOfSight(agent.position)) {
                    __flowVecTemp.set(velocity.x * agent.maxSpeed, velocity.y * agent.maxSpeed);
                    // 归一化（流场速度可能不是单位向量）
                    const len = __flowVecTemp.length();
                    if (len > 0.001) {
                        __flowVecTemp.x = __flowVecTemp.x / len * agent.maxSpeed;
                        __flowVecTemp.y = __flowVecTemp.y / len * agent.maxSpeed;
                    }
                    agent.prefVelocity.set(__flowVecTemp);
                    return;
                }
            }
        }

        // 直接指向目标（直线通视或无流场）
        Vec2.subtract(__flowVecTemp, goals[agentNo], agent.position);
        const distSq = __flowVecTemp.lengthSqr();
        if (distSq > 0.0001) {
            const dist = Math.sqrt(distSq);
            __flowVecTemp.x *= agent.maxSpeed / dist;
            __flowVecTemp.y *= agent.maxSpeed / dist;
        }

        agent.prefVelocity.set(__flowVecTemp);
    });
}

/**
 * Update agent rotations based on velocity direction
 * OBB and Capsule agents should face their movement direction
 */
export function updateAgentRotations(
    simulator: Simulator,
    agentRender: any[],
    deltaTime: number
): void {
    const rotationSpeed = 8.0; // radians per second

    for (const render of agentRender) {
        if (!render) continue;

        // Check if this is a multi-shape agent
        const multiRender = render;
        if (multiRender.shapeType === undefined) continue;
        if (multiRender.shapeType === 0) continue; // ShapeType.Circle

        const agent = simulator.getAgent(render.id);
        const speed = Math.sqrt(agent.velocity.x * agent.velocity.x + agent.velocity.y * agent.velocity.y);

        // Only update rotation if moving
        if (speed > 0.5) {
            // Calculate target rotation from velocity
            // For OBB: x-axis is forward, so use atan2(y, x)
            // For Capsule: y-axis is forward (upward), so use atan2(y, x) - PI/2
            let targetRotation: number;
            if (multiRender.shapeType === 2) { // ShapeType.Capsule2D
                targetRotation = Math.atan2(agent.velocity.y, agent.velocity.x) + Math.PI / 2;
            } else {
                targetRotation = Math.atan2(agent.velocity.y, agent.velocity.x);
            }

            // Calculate shortest rotation delta
            let deltaRotation = targetRotation - agent.rotation;
            while (deltaRotation > Math.PI) deltaRotation -= Math.PI * 2;
            while (deltaRotation < -Math.PI) deltaRotation += Math.PI * 2;

            // Limit rotation speed
            const maxDelta = rotationSpeed * deltaTime;
            if (Math.abs(deltaRotation) > maxDelta) {
                deltaRotation = Math.sign(deltaRotation) * maxDelta;
            }

            agent.rotation = agent.rotation + deltaRotation;
        }
    }
}
