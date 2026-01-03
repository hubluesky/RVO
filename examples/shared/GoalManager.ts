import { Simulator, Vec2 } from "rvo";
import { AgentRender } from "./types";

/**
 * Check if agents have reached their goals and freeze them
 */
export function reachedGoal(
    simulator: Simulator,
    goals: Vec2[],
    agentRender: AgentRender[],
    deltaTime: number
): boolean {
    const vec2Temp = new Vec2();
    let result = true;

    simulator.forEachAgent((agentNo: number) => {
        const goalPosition = goals[agentNo];
        if (goalPosition == null) return;

        const agent = simulator.getAgent(agentNo);
        Vec2.subtract(vec2Temp, agent.position, goalPosition);
        const direction = vec2Temp;
        const moveOffset = deltaTime * agent.maxSpeed;

        if (direction.lengthSqr() > moveOffset * moveOffset) {
            result = false;
        } else {
            agent.position.set(goalPosition);
            simulator.freezeAgent(agentNo);
            if (agentRender[agentNo]) {
                agentRender[agentNo].color = "#ff0000";
            }
        }
    });

    return result;
}
