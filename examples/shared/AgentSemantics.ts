import { Agent, ShapeSemantics } from "rvo";

/**
 * Agent semantics implementation for HashGrid2D spatial index
 * Extends CircleSemantics to add isValid check for frozen agents
 */
export class AgentSemantics extends ShapeSemantics<Agent> {
    isValid(agent: Agent): boolean {
        return !agent.isFreeze;
    }
}
