import { Simulator, Vector2 } from "../src/Index";

/**
 * Avoidance Weight Example - 避让权重示例
 *
 * 演示不同避让权重的效果
 * - 黄色代理: 避让权重 1.0 (主动避让)
 * - 青色代理: 避让权重 0.0 (不避让，直线前进)
 */

enum Layer {
    Layer1 = 0,
    Layer2 = 1,
    Layer3 = 2,
    Layer4 = 3,
}

interface AgentRender {
    id: number;
    color: string;
}

export function setupAvoidenceWeightExample(simulator: Simulator) {
    const goals: Vector2[] = [];
    const radius = 20;
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vector2[][] = [];
    const speed = 50.0;
    const agentCount = 3;  // 3对代理
    const distance = 280;
    const heightOffset = 100;

    // 创建3对代理，每对在不同高度
    for (let i = 0; i < agentCount; ++i) {
        // 代理1: 右侧，避让权重 1.0
        const position1 = new Vector2(distance + i, heightOffset * i);
        const id1 = simulator.addAgent(Layer.Layer1, position1, radius, speed);
        simulator.setAgentAvoidenceWeight(id1, 1.0);  // 主动避让
        agentRender.push({ id: id1, color: "#ffff00" });  // 黄色

        // 代理2: 左侧，避让权重 0.0
        const position2 = new Vector2(-distance - i, heightOffset * i);
        const id2 = simulator.addAgent(Layer.Layer1, position2, radius, speed);
        simulator.setAgentAvoidenceWeight(id2, 0.0);  // 不避让
        agentRender.push({ id: id2, color: "#00ffff" });  // 青色

        // 设置目标：交换位置
        goals[id1] = position2;
        goals[id2] = position1;

        // 可视化路径线
        obstacleRender.push([position1, position2]);
    }

    return { goals, agentRender, obstacleRender };
}
