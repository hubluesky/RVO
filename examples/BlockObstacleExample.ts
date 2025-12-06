import { Simulator, Vector2 } from "../src/Index";

/**
 * Block Obstacle Example - 方块障碍示例
 *
 * 2个代理绕过一个中心方形障碍物
 * - 简单的障碍避让演示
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

export function setupBlockObstacleExample(simulator: Simulator) {
    const goals: Vector2[] = [];
    const radius = 10;
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vector2[][] = [];
    const speed = 50.0;
    const agentCount = 2;
    const distance = 280;

    // 创建2个代理（对角位置）
    for (let i = 0; i < agentCount; ++i) {
        const position = new Vector2(
            Math.cos(i * 2 * Math.PI / agentCount),
            Math.sin(i * 2 * Math.PI / agentCount)
        );

        // 目标是对面的位置
        goals.push(position.clone().multiply(-distance));

        // 添加随机偏移
        const offset = new Vector2(Math.random(), Math.random());
        position.multiply(distance).add(offset);

        // 速度略有变化
        const agentId = simulator.addAgent(
            Layer.Layer1,
            position,
            radius,
            speed + Math.random() * 8
        );

        agentRender.push({ id: agentId, color: "#ffff00" });
    }

    // 创建中心方形障碍物
    const ow = 50, oh = 50, ox = 0, oy = 0;
    const obstacle1: Vector2[] = [];
    obstacle1.push(new Vector2(-ow + ox, -oh + oy));
    obstacle1.push(new Vector2(+ow + ox, -oh + oy));
    obstacle1.push(new Vector2(+ow + ox, +oh + oy));
    obstacle1.push(new Vector2(-ow + ox, +oh + oy));
    simulator.addObstacle(Layer.Layer1, obstacle1);
    obstacleRender.push(obstacle1);

    return { goals, agentRender, obstacleRender };
}
