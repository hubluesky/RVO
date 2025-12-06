import { Simulator, Vector2 } from "../src/Index";

/**
 * Circle Obstacle Example - 圆形障碍示例
 *
 * 20个代理绕过一个大的圆形障碍物
 * - 圆形障碍半径: 200 单位
 * - 代理从外围向中心移动，需要绕过障碍物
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

export function setupCircleObstacleExample(simulator: Simulator) {
    const goals: Vector2[] = [];
    const radius = 10;
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vector2[][] = [];
    const speed = 50.0;
    const agentCount = 20;
    const distance = 280;

    // 创建圆形排列的代理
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

        // 每个代理的速度略有不同
        const agentId = simulator.addAgent(
            Layer.Layer1,
            position,
            radius,
            speed + Math.random() * 8
        );

        agentRender.push({ id: agentId, color: "#ffff00" });
    }

    // 创建圆形障碍物
    // 中心位置: (30, 0), 半径: 200, 顶点数: 100
    const vertices = Simulator.createCircleObstacleVertices(
        new Vector2(30, 0),
        200,
        100
    );
    simulator.addObstacle(Layer.Layer1, vertices);
    obstacleRender.push(vertices);

    return { goals, agentRender, obstacleRender };
}
