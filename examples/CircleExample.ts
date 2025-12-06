import { Simulator, Vector2 } from "../src/Index";

/**
 * Circle Example - 圆形示例
 *
 * 85个代理从圆形排列出发，相互交换位置
 * - Layer1 (青色): 17个代理向中心移动
 * - Layer2 (黄色): 68个代理向外围移动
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

export function setupCircleExample(simulator: Simulator) {
    const goals: Vector2[] = [];
    const radius = 5;
    const agentRender: AgentRender[] = [];
    const speed = 50.0;
    const agentCount = 85;
    const distance = 280;

    for (let i = 0; i < agentCount; ++i) {
        // 圆形排列的位置
        const position = new Vector2(
            Math.cos(i * 2 * Math.PI / agentCount),
            Math.sin(i * 2 * Math.PI / agentCount)
        );

        const render = { id: i, color: "#ffff00" };
        agentRender.push(render);

        let layer: Layer;

        // 每5个代理中有1个向中心移动
        if (i % 5 === 0) {
            goals.push(position.clone().multiply(+100));
            render.color = "#00ffff"; // 青色 - 向中心
            layer = Layer.Layer1;
        } else {
            render.color = "#ffff00"; // 黄色 - 向外围
            goals.push(position.clone().multiply(-distance));
            layer = Layer.Layer2;
        }

        // 添加随机偏移
        const offset = new Vector2(Math.random(), Math.random());
        position.multiply(distance).add(offset);

        // 创建代理
        simulator.addAgent(layer, position, radius, speed, 1, 0, 10);
    }

    return { goals, agentRender };
}
