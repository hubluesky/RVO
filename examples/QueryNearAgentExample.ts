import { Simulator, Vector2 } from "../src/Index";

/**
 * Query Near Agent Example - 查询附近代理示例
 *
 * 演示 queryNearAgent API 的使用
 * - 50个代理在两侧交换位置
 * - 2个查询范围圆（黄色）
 * - 范围内的代理会高亮显示为绿色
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
    oldColor?: string;
}

interface SightRender {
    position: Vector2;
    radius: number;
    color: string;
}

export function setupQueryNearAgentExample(simulator: Simulator) {
    const goals: Vector2[] = [];
    const radius = 8;
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vector2[][] = [];
    const sightRender: SightRender[] = [];
    const speed = 20.0;
    const scale = 40;
    const distance = 170;

    const addAgent = function (layer: Layer, position: Vector2, r: number = radius) {
        return simulator.addAgent(layer, position, r, speed);
    };

    // 创建 5x5 网格的代理（两侧）
    const count = 5;
    for (let i = 0; i < count; ++i) {
        for (let j = 0; j < count; ++j) {
            // 右侧代理
            const position1 = new Vector2(distance + i * scale, j * scale);
            const id1 = addAgent(Layer.Layer1, position1);

            // 左侧代理
            const position2 = new Vector2(-distance - i * scale, j * scale);
            const id2 = addAgent(Layer.Layer1, position2);

            // 交换位置
            goals[id1] = position2;
            goals[id2] = position1;

            // 初始颜色为灰色
            agentRender[id1] = { id: id1, color: "#eeeeee" };
            agentRender[id2] = { id: id2, color: "#eeeeee" };
        }
    }

    // 添加2个查询范围
    sightRender.push({
        position: new Vector2(0, 0),
        radius: 80,
        color: "#eeee00"  // 黄色查询圆
    });
    sightRender.push({
        position: new Vector2(20, 130),
        radius: 50,
        color: "#eeee00"  // 黄色查询圆
    });

    return { goals, agentRender, obstacleRender, sightRender };
}
