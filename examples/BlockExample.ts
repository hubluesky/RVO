import { Simulator, Vector2 } from "../src/Index";

/**
 * Block Example - 方块示例
 *
 * 100个代理从四个象限交换位置
 * - 4个方形障碍物位于中心区域
 * - 代理需要绕过障碍物到达对角位置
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

export function setupBlockExample(simulator: Simulator) {
    const goals: Vector2[] = [];
    const radius = 5;
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vector2[][] = [];
    const speed = 100;
    const scale = 25;
    const distance = 170;

    const addAgent = function (layer: Layer, position: Vector2) {
        return simulator.addAgent(layer, position, radius, speed, 1, 0.1, 10);
    };

    // 创建 5x5 的代理网格（四个象限）
    const count = 5;
    for (let i = 0; i < count; ++i) {
        for (let j = 0; j < count; ++j) {
            // 第一象限 (右上)
            const position1 = new Vector2(distance + i * scale, distance + j * scale);
            const id1 = addAgent(Layer.Layer1, position1);

            // 第二象限 (左上)
            const position2 = new Vector2(-distance - i * scale, distance + j * scale);
            const id2 = addAgent(Layer.Layer1, position2);

            // 第三象限 (右下)
            const position3 = new Vector2(distance + i * scale, -distance - j * scale);
            const id3 = addAgent(Layer.Layer1, position3);

            // 第四象限 (左下)
            const position4 = new Vector2(-distance - i * scale, -distance - j * scale);
            const id4 = addAgent(Layer.Layer1, position4);

            // 设置目标：对角交换
            goals[id1] = position4; // 右上 -> 左下
            goals[id2] = position3; // 左上 -> 右下
            goals[id3] = position2; // 右下 -> 左上
            goals[id4] = position1; // 左下 -> 右上

            // 不同颜色区分不同象限
            agentRender[id1] = { id: id1, color: "#eeee00" }; // 黄色
            agentRender[id2] = { id: id2, color: "#00eeee" }; // 青色
            agentRender[id3] = { id: id3, color: "#ffff00" }; // 亮黄
            agentRender[id4] = { id: id4, color: "#00e00e" }; // 绿色
        }
    }

    // 创建4个方形障碍物
    const ow = 50, oh = 50;
    const obstacles = [
        { ox: 80, oy: 80 },    // 右上
        { ox: -80, oy: 80 },   // 左上
        { ox: -80, oy: -80 },  // 左下
        { ox: 80, oy: -80 }    // 右下
    ];

    obstacles.forEach(({ ox, oy }) => {
        const obstacle: Vector2[] = [];
        obstacle.push(new Vector2(-ow + ox, -oh + oy));
        obstacle.push(new Vector2(+ow + ox, -oh + oy));
        obstacle.push(new Vector2(+ow + ox, +oh + oy));
        obstacle.push(new Vector2(-ow + ox, +oh + oy));
        simulator.addObstacle(Layer.Layer3, obstacle);
        obstacleRender.push(obstacle);
    });

    return { goals, agentRender, obstacleRender };
}
