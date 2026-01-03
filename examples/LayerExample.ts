import { Simulator, Vec2 } from "../src/index";
import { Layer, AgentRender, ExampleSetupResult } from "./types";

/**
 * Layer Example - 图层示例
 *
 * 演示图层过滤功能
 * - 代理在 Layer1
 * - 障碍物在 Layer4
 * - 由于图层不冲突，代理可以直接穿过障碍物
 */

export function setupLayerExample(simulator: Simulator): ExampleSetupResult {
    const goals: Vec2[] = [];
    const radius = 20;
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vec2[][] = [];
    const speed = 500.0;  // 很快的速度
    const distance = 280;

    // 创建1个高速代理（Layer1）
    const position1 = new Vec2(distance, 0);
    const id1 = simulator.addCircleAgent(Layer.Layer1, position1, radius, speed);
    simulator.getAgent(id1).avoidanceWeight = 1.0;
    agentRender.push({ id: id1, color: "#ffff00" });

    // 目标是对面
    goals[id1] = new Vec2(-distance, 0);

    // 创建中心障碍物（Layer4 - 与 Layer1 不冲突）
    const ow = 50, oh = 50, ox = 0, oy = 0;
    const obstacle1: Vec2[] = [];
    obstacle1.push(new Vec2(-ow + ox, -oh + oy));
    obstacle1.push(new Vec2(+ow + ox, -oh + oy));
    obstacle1.push(new Vec2(+ow + ox, +oh + oy));
    obstacle1.push(new Vec2(-ow + ox, +oh + oy));
    simulator.addObstacle(Layer.Layer4, obstacle1);
    obstacleRender.push(obstacle1);

    return { goals, agentRender, obstacleRender };
}
