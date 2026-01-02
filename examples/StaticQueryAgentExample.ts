import { Simulator, Vector2 } from "../src/index";
import { Layer, AgentRender, SightRender, ExampleSetupResult } from "./types";

/**
 * Static Query Agent Example - 静态代理查询示例
 *
 * 用于测试 querySphere/queryNearAgent 功能的正确性
 * - 代理静止不动，便于验证查询结果
 * - 精确布局测试各种边界情况
 * - 测试场景：完全包含、部分相交、刚好接触、完全不相交
 */

export function setupStaticQueryAgentExample(simulator: Simulator): ExampleSetupResult {
    const goals: Vector2[] = [];
    const agentRender: AgentRender[] = [];
    const obstacleRender: Vector2[][] = [];
    const sightRender: SightRender[] = [];
    const speed = 0; // 静止不动

    const addAgent = function (layer: Layer, position: Vector2, r: number) {
        const id = simulator.addCircleAgent(layer, position, r, speed);
        agentRender[id] = { id: id, color: "#888888" };
        return id;
    };

    const agentRadius = 15;
    const queryRadius = 50;

    // ========== 测试场景 1: 边界精确测试 ==========
    // 查询圆位于 (0, 0)，半径 50
    sightRender.push({
        position: new Vector2(0, 0),
        radius: queryRadius,
        color: "#ffff00"  // 黄色
    });

    // Agent A: 完全在圆内 (距离 0，圆心重合)
    addAgent(Layer.Layer1, new Vector2(0, 0), agentRadius);

    // Agent B: 完全在圆内 (距离 20，20 + 15 = 35 < 50)
    addAgent(Layer.Layer1, new Vector2(20, 0), agentRadius);

    // Agent C: 部分相交 - Agent 圆心在查询圆内，但 Agent 部分超出
    // 距离 40，40 - 15 = 25 < 50，40 + 15 = 55 > 50
    addAgent(Layer.Layer1, new Vector2(0, 40), agentRadius);

    // Agent D: 部分相交 - Agent 圆心在查询圆外，但与查询圆相交
    // 距离 55，55 > 50，但 55 - 15 = 40 < 50
    addAgent(Layer.Layer1, new Vector2(55, 0), agentRadius);

    // Agent E: 刚好接触 - 距离 = queryRadius + agentRadius = 65
    addAgent(Layer.Layer1, new Vector2(0, -65), agentRadius);

    // Agent F: 刚好不接触 - 距离 = 67 > 65
    addAgent(Layer.Layer1, new Vector2(-67, 0), agentRadius);

    // ========== 测试场景 2: 不同大小的 Agent ==========
    // 查询圆位于 (150, 0)，半径 40
    sightRender.push({
        position: new Vector2(150, 0),
        radius: 40,
        color: "#00ffff"  // 青色
    });

    // 小 Agent: 半径 5，距离 30，完全在内 (30 + 5 = 35 < 40)
    addAgent(Layer.Layer1, new Vector2(150, 30), 5);

    // 大 Agent: 半径 25，距离 50，部分相交 (50 - 25 = 25 < 40)
    addAgent(Layer.Layer1, new Vector2(150, -50), 25);

    // 大 Agent: 半径 30，距离 75，刚好不接触 (75 - 30 = 45 > 40)
    addAgent(Layer.Layer1, new Vector2(225, 0), 30);

    // ========== 测试场景 3: 对角线边界测试 ==========
    // 查询圆位于 (-120, -80)，半径 35
    sightRender.push({
        position: new Vector2(-120, -80),
        radius: 35,
        color: "#ff00ff"  // 品红色
    });

    // 对角线方向：距离约 42.4 (30*√2)，部分相交
    addAgent(Layer.Layer1, new Vector2(-120 + 30, -80 + 30), 10);

    // 对角线方向：距离约 56.5 (40*√2)，刚好不接触 (56.5 - 10 = 46.5 > 35)
    addAgent(Layer.Layer1, new Vector2(-120 - 40, -80 - 40), 10);

    // ========== 测试场景 4: 空查询区域 ==========
    // 查询圆位于 (0, 150)，半径 25，周围没有 Agent
    sightRender.push({
        position: new Vector2(0, 150),
        radius: 25,
        color: "#ff8800"  // 橙色
    });

    return { goals, agentRender, obstacleRender, sightRender };
}
