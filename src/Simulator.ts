import { Agent } from "./Agent";
import { Obstacle } from "./Obstacle";
import { RVOMath } from "./RVOMath";
import { IVec2Like, Vec2, IVector2, Vector2 } from "../packages/core/src/primitives/Vector2";
import { ISpatialIndex2D } from "../packages/core/src/interfaces/ISpatialIndex";
import { IRVOObstacleIndex } from "../packages/core/src/interfaces/IRVOObstacleIndex";

/**
 * 模拟器配置
 */
export interface SimulatorConfig {
  /**
   * Agent 空间索引
   *
   * 用户创建并注入的空间索引实例。
   * Simulator 会自动管理 Agent 的 insert/remove 操作。
   *
   * 重要: 空间索引可同时服务于多个系统(如道具、金币等)，
   * Simulator 只负责管理自己创建的 Agent。
   */
  agentIndex: ISpatialIndex2D<Agent>;

  /**
   * 障碍物空间索引
   *
   * 用户创建并管理的障碍物索引实例。
   * 用户负责调用 buildTree() 构建障碍物树。
   */
  obstacleIndex: IRVOObstacleIndex<Obstacle>;
}

/*
 * Copyright 2008 University of North Carolina at Chapel Hill
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Please send all bug reports to <geom@cs.unc.edu>.
 *
 * The authors may be contacted via:
 *
 * Jur van den Berg, Stephen J. Guy, Jamie Snape, Ming C. Lin, Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <http://gamma.cs.unc.edu/RVO2/>
 */

/**
 * 定义模拟器。
 */
export class Simulator {
    private readonly agents: Array<Agent> = [];
    readonly obstacles: Array<Obstacle> = [];
    private readonly agentIndex: ISpatialIndex2D<Agent>;
    private readonly obstacleIndex: IRVOObstacleIndex<Obstacle>;

    private _agentCount: number = 0;
    public get agentCount(): number { return this._agentCount; }
    private _obstacleCount: number = 0;
    public get obstacleCount(): number { return this._obstacleCount; }

    public readonly layerMasks: number[] = [];

    /**
     * 构造并初始化模拟器。
     *
     * @param config - 模拟器配置，包含空间索引
     *
     * @example
     * ```typescript
     * import { HashGrid2D } from 'rvo/packages/2d';
     * import { RVOObstacleAdapter } from 'rvo/adapters';
     * import { CircleSemantics } from 'rvo/packages/core';
     *
     * // 创建 Agent 空间索引
     * const agentSemantics = new CircleSemantics<Agent>();
     * const agentIndex = new HashGrid2D<Agent>(agentSemantics, { cellSize: 10 });
     *
     * // 创建障碍物索引
     * const obstacleIndex = new RVOObstacleAdapter();
     *
     * // 创建 Simulator
     * const sim = new Simulator({ agentIndex, obstacleIndex });
     * ```
     */
    public constructor(config: SimulatorConfig) {
        this.agentIndex = config.agentIndex;
        this.obstacleIndex = config.obstacleIndex;
    }

    /**
     * 角色碰撞层矩阵，角色的碰撞层（即Layer）不能为0
     * @param matrix 碰撞层矩阵
     */
    public initLayerMatrix(matrix: readonly number[][]): void {
        this.layerMasks.length = matrix.length;
        for (let i = 0; i < matrix.length; i++) {
            let mask = 0;
            for (let j = 0; j < matrix[i].length; j++)
                mask |= 1 << matrix[i][j];
            this.layerMasks[i] = mask;
        }
    }

    public checkLayerMask(layer: number, otherLayer: number): boolean {
        return (this.layerMasks[layer] & (1 << otherLayer)) != 0;
    }

    public forEachAgent(callback: (agentNo: number) => void) {
        for (let i = 0; i < this.agents.length; i++) {
            if (this.agents[i] != null) {
                callback(i);
            }
        }
    }

    /**
     * 向模拟中添加新代理。
     * @param layer 代理的碰撞层
     * @param position 此代理的二维起始位置。
     * @param radius 此代理的半径。必须非负。
     * @param maxSpeed 此代理的最大速度。必须非负。
     * @param timeHorizon 模拟计算的新代理速度相对于其他代理安全的默认最小时间量。
     * 此数值越大，代理对其他代理存在的响应越早，但代理选择速度的自由度越小。
     * 必须为正数。
     * @param timeHorizonObst 模拟计算的新代理速度相对于障碍物安全的默认最小时间量。
     * 此数值越大，代理对障碍物存在的响应越早，但代理选择速度的自由度越小。
     * 必须为正数。
     * @param maxNeighbors 新代理在导航中考虑的其他代理的默认最大数量。
     * 此数值越大，模拟的运行时间越长。如果数值太低，模拟将不安全。
     * @returns 代理的编号。
     */
    public addAgent(layer: number, position: IVector2, radius: number, maxSpeed: number, timeHorizon: number = 1, timeHorizonObst: number = 1, maxNeighbors: number = 10): number {
        console.assert(this.layerMasks[layer] != null, "layer " + layer + " is not defined");
        const agent = new Agent(this, this.agents.length, layer);
        agent.position.set(position);
        agent.radius = radius;
        agent.maxSpeed = maxSpeed;
        agent.timeHorizon = timeHorizon;
        agent.timeHorizonObst = timeHorizonObst;
        agent.maxNeighbors = maxNeighbors;
        this.agents.push(agent);
        this._agentCount++;

        // 自动插入空间索引并保存 handle 到 Agent
        agent.spatialHandle = this.agentIndex.insert(agent);

        return agent.id;
    }

    public delAgent(agentNo: number): void {
        const agent = this.agents[agentNo];
        if (agent == null) return;

        // 自动从空间索引移除
        this.agentIndex.remove(agent.spatialHandle);

        delete this.agents[agentNo];
        this._agentCount--;
    }
    /**
     * 向模拟中添加新障碍物。
     * 要添加"负"障碍物（例如环境周围的边界多边形），顶点应按顺时针顺序列出。
     * @param layer 障碍物的碰撞层
     * @param vertices 多边形障碍物的顶点列表，按逆时针顺序。
     * @returns 障碍物第一个顶点的编号，如果顶点数少于2则返回-1。
     */
    public addObstacle(layer: number, vertices: readonly IVector2[]): number {
        console.assert(this.layerMasks[layer] != null, "layer " + layer + " is not defined");
        console.assert(vertices.length >= 2);
        if (vertices.length < 2)
            return -1;

        const obstacleNo = this.obstacles.length;

        for (let i = 0; i < vertices.length; ++i) {
            const obstacle = new Obstacle(obstacleNo, layer);
            obstacle.point = vertices[i];

            if (i > 0) {
                obstacle.previous = this.obstacles[this.obstacles.length - 1];
                obstacle.previous.next = obstacle;
            }

            if (i == vertices.length - 1) {
                obstacle.next = this.obstacles[obstacleNo];
                obstacle.next.previous = obstacle;
            }

            Vec2.subtract(obstacle.direction as Vec2, vertices[(i == vertices.length - 1 ? 0 : i + 1)], vertices[i]);
            (obstacle.direction as Vec2).normalize();

            if (vertices.length == 2) {
                obstacle.convex = true;
            } else {
                obstacle.convex = (RVOMath.leftOf(vertices[(i == 0 ? vertices.length - 1 : i - 1)], vertices[i], vertices[(i == vertices.length - 1 ? 0 : i + 1)]) >= 0);
            }

            this.obstacles.push(obstacle);
        }

        this._obstacleCount++;
        return obstacleNo;
    }

    /**
     * 创建圆形障碍物的顶点。
     *
     * 此静态方法生成一个Vector2对象数组，形成圆形障碍物。
     * 圆形由指定数量的线段组成的多边形近似。每个顶点根据中心点、半径和由线段数确定的角度计算。
     *
     * @param center - 圆形障碍物的中心点，类型为IVector2。
     * @param radius - 圆形障碍物的半径。
     * @param segments - 用于近似圆形的线段数量（边数）。
     * @returns 表示圆形障碍物顶点的Vector2对象数组。
     */
    public static createCircleObstacleVertices(center: IVector2, radius: number, segments: number): Vector2[] {
        const vertices: Vector2[] = [];
        for (let i = 0; i < segments; i++) {
            const angle = (i * 2 * Math.PI) / segments;
            vertices.push(new Vector2(
                center.x + radius * Math.cos(angle),
                center.y + radius * Math.sin(angle)
            ));
        }
        return vertices;
    }

    public delObstacle(obstacleNo: number): boolean {
        let result: boolean = false;
        for (let i = this.obstacles.length - 1; i >= 0; i--) {
            const obstacle = this.obstacles[i];
            if (obstacle.id == obstacleNo) {
                result = true;
                this.obstacles.splice(i, 1);
                // if (obstacle.previous_) obstacle.previous_.next_ = null;
                // if (obstacle.next_) obstacle.next_.previous_ = null;
            }
        }
        if (result)
            this._obstacleCount--;
        return result;
    }
    /**
     * 清除模拟。
     *
     * 注意：此方法只清除 agents 和 obstacles 列表，
     * 不会清除空间索引。用户需要自行清除空间索引。
     */
    public clear(): void {
        // 从空间索引中逐个移除所有 Agent (不能调用 agentIndex.clear，可能有其他对象)
        for (const agent of this.agents) {
            if (agent && agent.spatialHandle >= 0) {
                this.agentIndex.remove(agent.spatialHandle);
            }
        }

        // 清除内部数据
        this.agents.length = 0;
        this.obstacles.length = 0;
        this._agentCount = 0;
        this._obstacleCount = 0;
    }

    /**
     * 获取 Agent 空间索引
     */
    public getAgentIndex(): ISpatialIndex2D<Agent> {
        return this.agentIndex;
    }

    /**
     * 获取障碍物空间索引
     */
    public getObstacleIndex(): IRVOObstacleIndex<Obstacle> {
        return this.obstacleIndex;
    }
    /**
     * 执行模拟步骤并更新每个代理的二维位置和二维速度。
     *
     * 注意：用户需要在调用此方法前更新空间索引中的 Agent 位置。
     *
     * @param timeStep 模拟的时间步长。必须为正数。
     */
    public doStep(timeStep: number): void {
        this.forEachAgent((agentNo) => {
            const agent = this.agents[agentNo];
            if (agent.isFreeze) return;
            agent.computeNeighbors(this.agentIndex, this.obstacleIndex, this.layerMasks);
            agent.computeNewVelocity(timeStep);
        });

        this.forEachAgent((agentNo) => {
            const agent = this.agents[agentNo];
            if (agent.isFreeze) return;
            agent.update(timeStep);
            // 自动同步到空间索引
            this.agentIndex.update(agent.spatialHandle, agent);
        });
    }

    public getAgent(agentNo: number): Agent {
        return this.agents[agentNo];
    }

    public getAgentLayer(agentNo: number): number {
        return this.agents[agentNo].layer;
    }

    // /**
    //  * 返回指定代理的指定代理邻居。
    //  * @param agentNo 要检索代理邻居的代理编号。
    //  * @param neighborNo 要检索的代理邻居编号。
    //  * @returns 相邻代理的编号。
    //  */
    // public getAgentAgentNeighbor(agentNo: number, neighborNo: number): number {
    //     return this.agents[agentNo].agentNeighbors[neighborNo].value.id;
    // }

    /**
     * 返回指定代理的最大邻居数量。
     * @param agentNo 要检索最大邻居数量的代理编号。
     * @returns 代理当前的最大邻居数量。
     */
    public getAgentMaxNeighbors(agentNo: number): number {
        return this.agents[agentNo].maxNeighbors;
    }

    /**
     * 返回指定代理的最大速度。
     * @param agentNo 要检索最大速度的代理编号。
     * @returns 代理当前的最大速度。
     */
    public getAgentMaxSpeed(agentNo: number): number {
        return this.agents[agentNo].maxSpeed;
    }

    // /**
    //  * 返回用于计算指定代理当前速度时考虑的代理邻居数量。
    //  * @param agentNo 要检索代理邻居数量的代理编号。
    //  * @returns 用于计算指定代理当前速度时考虑的代理邻居数量。
    //  */
    // public getAgentNumAgentNeighbors(agentNo: number): number {
    //     return this.agents[agentNo].agentNeighbors.length;
    // }

    // /**
    //  * 返回用于计算指定代理当前速度时考虑的障碍物邻居数量。
    //  * @param agentNo 要检索障碍物邻居数量的代理编号。
    //  * @returns 用于计算指定代理当前速度时考虑的障碍物邻居数量。
    //  */
    // public getAgentNumObstacleNeighbors(agentNo: number): number {
    //     return this.agents[agentNo].obstacleNeighbors.length;
    // }

    // /**
    //  * 返回指定代理的指定障碍物邻居。
    //  * @param agentNo 要检索障碍物邻居的代理编号。
    //  * @param neighborNo 要检索的障碍物邻居编号。
    //  * @returns 相邻障碍物边的第一个顶点编号。
    //  */
    // public getAgentObstacleNeighbor(agentNo: number, neighborNo: number): number {
    //     return this.agents[agentNo].obstacleNeighbors[neighborNo].value.id;
    // }

    // /**
    //  * 返回指定代理的ORCA约束。
    //  * 每条线左侧的半平面是相对于该ORCA约束的可允许速度区域。
    //  * @param agentNo 要检索ORCA约束的代理编号。
    //  * @returns 表示ORCA约束的线列表。
    //  */
    // public getAgentOrcaLines(agentNo: number): readonly Line[] {
    //     return this.agents[agentNo].orcaLines;
    // }

    /**
     * 返回指定代理的二维位置。
     * @param agentNo 要检索二维位置的代理编号。
     * @returns 代理（中心）当前的二维位置。
     */
    public getAgentPosition(agentNo: number): IVector2 {
        return this.agents[agentNo].position;
    }

    /**
     * 返回指定代理的二维首选速度。
     * @param agentNo 要检索二维首选速度的代理编号。
     * @returns 代理当前的二维首选速度。
     */
    public getAgentPrefVelocity(agentNo: number): IVector2 {
        return this.agents[agentNo].prefVelocity;
    }

    /**
     * 返回指定代理的半径。
     * @param agentNo 要检索半径的代理编号。
     * @returns 代理当前的半径。
     */
    public getAgentRadius(agentNo: number): number {
        return this.agents[agentNo].radius;
    }

    /**
     * 返回指定代理的时间视野。
     * @param agentNo 要检索时间视野的代理编号。
     * @returns 代理当前的时间视野。
     */
    public getAgentTimeHorizon(agentNo: number): number {
        return this.agents[agentNo].timeHorizon;
    }

    /**
     * 返回指定代理相对于障碍物的时间视野。
     * @param agentNo 要检索相对于障碍物时间视野的代理编号。
     * @returns 代理当前相对于障碍物的时间视野。
     */
    public getAgentTimeHorizonObst(agentNo: number): number {
        return this.agents[agentNo].timeHorizonObst;
    }

    /**
     * 返回指定代理的二维线性速度。
     * @param agentNo 要检索二维线性速度的代理编号。
     * @returns 代理当前的二维线性速度。
     */
    public getAgentVelocity(agentNo: number): IVector2 {
        return this.agents[agentNo].velocity;
    }

    /**
     * 返回模拟中的障碍物顶点数量。
     * @returns 模拟中的障碍物顶点数量。
     */
    public getNumObstacleVertices(): number {
        return this.obstacles.length;
    }

    public getObstacleLayer(vertexNo: number): number {
        return this.obstacles[vertexNo].layer;
    }

    public setObstacleLayer(vertexNo: number, layer: number) {
        this.obstacles[vertexNo].layer = layer;
    }

    /**
     * 返回指定障碍物顶点的二维位置。
     * @param vertexNo 要检索的障碍物顶点编号。
     * @returns 指定障碍物顶点的二维位置。
     */
    public getObstacleVertex(vertexNo: number): IVector2 {
        return this.obstacles[vertexNo].point;
    }

    /**
     * 返回在其多边形中指定障碍物顶点的后继顶点编号。
     * @param vertexNo 要检索后继顶点的障碍物顶点编号。
     * @returns 在其多边形中指定障碍物顶点的后继顶点编号。
     */
    public getNextObstacleVertexNo(vertexNo: number): number {
        return this.obstacles[vertexNo].next.id;
    }

    /**
     * 返回在其多边形中指定障碍物顶点的前驱顶点编号。
     * @param vertexNo 要检索前驱顶点的障碍物顶点编号。
     * @returns 在其多边形中指定障碍物顶点的前驱顶点编号。
     */
    public getPrevObstacleVertexNo(vertexNo: number): number {
        return this.obstacles[vertexNo].previous.id;
    }


    /**
     * 执行两个指定点之间相对于障碍物的可见性查询。
     * @param point1 查询的第一个点。
     * @param point2 查询的第二个点。
     * @param radius 连接两点的线与障碍物之间的最小距离，
     * 以使两点相互可见（可选）。必须非负。
     * @returns 布尔值，指定两点是否相互可见。
     * 当障碍物尚未处理时返回true。
     */
    public queryVisibility(point1: IVector2, point2: IVector2, radius: number): boolean {
        return this.obstacleIndex.queryVisibility(point1, point2, radius);
    }


    public setAgentAvoidenceWeight(agentNo: number, weight: number): void {
        this.agents[agentNo].avoidenceWeight = weight;
    }

    public getAgentAvoidenceWeight(agentNo: number): number {
        return this.agents[agentNo].avoidenceWeight;
    }

    public freezeAgent(agentNo: number): void {
        this.agents[agentNo].isFreeze = true;
        this.agents[agentNo].velocity.reset();
    }

    public unfreezeAgent(agentNo: number): void {
        this.agents[agentNo].isFreeze = false;
    }

    public setAgentUserData<T>(agentNo: number, userData: T): void {
        this.agents[agentNo].userData = userData;
    }

    public getAgentUserData<T>(agentNo: number): T {
        return this.agents[agentNo].userData;
    }

    public setAgentLayer(agentNo: number, layer: number): void {
        this.agents[agentNo].layer = layer;
    }

    /**
     * 设置指定代理的最大邻居数量。
     * @param agentNo 要修改最大邻居数量的代理编号。
     * @param maxNeighbors 替换的最大邻居数量。
     */
    public setAgentMaxNeighbors(agentNo: number, maxNeighbors: number): void {
        this.agents[agentNo].maxNeighbors = maxNeighbors;
    }

    /**
     * 设置指定代理的最大速度。
     * @param agentNo 要修改最大速度的代理编号。
     * @param maxSpeed 替换的最大速度。必须非负。
     */
    public setAgentMaxSpeed(agentNo: number, maxSpeed: number): void {
        this.agents[agentNo].maxSpeed = maxSpeed;
    }

    /**
     * 设置指定代理的二维位置。
     * @param agentNo 要修改二维位置的代理编号。
     * @param position 替换的二维位置。
     */
    public setAgentPosition(agentNo: number, position: IVector2): void {
        this.agents[agentNo].position.set(position);
    }

    /**
     * 设置指定代理的二维首选速度。
     * @param agentNo 要修改二维首选速度的代理编号。
     * @param prefVelocity 替换的二维首选速度。
     */
    public setAgentPrefVelocity(agentNo: number, prefVelocity: IVector2): void {
        this.agents[agentNo].prefVelocity.set(prefVelocity);
    }

    /**
     * 设置指定代理的半径。
     * @param agentNo 要修改半径的代理编号。
     * @param radius 替换的半径。必须非负。
     */
    public setAgentRadius(agentNo: number, radius: number): void {
        this.agents[agentNo].radius = radius;
    }

    /**
     * 设置指定代理相对于其他代理的时间视野。
     * @param agentNo 要修改时间视野的代理编号。
     * @param timeHorizon 替换的相对于其他代理的时间视野。必须为正数。
     */
    public setAgentTimeHorizon(agentNo: number, timeHorizon: number): void {
        this.agents[agentNo].timeHorizon = timeHorizon;
    }

    /**
     * 设置指定代理相对于障碍物的时间视野。
     * @param agentNo 要修改相对于障碍物时间视野的代理编号。
     * @param timeHorizonObst 替换的相对于障碍物的时间视野。必须为正数。
     */
    public setAgentTimeHorizonObst(agentNo: number, timeHorizonObst: number): void {
        this.agents[agentNo].timeHorizonObst = timeHorizonObst;
    }

    /**
     * 设置指定代理的二维线性速度。
     * @param agentNo 要修改二维线性速度的代理编号。
     * @param velocity 替换的二维线性速度。
     */
    public setAgentVelocity(agentNo: number, velocity: IVector2): void {
        this.agents[agentNo].velocity.set(velocity);
    }
}