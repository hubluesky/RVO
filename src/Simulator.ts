import { Agent, ISimulator } from "./Agent";
import { Obstacle } from "./Obstacle";
import { RVOMath } from "./RVOMath";
import { IVec2Like, Vec2, IVector2, Vector2 } from "../packages/core/src/primitives/Vector2";
import { ISpatialIndex2D } from "../packages/core/src/interfaces/ISpatialIndex";
import { IRVOObstacleIndex } from "../packages/core/src/interfaces/IRVOObstacleIndex";
import { IShape } from "./shapes/IShape";
import { CircleShape } from "./shapes/Circle";
import { OBBShape } from "./shapes/OBB";
import { Capsule2DShape } from "./shapes/Capsule2D";
import { VOComputer } from "./algorithms/vo/VOComputer";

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
   */
  obstacleIndex: IRVOObstacleIndex<Obstacle>;
}

/**
 * RVO 模拟器（支持多形状）
 *
 * 支持 Circle、OBB、Capsule2D 三种形状
 */
export class Simulator implements ISimulator {
  private readonly agents: Array<Agent> = [];
  readonly obstacles: Array<Obstacle> = [];
  private readonly agentIndex: ISpatialIndex2D<Agent>;
  private readonly obstacleIndex: IRVOObstacleIndex<Obstacle>;
  private readonly voComputer: VOComputer = new VOComputer();

  private _agentCount: number = 0;
  public get agentCount(): number { return this._agentCount; }
  private _obstacleCount: number = 0;
  public get obstacleCount(): number { return this._obstacleCount; }

  public readonly layerMasks: number[] = [];

  /**
   * 构造并初始化模拟器
   *
   * @example
   * ```typescript
   * import { Simulator, HashGrid2D, ShapeSemantics, Agent, RVOObstacleAdapter, Vec2 } from 'rvo';
   *
   * const agentSemantics = new ShapeSemantics<Agent>();
   * const agentIndex = new HashGrid2D<Agent>(agentSemantics, { cellSize: 10 });
   * const obstacleIndex = new RVOObstacleAdapter();
   *
   * const sim = new Simulator({ agentIndex, obstacleIndex });
   * sim.initLayerMatrix([[1], [0]]);
   *
   * // 添加不同形状的 Agent
   * sim.addCircleAgent(1, new Vec2(0, 0), 1);
   * sim.addOBBAgent(1, new Vec2(10, 0), 2, 1);
   * sim.addCapsuleAgent(1, new Vec2(20, 0), 0.5, 1);
   * ```
   */
  public constructor(config: SimulatorConfig) {
    this.agentIndex = config.agentIndex;
    this.obstacleIndex = config.obstacleIndex;
  }

  /**
   * 获取 VOComputer 实例
   */
  getVOComputer(): VOComputer {
    return this.voComputer;
  }

  /**
   * 初始化碰撞层矩阵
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

  // === 工厂方法：创建不同形状的 Agent ===

  /**
   * 添加圆形代理
   */
  public addCircleAgent(
    layer: number,
    position: IVector2,
    radius: number,
    maxSpeed: number = 2,
    timeHorizon: number = 1,
    timeHorizonObst: number = 1,
    maxNeighbors: number = 10
  ): number {
    const shape = new CircleShape(radius);
    return this.addAgentWithShape(layer, position, shape, 0, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
  }

  /**
   * 添加 OBB（有向包围盒）代理
   */
  public addOBBAgent(
    layer: number,
    position: IVector2,
    halfWidth: number,
    halfHeight: number,
    rotation: number = 0,
    maxSpeed: number = 2,
    timeHorizon: number = 1,
    timeHorizonObst: number = 1,
    maxNeighbors: number = 10
  ): number {
    const shape = new OBBShape(halfWidth, halfHeight);
    return this.addAgentWithShape(layer, position, shape, rotation, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
  }

  /**
   * 添加胶囊体代理
   */
  public addCapsuleAgent(
    layer: number,
    position: IVector2,
    radius: number,
    halfLength: number,
    rotation: number = 0,
    maxSpeed: number = 2,
    timeHorizon: number = 1,
    timeHorizonObst: number = 1,
    maxNeighbors: number = 10
  ): number {
    const shape = new Capsule2DShape(radius, halfLength);
    return this.addAgentWithShape(layer, position, shape, rotation, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
  }

  /**
   * 使用自定义形状添加代理
   */
  public addAgent(
    layer: number,
    position: IVector2,
    shape: IShape,
    rotation: number = 0,
    maxSpeed: number = 2,
    timeHorizon: number = 1,
    timeHorizonObst: number = 1,
    maxNeighbors: number = 10
  ): number {
    return this.addAgentWithShape(layer, position, shape, rotation, maxSpeed, timeHorizon, timeHorizonObst, maxNeighbors);
  }

  /**
   * 内部方法：使用指定形状添加代理
   */
  private addAgentWithShape(
    layer: number,
    position: IVector2,
    shape: IShape,
    rotation: number,
    maxSpeed: number,
    timeHorizon: number,
    timeHorizonObst: number,
    maxNeighbors: number
  ): number {
    console.assert(this.layerMasks[layer] != null, "layer " + layer + " is not defined");
    const agent = new Agent(this, this.agents.length, layer, shape);
    agent.position.set(position);
    agent.rotation = rotation;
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
   * 添加多边形障碍物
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
   * 创建圆形障碍物顶点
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

  public getAgentIndex(): ISpatialIndex2D<Agent> {
    return this.agentIndex;
  }

  public getObstacleIndex(): IRVOObstacleIndex<Obstacle> {
    return this.obstacleIndex;
  }

  /**
   * 执行模拟步骤并更新每个代理的二维位置和二维速度
   *
   * 注意：用户需要在调用此方法前更新空间索引中的 Agent 位置
   *
   * @param timeStep 模拟的时间步长。必须为正数
   */
  public doStep(timeStep: number): void {
    // Step 1: 计算邻居和新速度
    this.forEachAgent((agentNo) => {
      const agent = this.agents[agentNo];
      if (agent.isFreeze) return;
      agent.computeNeighbors(this.agentIndex, this.obstacleIndex, this.layerMasks);
      agent.computeNewVelocity(timeStep);
    });

    // Step 2: 更新位置
    this.forEachAgent((agentNo) => {
      const agent = this.agents[agentNo];
      if (agent.isFreeze) return;
      agent.update(timeStep);
      // 自动同步到空间索引
      this.agentIndex.update(agent.spatialHandle, agent);
    });
  }

  // === Getters ===

  public getAgent(agentNo: number): Agent {
    return this.agents[agentNo];
  }

  public getAgentLayer(agentNo: number): number {
    return this.agents[agentNo].layer;
  }

  public getAgentMaxNeighbors(agentNo: number): number {
    return this.agents[agentNo].maxNeighbors;
  }

  public getAgentMaxSpeed(agentNo: number): number {
    return this.agents[agentNo].maxSpeed;
  }

  public getAgentPosition(agentNo: number): IVector2 {
    return this.agents[agentNo].position;
  }

  public getAgentPrefVelocity(agentNo: number): IVector2 {
    return this.agents[agentNo].prefVelocity;
  }

  public getAgentBoundingRadius(agentNo: number): number {
    return this.agents[agentNo].getBoundingRadius();
  }

  public getAgentShape(agentNo: number): IShape {
    return this.agents[agentNo].shape;
  }

  public getAgentRotation(agentNo: number): number {
    return this.agents[agentNo].rotation;
  }

  public getAgentTimeHorizon(agentNo: number): number {
    return this.agents[agentNo].timeHorizon;
  }

  public getAgentTimeHorizonObst(agentNo: number): number {
    return this.agents[agentNo].timeHorizonObst;
  }

  public getAgentVelocity(agentNo: number): IVector2 {
    return this.agents[agentNo].velocity;
  }

  public getNumObstacleVertices(): number {
    return this.obstacles.length;
  }

  public getObstacleLayer(vertexNo: number): number {
    return this.obstacles[vertexNo].layer;
  }

  public setObstacleLayer(vertexNo: number, layer: number) {
    this.obstacles[vertexNo].layer = layer;
  }

  public getObstacleVertex(vertexNo: number): IVector2 {
    return this.obstacles[vertexNo].point;
  }

  public getNextObstacleVertexNo(vertexNo: number): number {
    return this.obstacles[vertexNo].next.id;
  }

  public getPrevObstacleVertexNo(vertexNo: number): number {
    return this.obstacles[vertexNo].previous.id;
  }

  public queryVisibility(point1: IVector2, point2: IVector2, radius: number): boolean {
    return this.obstacleIndex.queryVisibility(point1, point2, radius);
  }

  // === Setters ===

  public setAgentAvoidanceWeight(agentNo: number, weight: number): void {
    this.agents[agentNo].avoidanceWeight = weight;
  }

  public getAgentAvoidanceWeight(agentNo: number): number {
    return this.agents[agentNo].avoidanceWeight;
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

  public setAgentMaxNeighbors(agentNo: number, maxNeighbors: number): void {
    this.agents[agentNo].maxNeighbors = maxNeighbors;
  }

  public setAgentMaxSpeed(agentNo: number, maxSpeed: number): void {
    this.agents[agentNo].maxSpeed = maxSpeed;
  }

  public setAgentPosition(agentNo: number, position: IVector2): void {
    this.agents[agentNo].position.set(position);
  }

  public setAgentPrefVelocity(agentNo: number, prefVelocity: IVector2): void {
    this.agents[agentNo].prefVelocity.set(prefVelocity);
  }

  public setAgentRotation(agentNo: number, rotation: number): void {
    this.agents[agentNo].rotation = rotation;
  }

  public setAgentTimeHorizon(agentNo: number, timeHorizon: number): void {
    this.agents[agentNo].timeHorizon = timeHorizon;
  }

  public setAgentTimeHorizonObst(agentNo: number, timeHorizonObst: number): void {
    this.agents[agentNo].timeHorizonObst = timeHorizonObst;
  }

  public setAgentVelocity(agentNo: number, velocity: IVector2): void {
    this.agents[agentNo].velocity.set(velocity);
  }
}
