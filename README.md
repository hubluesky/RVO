# RVO2 - Universal Spatial Index Framework

基于 RVO2 算法的通用空间索引框架实现，支持多层、多代理的实时避障模拟。

## 项目结构

```
RVO/
├── src/                      # RVO2 核心源代码
│   ├── Simulator.ts          # 模拟器主类
│   ├── Agent.ts              # 代理类
│   ├── Obstacle.ts           # 障碍物类
│   ├── KdTree.ts             # KD树空间索引
│   └── Vector2.ts            # 2D向量数学库
│
├── examples/                 # 示例代码（独立文件）
│   ├── CircleExample.ts      # 圆形编队示例
│   ├── BlockExample.ts       # 方块障碍示例
│   ├── CircleObstacleExample.ts
│   ├── BlockObstacleExample.ts
│   ├── AvoidanceWeightExample.ts
│   ├── LayerExample.ts
│   └── QueryNearAgentExample.ts
│
├── packages/                 # 通用空间索引框架
│   ├── core/                 # 核心抽象接口
│   └── 2d/                   # 2D空间索引实现
│
├── dist/                     # 编译输出
│   ├── rvo.js                # RVO2库
│   ├── rvo.d.ts              # TypeScript类型定义
│   └── TestSpatialIndex.js   # 测试套件
│
├── test.html                 # 可视化测试界面
├── TestSpatialIndex.ts       # 空间索引测试套件
├── rollup.config.js          # 构建配置
└── tsconfig.json             # TypeScript配置
```

## 快速开始

### 1. 安装依赖
```bash
npm install
```

### 2. 编译项目
```bash
npm run build
```

### 3. 运行测试和可视化
```bash
npm start
# 或者
npx http-server -p 8080
```

然后在浏览器中打开 `http://localhost:8080/test.html`

## 功能特性

### 核心功能
- ✅ RVO2 多代理避障算法
- ✅ KD树空间索引优化
- ✅ 多层（Layer）过滤支持
- ✅ 圆形和多边形障碍物
- ✅ 可配置的避让权重
- ✅ 附近代理查询 API

### 可视化界面
- 🎯 7个交互式示例
- 📊 实时性能监控（FPS、代理数）
- 📝 代码查看面板（显示示例源代码）
- 🎨 双栏布局（可视化 + 代码）

## 示例说明

1. **Circle Example (圆形示例)**
   - 85个代理从圆形排列出发，相互交换位置
   - 展示大规模多代理协同避障

2. **Block Example (方块示例)**
   - 100个代理从4个象限出发
   - 包含4个方形障碍物

3. **Circle Obstacle Example (圆形障碍)**
   - 20个代理绕过大型圆形障碍物

4. **Block Obstacle Example (方块障碍)**
   - 简单的2代理避障演示

5. **Avoidance Weight Example (避让权重)**
   - 演示不同避让权重的效果
   - 黄色代理主动避让，青色代理直线前进

6. **Layer Example (图层示例)**
   - 演示图层过滤功能
   - 不同图层的代理和障碍物不会碰撞

7. **Query Near Agent Example (查询附近代理)**
   - 演示 queryNearAgent API
   - 实时高亮查询范围内的代理

## API 使用

### 创建模拟器
```typescript
import { Simulator, Vector2 } from "./dist/rvo.js";

const simulator = new Simulator();
```

### 添加代理
```typescript
const agentId = simulator.addAgent(
    layer,        // 图层
    position,     // 位置 (Vector2)
    radius,       // 半径
    maxSpeed      // 最大速度
);
```

### 添加障碍物
```typescript
// 多边形障碍
const vertices = [
    new Vector2(-50, -50),
    new Vector2(50, -50),
    new Vector2(50, 50),
    new Vector2(-50, 50)
];
simulator.addObstacle(layer, vertices);

// 圆形障碍
const circleVertices = Simulator.createCircleObstacleVertices(
    center,       // 中心点
    radius,       // 半径
    numSegments   // 顶点数
);
simulator.addObstacle(layer, circleVertices);
```

### 设置代理参数
```typescript
// 设置避让权重 (0.0 - 1.0)
simulator.setAgentAvoidenceWeight(agentId, 1.0);

// 设置期望速度
simulator.setAgentPrefVelocity(agentId, velocity);
```

### 查询附近代理
```typescript
const nearAgents = simulator.queryNearAgent(
    layer,        // 图层
    position,     // 查询位置
    radius        // 查询半径
);
```

### 更新模拟
```typescript
simulator.doStep();  // 执行一步模拟
```

## 技术栈

- **TypeScript** - 类型安全的开发
- **Rollup** - 模块打包
- **KD-Tree** - 空间索引优化
- **Canvas API** - 可视化渲染

## 性能

- 支持 100+ 代理实时模拟
- 60 FPS 流畅运行
- KD树优化的邻域查询

## 许可

MIT License
