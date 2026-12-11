# RCS · 快递分拣机器人控制系统（栅格仿真）

基于真实业务需求的机器人控制仿真：默认 36×24 仓储地图（每格 0.55 m，含 4 个靠墙工作台），
也可载入 30×30 等通用地图；机器人有真实车体（486×380 mm）、加速/匀速/制动三段运动、
停车才能转弯、占地碰撞检测与安全制动。
键盘手动驾驶与自动寻路走**同一条**运动安全链路。

> 接手本项目：先读本文件的「架构总览」与「线程模型」，再按「阅读顺序」进入代码。
> 每个模块的入口文件顶部都有「模块概述」注释块，说明该模块的职责与文件分工。

---

## 1. 解决方案结构

对齐《RCS机器人控制仿真系统架构设计方案（修订版V3）》的三工程结构：

```
RCS.slnx
├─ src/Rcs.Core            核心库（net10.0，无 UI 依赖，可无窗口测试）
├─ src/Rcs.Contracts       对外契约（请求/回调 DTO，零依赖）
├─ src/Rcs.Grpc            gRPC IDL 与生成代码（仅依赖 Contracts）
├─ src/Rcs.Net             协议适配层（UDP 遥测 / TCP 任务 / gRPC 客户端与服务端）
├─ src/Rcs.Server          ASP.NET Core Minimal API + TCP + gRPC 宿主
├─ src/Rcs.Wes.Simulator   仿真 WES 服务端（HTTP 下单 + 回调接收）
├─ Rcs.UI                  WinForms 应用（net10.0-windows，SkiaSharp 渲染）
└─ Rcs.Tests/
   ├─ Unit                 xUnit 单元测试（约 350 条，运动学/寻路/安全/交通/任务/回归）
   ├─ Checks               命令行断言：驾驶手感/寻路/目的地/引擎线程隔离
   ├─ RenderChecks         命令行断言：离屏渲染像素级校验 + 截图导出
   ├─ Bench                寻路基准：扩展数/耗时/最优性对照
   ├─ Checks.Shared        三个检查项目共用的断言库（Check）
   ├─ UiProbe              进程内 UI 行为探针（反射驱动真实窗体，验证运行条/视图）
   ├─ FleetProbe           车队装配探针（装配口径与引擎/协调器一致性）
   └─ TrafficProbe         交通离线实验探针（基线/死锁/契约/影子授权；未登记进 slnx）
```

> 测试工程的 csproj 文件名保留旧名（如 `Rcs.Core.Tests.csproj`），以兼容离线 NuGet 还原。
> `Rcs.Tests/TrafficProbe` 存在于磁盘但未登记进 `RCS.slnx`，需单独 `dotnet run --project` 启动。

构建与验证（仓库根目录；本机 NuGet 离线，统一 `--no-restore`，还原走本地缓存源）：

```
dotnet restore RCS.slnx --source "$env:USERPROFILE\.nuget\packages"   # 离线还原
dotnet build RCS.slnx --no-restore                                    # 全量构建
dotnet test Rcs.Tests/Unit --no-build                                 # 单元测试
dotnet run --project Rcs.Tests/Checks --no-build                      # 核心断言
dotnet run --project Rcs.Tests/RenderChecks --no-build                # 渲染断言
dotnet run --project Rcs.Tests/Bench --no-build                       # 寻路基准
dotnet run --project Rcs.UI --no-build                                # 启动应用
```

---

## 2. 架构总览

依赖方向**单向向下**，无循环：

```
        ┌────────────────────────────────────────────┐
        │  Rcs.UI（WinForms 壳） / Rcs.Server（Web 壳） │
        │  MainForm = 组合根                           │
        │  Controls/（控件） Rendering/（Skia） Input/   │
        └───────────────┬────────────────────────────┘
                        │ 只读快照 + IRobot 契约
        ┌───────────────▼────────────────────────────┐
        │  Rcs.Net（协议适配：UDP / TCP / gRPC）        │
        │  └─ Rcs.Grpc（proto 生成代码）                │
        └───────────────┬────────────────────────────┘
                        │ 读状态 + 写任务
        ┌───────────────▼────────────────────────────┐
        │  Rcs.Core                                   │
        │  Simulation（统一仿真线程：SimulationEngine） │
        │  Traffic（多机协调：预约/死锁/路口/段授权）    │
        │  Tasks（任务派发策略：ITaskSource）           │
        │  Robots（执行中枢：IRobot/Robot/Fleet/快照）   │
        │    ├─ Navigation（决策：目的地/净空判定）      │
        │    ├─ Motion（安全：请求→裁决→碰撞检测）       │
        │    ├─ Pathfinding（几何版 + 时间版寻路）       │
        │    ├─ Input（驾驶意图状态机）                 │
        │    └─ Grid（栅格/坐标/障碍地图/工作台布局）    │
        │  Persistence（地图文件读写） Diagnostics（黑匣子）│
        └────────────────────────────────────────────┘
```

### Core 模块一览（入口文件顶部有模块概述）

| 模块 | 入口文件 | 职责 | 关键类型 |
|---|---|---|---|
| Geometry | `Geometry/Geometry2D.cs` | 点/线段/矩形距离，最底层纯几何 | `RectF`, `Geometry2D` |
| Grid | `Grid/GridPrimitives.cs` | 栅格定义、朝向、格↔米↔像素换算、障碍地图 | `GridPoint`, `GridDefinition`, `GridDirection`, `GridCellGeometry`, `GridViewport`, `GridObstacleMap`, `DriveTrain` |
| Input | `Input/DriveInput.cs` | 按键去重 + 按住时长（仿真秒） | `DriveCommand`, `DriveInputState` |
| Pathfinding | `Pathfinding/IPathfinder.cs` | 两套寻路体系 | `IPathfinder`, `IOrientedPathfinder`, `TravelCostModel` |
| Motion | `Motion/MotionRequest.cs` | 运动请求→安全裁决→占地碰撞 | `MotionRequest`, `SafetyController`, `FootprintCollisionDetector` |
| Navigation | `Navigation/DestinationRequest.cs` | 目的地合法性 + 通行能力判定 | `DestinationPlanner`, `ClearancePolicy` |
| Robots | `Robots/IRobot.cs` | 统一契约 + 状态机 + 编队 + 运动学 | `IRobot`, `Robot`, `RobotFleet`, `RobotSnapshot`, `RobotPhysicalSpec` |
| Simulation | `Simulation/SimulationEngine.cs` | 统一仿真线程：启停/暂停/单步/多车注册 | `SimulationEngine` |
| Tasks | `Tasks/ITaskSource.cs` | 任务派发策略：「下一步去哪」，与交通裁决解耦 | `ITaskSource`, `TaskDispatchContext`, `WarehouseRoamTaskSource`, `ShelfTopology` |
| Traffic | `Traffic/FootprintGeometry.cs` | 多机协调：预约/死锁/路口/资源/段授权/度量 | `TrafficCoordinator`, `TrafficAgent`, `TrafficMetrics`, `SpaceTimeTable`, `DeadlockDetector` |
| Persistence | `Persistence/MapDocument.cs` | 地图文件读写（尺寸 + 障碍坐标） | `MapDocument`, `MapFile` |
| Diagnostics | `Diagnostics/RuntimeLogRecorder.cs` | 3000 帧环形缓冲运行黑匣子 | `RuntimeLogRecorder`, `ExecutionLogDocument` |
| Production | `Production/ProductionCycleSource.cs` | 产能统计（全队合计任务/分钟，排除人工干预） | `ProductionTracker`, `ProductionSnapshot`, `WindowedTally`, `ProductionHistogram` |

### 应用层一览

| 目录 | 职责 | 关键文件 |
|---|---|---|
| `Rcs.UI/` | 组合根：装配控件、转发事件、读快照刷新遥测 | `Forms/MainForm.cs`, `Program.cs` |
| `Rcs.UI/Controls/` | 壳层控件（模块概述在 `GridViewControl.cs`） | `GridViewControl`, `HmiWidgets`, `PathfinderChoice` |
| `Rcs.UI/Rendering/` | SkiaSharp 渲染引擎（模块概述在 `SceneRenderer.cs`） | `ILayer`, `SceneRenderer`, `SceneContext`, `RobotRenderer` |
| `Rcs.UI/Input/` | 键位映射（方向键/WASD → DriveCommand） | `DriveKeyMap.cs` |

---

## 3. 线程模型（本项目最关键的设计）

- **统一仿真线程**（`SimulationEngine.Start` 启动，V3 §3.4）：固定 10 ms 步长，按同一 dt
  逐台推进已注册机器人的 `Advance(dt)`，消费指令队列。位移由墙钟时间的固定步长累积器决定，
  UI 卡顿不影响运动准确性。启停/暂停/单步都由引擎持有，机器人本体不再自持线程。
- **暂停握手**：引擎在循环顶部与每步之间双重确认暂停标志（`_gate` 锁 + 超时自旋），
  保证「单步」与「暂停」并发时不会多推一步。停止时先 join 线程再对每台车 `SettleStopped()` 归零速度。
- **UI 线程**：只投递意图（`Press`/`Release`/`NavigateTo`）+ 读不可变 `RobotSnapshot`。
  快照整体替换、整体读取，天然无撕裂，**UI 代码里没有一处 `Invoke`/`lock`**。
- **渲染定时器**（约 60 FPS）：只负责把最新快照画出来，不参与积分。

---

## 4. 统一接口与多机器人扩展

### IRobot —— 机器人统一契约（`src/Rcs.Core/Robots/IRobot.cs`）

按四组能力划分（运行控制已上移到引擎），上层（UI/编队/将来的调度器）只依赖它：

1. **身份与状态**：`Id` / `Snapshot` / `Mode` / `Phase` / `Heading` / `CurrentCell` /
   `IsMoving` / `IsRotating` / `AngularSpeed` / `Arrived` / `LastSafetyDecision` / `LastSearch`
2. **运动参数**：`MaxSpeed` / `Acceleration` / `PhysicalSpec` / `LoopRoute`
3. **手动驾驶**：`Press` / `Release` / `ResetInput` / `IsKeyHeld` / `HeldSeconds`
4. **导航与任务**：`Pathfinder` / `SetObstacleMap` / `NavigateTo` / `NavigateAlong` / `SetRoute` / `ResetTo`

运动执行只暴露 `Advance(dt)` / `SettleStopped()` 与只读 `IsPaused`；
`Start` / `Stop` / `Pause` / `Resume` / 单步等运行控制归 `SimulationEngine`。

### 已就位的扩展点

- `SimulationEngine`：统一仿真时钟，`Register`/`Unregister` 按 Id 排序管理多车，
  `Start`/`Pause`/`Resume`/`Stop`/`StepSeconds` 整体控制；为多机器人同步步调预留。
- `RobotFleet`：退化为纯状态收集器（注册表 + 快照聚合），`AddRobot` 会把车注册进引擎；
  不再自持线程，生命周期由引擎统一管理。
- `MainForm._robot` 已声明为 `IRobot`，`_engine` 持有 `SimulationEngine`：
  扩成多机时循环渲染快照即可，交互代码不重写。
- `SceneContext.Robots` 本就是快照**列表**，`RobotRenderer` 已按列表逐台绘制并支持高亮指定 Id——
  渲染层天然支持多机，无需改动。
- 寻路契约 `IPathfinder` / `IOrientedPathfinder` 与算法实现解耦，新增算法只需实现接口。
- **任务派发契约 `ITaskSource`**：派题（去哪）与交通裁决（能不能走）已分家。
  `TrafficCoordinator.TaskSource` 可整体替换——接入分拣格口投递、订单驱动派题或
  货架回流策略时只需提供新的 `ITaskSource`，不必改协调器。

### 多机与仓储业务现状

- 多机调度**已实现**：`TrafficCoordinator` 负责预约、死锁仲裁、路口租约、段授权与度量；
  UI 支持最多 80 台（`MainForm.MaxRobotCount`），可增删单台、单机启停。
- 仓储随机派题**已实现**：36×24 仓储地图上执行五阶段动线
  「驶出工位 → 去货架取货 → 回下方入口 → 沿墙下移到正下方 → 进工位中心放货」。
- 任务已实体化：`TrafficAgent.CurrentTask` 是 `WarehouseTask`（编号/类型/目标格/工位/起点），
  `Goal` 仍是目标格唯一真源。
- **尚未实现**：分拣格口与订单模型、货架空/满状态、货架回库、取放货动作确认。
  目前是「取货—送货运几何循环」：到达货架旁即视为取货，到工位中心即视为放货。
  派题失败时的「任务不丢失、下一步重试」已是回流的雏形（`TaskAssignRetries`）。

### 产能统计（Production）

- **口径**：全队合计「每分钟完成多少个任务」，分母是**仿真时间**而非墙钟——
  同一份代码在不同负载的机器上跑，墙钟产能会差好几倍，仿真产能可复现。
- **排除人工**：人工点地图走显式导航分支，不产生周期事件，天然不计入。
- **两种来源、一套统计**：业务单据（WES 工单，Server 侧）与仿真循环（UI 侧五阶段一圈）
  各占一档，`ProductionSnapshot.DominantSource` 标注来源，UI 显示时带「业务/仿真」后缀。
- **实时读出**：`GET /api/v1/metrics/production`（Server）返回 rpm、平均/中位/p90 周期、
  样本数与加速比；UI 右侧「产能」行显示同样口径。
- **成本**：周期事件 O(1) 数组自增；快照按需生成；仿真热路径每步只多一次 double 加法。

---

## 5. 对外通信层（HTTP / UDP / TCP / gRPC）

RCS 对外提供**四条**通道，每条对应一个独立的协议知识点，且互不替代：

| 通道 | 端口 | 方向 | 语义 | 适用场景 |
|---|---|---|---|---|
| REST | 5000 | WES → RCS 请求/响应 | 短连接、幂等、可重试 | 下单、查状态、查产能 |
| UDP 遥测 | 5003 | RCS → 订阅方 单向广播 | 无连接、可丢、按帧覆盖（最新值） | 高频车辆位置刷新 |
| TCP 任务 | 5002 | 双向长连接 | 有序、可靠、有受理回执 | 任务下行 + 报工上行 |
| gRPC | 5001 | 双向，含服务端流 | HTTP/2 多路复用 + 强类型 IDL | 车队状态订阅、跨语言集成 |

> **为什么 gRPC 必须单独占一个端口**：明文（h2c）下没有 ALPN 协商，无法与 HTTP/1.1
> 共用监听端口。`RcsUiWebHost` 因此单独监听 5001 并强制 `HttpProtocols.Http2`。

### 分层与依赖

```
Rcs.Contracts  ←  Rcs.Core  ←  Rcs.Net  ←  { Rcs.Server, Rcs.UI }
                                    ↑
                                Rcs.Grpc  ←  Rcs.Net
```

- `Rcs.Core` / `Rcs.Contracts` 保持**零外部依赖**，不感知任何协议。
- `Rcs.Net` 是唯一允许读取 Core 运行状态并序列化为三种协议的适配层。
- `FleetStateProjector` 是**唯一**把 `TrafficAgent` + `IRobot` 转成对外状态的地方——
  四条通道拿到的是同一份投影结果，不存在「HTTP 报的值和 UDP 报的不一样」。

### WES 仿真控制台（`Rcs.UI/Forms/WesSimulatorForm.cs`）

一个可交互的仿真 WES，用来把上述四条通道跑通并肉眼对照：

- **任务下发**：下拉框切 `HTTP` / `TCP`，同一份 `CreateTaskRequest` 走两条路径。
- **车辆状态**：下拉框切 `UDP 遥测` / `gRPC 流式`，面板并列展示两种「服务端推、客户端收」。
  两源在稳定态下产出的行**逐字一致**（`UDP` 黑色、`gRPC` 紫色，仅作来源标识）。
- **报文追踪**：日志区按 `[HTTP]` `[UDP` `[TCP]` `[gRPC` 前缀着色，可直观看到帧节奏差异。
- **失效可见**：UDP 超过 2 s 无帧时整列置灰显示「遥测中断」，不会继续展示旧坐标冒充正常。

### 线程安全约订（踩过的坑）

UI 线程每帧把车队快照写入缓存（`RefreshFleetTelemetryCache`），后台 gRPC 线程只做
`Volatile.Read`。**禁止**在 gRPC 处理线程上 `Control.Invoke` 回 UI 线程取数：
UI 线程若不泵消息（例如被同步等待），两侧会互等成死锁。

---

## 6. 阅读顺序建议

1. `Grid/GridPrimitives.cs` + `GridCellGeometry.cs` —— 先懂坐标约定（格心基准、Floor 取整）。
2. `Robots/IRobot.cs` —— 统一契约，建立「机器人能做什么」的全景。
3. `Simulation/SimulationEngine.cs` —— 统一仿真线程如何按 dt 推进多车、启停与单步握手。
4. `Tasks/ITaskSource.cs` —— 任务派发契约；再看 `WarehouseRoamTaskSource.cs` 的五阶段动线。
5. `Traffic/TrafficCoordinator.cs`（先读类注释的五项检查）—— 多机如何共享格与路口。
6. `Robots/Robot.cs` —— 类注释有「阅读导航」；它刻意不拆（共享一把锁与一组字段），按导航顺序看。
7. `Motion/MotionRequest.cs` → `SafetyController.cs` —— 理解「请求≠放行」的安全链路。
8. `Pathfinding/IPathfinder.cs` → `TravelCostModel.cs` —— 几何版与时间版寻路的差异。
9. `Rcs.UI/Forms/MainForm.cs` —— 组合根如何把上述模块装配成可交互界面。

---

## 7. 约定

- 注释与文档用中文；命名用英文 PascalCase。
- 「米→格」换算只允许 `GridCellGeometry.CellAt` 一处实现；车体尺寸真源只有 `RobotPhysicalSpec`。
- 默认参数集中在 `Robot.DefaultMaxSpeed` / `DefaultAcceleration`（当前 1.5 / 1.5），改动须同步
  `SpeedTests` / `RobotChecks` 的硬编码断言（这是有意的设计决定，不是重构副作用）。
- `artifacts/` 为运行/诊断产物，已加入 `.gitignore`，不入库。
