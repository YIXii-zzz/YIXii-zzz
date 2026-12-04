using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Motion;
using Rcs.Core.Pathfinding;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Robots（机器人本体）
// ═══════════════════════════════════════════════════════════════════
// 本模块是 Core 层的「执行中枢」，把导航模块算出的路径变成带物理过程的运动：
//   · IRobot.cs（本文件）   —— 统一机器人契约：状态/参数/手动/导航四组能力 + 推进一步，
//                              多机器人扩展时上层只依赖它；运行控制归 Simulation 引擎；
//   · Robot.cs              —— 唯一实现：带锁状态机（只存状态与推进逻辑，不自持线程）；
//   · RobotFleet.cs         —— 多机器人状态集合：注册/查找/生命周期，推进由引擎统一负责；
//   · RobotSnapshot.cs      —— 不可变状态快照，仿真线程写、UI 线程读的无锁通道；
//   · RobotPhysicalSpec.cs  —— 车体尺寸/安全边距/旋转参数的唯一真源；
//   · Kinematics.cs         —— 直线与旋转两套同形的一维运动学纯函数；
//   · GridRoutePlanner.cs   —— 仅供测试基线用的无障碍直连折线（非生产寻路）。
// 依赖方向：Robots → Grid / Input / Motion / Pathfinding / Geometry，不被下层反向依赖。
// ═══════════════════════════════════════════════════════════════════

namespace Rcs.Core.Robots;

/// <summary>
/// <b>契约判定所需的最小只读视图。</b>
/// <para>
/// 交通授权（<c>TrafficAuthority.TryIssue</c>）、契约结算（<c>ContractRegistry.SettleCompleted</c>）
/// 与物理占用（<c>PhysicalOccupancy.Update</c>）合计只用到这 4 个成员。把它们抽成独立接口，
/// 是为了让<b>离线重放</b>能用轻量记录（一段轨迹的某一帧）参与判定，
/// 而不必构造完整 <see cref="Robot"/>——既避免重放时引入真实运动副作用，
/// 也避免为测试复制一份等价逻辑（那会让验证失去意义）。
/// </para>
/// <para>
/// <b><see cref="IRobot"/> 继承本接口</b>，因此现有全部调用点无需改动。
/// </para>
/// </summary>
public interface IRobotPoseSource
{
    /// <summary>机器人编号，从 1 开始，编队内唯一。</summary>
    int Id { get; }

    /// <summary>不可变状态快照（位姿、速度、朝向、剩余路线）。</summary>
    RobotSnapshot Snapshot { get; }

    /// <summary>车体尺寸与安全边距的唯一真源。</summary>
    RobotPhysicalSpec PhysicalSpec { get; }

    /// <summary>
    /// 当前已行驶的累计弧长（米），从最近一次路径建立时算起。
    /// <para>
    /// <b>为什么交通侧需要它：</b><see cref="MotionContract"/> 的起止位置以累计弧长
    /// 定义（与段/契约同一坐标系）。判定「契约是否已完成」必须读它，
    /// 而 <see cref="IRobot.RemainingRouteMeters"/> 是相对终点的距离，无法表达契约边界。
    /// </para>
    /// </summary>
    double DistanceAlongMeters { get; }
}

/// <summary>
/// <b>统一机器人契约。</b>上层（UI、编队、将来的调度系统）与机器人交互的唯一入口，
/// 按四组能力 + 推进入口划分，多机器人扩展时只需面向本接口编程：
/// <list type="number">
///   <item><b>身份与状态</b>：Id / Snapshot / Mode / Phase / Heading / CurrentCell /
///         IsMoving / IsRotating / AngularSpeed / Arrived / LastSafetyDecision / LastSearch；</item>
///   <item><b>运动参数</b>：MaxSpeed / Acceleration / PhysicalSpec / LoopRoute；</item>
///   <item><b>手动驾驶</b>：Press / Release / ResetInput / IsKeyHeld / HeldSeconds；</item>
///   <item><b>导航与任务</b>：Pathfinder / SetObstacleMap / NavigateTo / NavigateAlong /
///         SetRoute / ResetTo；</item>
///   <item><b>推进入口</b>：Advance / SettleStopped —— 由 <c>Simulation.SimulationEngine</c>
///         统一调用；运行控制（启动/停止/暂停/恢复）归引擎所有，不在本契约里
///         （设计方案 V3 §8.2：机器人只存状态，何时推进由引擎决定）。</item>
/// </list>
/// <para>
/// <b>线程约定（实现必须遵守）：</b>状态属性与指令方法都可从任意线程调用；
/// 状态读取要么走加锁属性、要么读不可变 <see cref="Snapshot"/>，调用方无需自行加锁。
/// <see cref="Advance"/> 由引擎线程逐帧调用；外部手动单步只允许在引擎暂停/停止时进行，
/// 引擎的暂停握手保证不存在并发推进。
/// </para>
/// <para>
/// <b>为什么接口不含 DiagnosticLog：</b>诊断日志是实现细节而非交互能力，
/// 需要时按具体类型访问，避免契约被非功能性成员撑大。
/// </para>
/// </summary>
public interface IRobot : IRobotPoseSource, IDisposable
{
    // ── 1. 身份与状态 ──────────────────────────────────────────────
    // Id / Snapshot / PhysicalSpec / DistanceAlongMeters 由 IRobotPoseSource 提供。

    /// <summary>当前驱动方式（自动巡航 / 手动驾驶）。</summary>
    RobotMode Mode { get; }

    /// <summary>当前自动巡航阶段。手动模式下恒为 <see cref="CruisePhase.Idle"/>。</summary>
    CruisePhase Phase { get; }

    /// <summary>
    /// 当前朝向的最近离散四方向（派生视图）。手动连续驾驶的朝向可以是任意角，
    /// 精确朝向读 <see cref="RobotSnapshot.HeadingRadians"/>；寻路/交通的离散口径用本属性。
    /// </summary>
    GridDirection Heading { get; }

    /// <summary>当前所在格：手动模式取底盘格，自动模式按物理坐标反推。</summary>
    GridPoint CurrentCell { get; }

    /// <summary>
    /// 重规划起点格：行进中取路径上前方第一个未走到的格心，静止/手动时取当前格。
    /// 上层点击重规划应以它为寻路起点（而非 <see cref="CurrentCell"/>），
    /// 新路径才能从前方接上，不回退已走过的格心。
    /// </summary>
    GridPoint PlanningStartCell { get; }

    /// <summary>是否仍在运动（含未完成的路段、旋转、待执行指令与制动段）。</summary>
    bool IsMoving { get; }

    /// <summary>是否正在原地旋转（此时线速度为 0，位置不变）。</summary>
    bool IsRotating { get; }

    /// <summary>当前角速度（rad/s，带符号）；不在旋转时为 0。</summary>
    double AngularSpeed { get; }

    /// <summary>是否已抵达最近一次导航的目标格（任务完成）。</summary>
    bool Arrived { get; }

    /// <summary>累计完成的有效导航任务次数（每到达一次非零路径终点自增 1）。</summary>
    int CompletedTaskCount { get; }

    /// <summary>单机是否处于停止锁定状态（停机期间不推进运动，但保留真实空间占用）。</summary>
    bool IsStopped { get; }

    /// <summary>
    /// 当前导航任务的目的地；无任务为 null。与 <see cref="Arrived"/> 合用即
    /// 「有任务且未完成」判据；手动接管/复位/退让丢弃路径时清空（任务失效）。
    /// </summary>
    GridPoint? NavigationDestination { get; }

    /// <summary>最近一次安全裁决；自动巡航/静止时可能为 null。</summary>
    SafetyDecision? LastSafetyDecision { get; }

    /// <summary>最近一次寻路结果；从未规划过时为 null。</summary>
    PathfindingResult? LastSearch { get; }

    // ── 2. 运动参数 ────────────────────────────────────────────────

    /// <summary>巡航速度上限（m/s），赋值即刻生效。</summary>
    double MaxSpeed { get; set; }

    /// <summary>加速度（m/s²），赋值即刻生效；正无穷为测试用理想传送通道。</summary>
    double Acceleration { get; set; }

    /// <summary>
    /// 手动驾驶制动减速度（m/s²）：松键后尽快停稳，只作用于手动分支；
    /// 自动巡航仍用 <see cref="Acceleration"/>。
    /// </summary>
    double ManualDeceleration { get; set; }

    /// <summary>自动巡航是否循环往复。</summary>
    bool LoopRoute { get; set; }

    // ── 3. 手动驾驶 ────────────────────────────────────────────────

    /// <summary>
    /// 按键按下。新按下进入按住状态，运动由 <see cref="Advance"/> 持续驱动
    /// （前进=加速到限速、左右=匀速无极旋转）；OS 自动重复被丢弃。
    /// </summary>
    bool Press(DriveCommand command);

    /// <summary>按键抬起，返回实际按住时长（仿真秒）。</summary>
    double Release(DriveCommand command);

    /// <summary>清空按键状态（窗口失焦时调用，防止按键卡住）。</summary>
    void ResetInput();

    /// <summary>
    /// 显式恢复被手动接管挂起的导航任务：对原目的地重新寻路并切回自动。
    /// <para>
    /// 只在<b>用户主动调用</b>时发生（UI「恢复导航」按钮），手动结束不会自动恢复。
    /// 车还在滑行时只登记请求、等停稳后再切自动，保证恢复后全程四方向移动。
    /// 无挂起任务时返回「不可达」结果，机器人原地不动。
    /// </para>
    /// </summary>
    PathfindingResult ResumeNavigation();

    /// <summary>
    /// 是否有等用户点「恢复导航」的挂起任务。与「此刻是否手动」无关：
    /// 手动结束后任务仍挂在这里，直到用户恢复或下发新任务。
    /// </summary>
    bool HasSuspendedNavigation { get; }

    /// <summary>
    /// 退出手动、回到自动待命（<b>协调器专用</b>，不供 UI 使用）。
    /// <para>
    /// <b>为什么需要它：</b>让行后退走手动链路（<c>TakeManualControl</c>），
    /// 退完必须把车交回自动，否则它变成「Manual + 无路径 + 无任务」的静止车，
    /// 既不移动、又挡路，还会被别的车当成「静止占用」障碍，把整条通道锁死。
    /// 实测该情形让一台车锁死另外两台共 56 秒。
    /// </para>
    /// <para>
    /// 与 <see cref="ResumeNavigation"/> 的区别：那个是「按原目的地继续跑」，
    /// 且只该由用户点击触发；这个只负责「把人放开、回到自动待命」，
    /// 不自动续跑，由协调器的派题链路决定下一步去哪。
    /// </para>
    /// </summary>
    void ReleaseManualControl();

    /// <summary>
    /// 此刻是否由用户键盘控制（已接管，即使还没开过车）。
    /// 协调器据此在本车被人接管期间停手，保证手动优先。
    /// </summary>
    bool IsUnderManualControl { get; }

    /// <summary>某个驾驶键当前是否处于按住状态。</summary>
    bool IsKeyHeld(DriveCommand command);

    /// <summary>该键已按住多久（仿真秒）；未按下时为 0。</summary>
    double HeldSeconds(DriveCommand command);

    // ── 4. 导航与任务 ──────────────────────────────────────────────

    /// <summary>当前寻路算法。赋值线程安全，下一次规划时生效。</summary>
    IPathfinder Pathfinder { get; set; }

    /// <summary>设置障碍地图；null 表示视为无障碍。</summary>
    void SetObstacleMap(GridObstacleMap? map);

    /// <summary>自动寻路并巡航到目的地；支持运行途中改道。</summary>
    PathfindingResult NavigateTo(GridPoint destination);

    /// <summary>接管一条已规划好的路径（避免同一问题算两次）。</summary>
    bool NavigateAlong(PathfindingResult search);

    /// <summary>直接设定逐格路径（测试基线/诊断用，不检查障碍）。</summary>
    void SetRoute(IReadOnlyList<GridPoint> waypoints);

    /// <summary>复位到指定格心与朝向，清空全部运动现场。</summary>
    void ResetTo(GridPoint cell, GridDirection heading);

    /// <summary>
    /// 清空任务现场（目的地、路径、挂起任务、按键、退让/解卡残余、速度），
    /// <b>保留位置与朝向</b>。UI「停止」用它结束当前这趟活，但不把车搬回起点。
    /// </summary>
    void ResetRoute();

    // ── 5. 推进入口（由 SimulationEngine 统一调用）─────────────────────

    /// <summary>
    /// 推进一个时间步：积分运动、消费指令、刷新快照。返回推进后是否仍在运动。
    /// 引擎线程逐帧调用；外部单步仅在引擎暂停/停止时允许。
    /// </summary>
    bool Advance(double dt);

    /// <summary>
    /// 停止结算：速度归零并发布快照，位置/路径/目标保留。
    /// 由引擎 Stop 在停线程后逐台调用（保持原「停止即归零速度」语义）。
    /// </summary>
    void SettleStopped();

    /// <summary>
    /// 切换单机停止状态（由 <c>Simulation.SimulationEngine</c> 统一调用）。
    /// 设为停止时立即清零速度/角速度与按键状态，保留位置、朝向与真实占用。
    /// </summary>
    void SetStopped(bool stopped);

    // ── 6. 多机交通协调（由 Traffic 协调器每步调用；单车模式不使用）─────

    /// <summary>
    /// 写入本步交通限速（m/s）：执行层与自身安全裁决取小，只收紧不放宽；
    /// 步末自动失效。null 表示无交通干预。
    /// </summary>
    void SetTrafficSpeedCap(double? capMetersPerSecond);

    /// <summary>
    /// 本步正在生效的交通限速（只读，诊断用）：null 表示无干预。
    /// <para>
    /// <b>为什么需要暴露它：</b>排查「交通层放行却零速」时，仅看
    /// <c>LastReason</c> 无法区分「cap=∞ 真的放行」与「cap=0.001 却静默」——
    /// 而这两者需要完全相反的修复。只看 reason 会得出错误结论（实测踩过：
    /// 把 99.5% 的静默限速误判成「交通层放行」）。
    /// </para>
    /// </summary>
    double? TrafficSpeedCap { get; }

    /// <summary>
    /// 写入本步「必须立即停车」标记：true 时速度立即归零，不走减速度平滑。
    /// <para>
    /// 只有「车体已达安全间隔下限、任何前进都是碰撞」才置 true。
    /// 普通几何冲突只给低速限（见 <see cref="SetTrafficSpeedCap"/>），
    /// 由机器人在后续步里按物理减速度平滑跟进——否则会出现
    /// 「直行中途一瞬间从全速归零」的硞速。
    /// </para>
    /// </summary>
    void SetTrafficStopNow(bool stopNow);

    /// <summary>本步是否被协调器要求重规划（路径被他车预约占用）。</summary>
    bool TrafficReplanRequested { get; }

    /// <summary>协调器标记/清除「需要重规划」。</summary>
    void SetTrafficReplanRequested(bool requested);

    /// <summary>
    /// 写入本步旋转许可：false 时旋转冻结（扫掠区被他车占用）；null 清除干预。
    /// 步末自动失效；单车模式不使用。
    /// </summary>
    void SetTrafficRotationAllowed(bool? allowed);

    /// <summary>
    /// 写入本步的<b>车×车净空判据</b>：给定候选车体中心坐标（及可选的候选朝向弧度），
    /// 返回是否与他车保持安全间隔。普通前进的落点硬校验、让行后退、解卡微退都必须通过它；
    /// null 清除干预。步末自动失效；单车模式不使用。
    /// </summary>
    void SetTrafficBodyClearance(Func<double, double, bool>? isClear);

    /// <summary>
    /// 写入本步带朝向的<b>车×车几何净空判据</b>：给定候选车体中心坐标与候选朝向弧度，
    /// 返回是否与他车保持矩形外轮廓安全间隔。
    /// </summary>
    void SetTrafficBodyClearanceWithHeading(Func<double, double, double, bool>? isClear);

    /// <summary>是否正在原地旋转（含被交通冻结者），协调器据此检查扫掠占用。</summary>
    bool IsRotatingNow { get; }

    /// <summary>
    /// 本帧旋转是否被交通冻结。冻结中的车朝向不变、扫过的面积为零，
    /// 因此不构成扫掠障碍（协调器据此不再让周围车绕开它）。
    /// </summary>
    bool IsRotationFrozen { get; }

    /// <summary>是否正在交通退让（让行后退/解卡微退），协调器据此判定退让结束。</summary>
    bool IsRetreating { get; }

    /// <summary>车体是否压上障碍/墙体（矩形判定），供协调器发现卡死并解卡。</summary>
    bool IsFootprintBlocked();

    /// <summary>
    /// 解卡脱困：压障时朝「退完 footprint 安全」的最近格心微退（限速 0.3 m/s）。
    /// 由协调器每步检查触发；退完自动停稳回到手动待命。
    /// </summary>
    void EscapeObstacle();

    /// <summary>
    /// 未来路径位姿采样（位置/朝向/距当前弧长），供预测占用与时间窗冲突检查。
    /// 不含当前位置本身；无路径时为空。
    /// <para>
    /// <paramref name="maxDistanceMeters"/> 限制采样只覆盖眼前这段弧长：
    /// 协调器只需检查未来 <c>HorizonSeconds</c> 内的占用，给上限就能把
    /// 「按整条剩余路径采样」的开销砍掉——这是性能关键，不是可选优化。
    /// 默认 <see cref="double.PositiveInfinity"/> 保持原语义（覆盖全程）。
    /// </para>
    /// </summary>
    IReadOnlyList<(double X, double Y, double Heading, double DistanceAlong)> SampleFuturePoses(
        double spacingMeters,
        double maxDistanceMeters = double.PositiveInfinity);

    /// <summary>
    /// 未来轨迹的<b>时间参数化</b>采样：每个点带「从此刻起多久到达」。
    /// <para>
    /// 与 <see cref="SampleFuturePoses"/> 的区别只在时间维度：那个回答「我会经过哪些位置」，
    /// 这个回答「我几点到那里」。时空预约（同一格/同一路口错时复用）必须依赖后者，
    /// 否则只能退回「一格独占」——对方两秒后才到，我也一步不许进。
    /// </para>
    /// <para>
    /// 时间是<b>理想最早到达时间</b>：按本车加速度上限与拐角停稳旋转推算，
    /// 不含交通限速与他车影响。预约侧须自行叠加安全余量。
    /// </para>
    /// </summary>
    IReadOnlyList<TimedPose> PredictTimedPoses(double spacingMeters, double horizonSeconds);

    /// <summary>当前速度（m/s），协调器估算时间窗用。</summary>
    double CurrentSpeed { get; }

    /// <summary>剩余路径长度（米）；无路径为 0。</summary>
    double RemainingRouteMeters { get; }

    /// <summary>
    /// 交通让行后退：沿当前朝向反方向退一格（走既有速度积分与后方安全裁决，不瞬移）。
    /// 由协调器在死锁仲裁时调用，把争抢的通道/格让出来；退完自动停稳。
    /// </summary>
    void YieldRetreatOneCell();

    // ── 7. 运动段授权（确定性距离指令）────────────────────────────────

    /// <summary>段长度上限（米）。赋值在下次路径变更时生效。</summary>
    double SegmentLengthMeters { get; set; }

    /// <summary>当前路径切分出的运动段。无路径时为空序列。</summary>
    IReadOnlyList<MotionSegment> Segments { get; }

    /// <summary>当前正在执行/等待授权的段；无路径或已跑完为 null。</summary>
    MotionSegment? CurrentSegment { get; }

    /// <summary>当前段是否已获交通授权（未授权时不产生任何位移）。</summary>
    bool IsSegmentGranted { get; }

    /// <summary>
    /// 是否要求交通授权才能前进。默认 false（单车自动放行）；
    /// 交通协调器在注册时设为 true。
    /// </summary>
    bool SegmentGateEnabled { get; set; }


    /// <summary>已获授权的最后一段下标（含）；-1 表示一段都没授权。</summary>
    int GrantedThroughSegment { get; }

    /// <summary>
    /// 已实际完成的段数量（机器人已离开其格集合）。协调器据此释放预约——
    /// 必须是<b>实际离开</b>而不是「预计离开」，否则车被挡住时资源会被过早让出。
    /// </summary>
    int CompletedSegmentCount { get; }

    /// <summary>当前段内剩余距离（米）；无当前段时为 0。</summary>
    double SegmentRemainingMeters { get; }

    /// <summary>
    /// 授权第 0 至 <paramref name="segmentIndex"/> 段（含）可通行。
    /// 用「连续上界」而非逐段布尔，是为了支持跨段连续通行且天然保证授权区间连续。
    /// </summary>
    void GrantSegmentThrough(int segmentIndex);

    /// <summary>撤销全部段授权（尚未执行完的段被打回等待态）。</summary>
    void RevokeSegmentGrant();
}

