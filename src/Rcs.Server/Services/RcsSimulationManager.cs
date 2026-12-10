using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;
using Rcs.Core.Grid;
using Rcs.Core.Production;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;

namespace Rcs.Server.Services;

/// <summary>
/// RCS 仿真核心管理器（宿主服务）
/// </summary>
public sealed class RcsSimulationManager : IDisposable
{
    private readonly GridDefinition _grid;
    private readonly GridObstacleMap _map;
    private readonly RobotFleet _fleet;
    private readonly TrafficCoordinator _traffic;
    private readonly HttpQueueTaskSource _taskSource;
    private ProductionCycleBridge? _productionBridge;

    /// <summary>墙钟基准：用于产能加速比诊断（仿真流逝 / 墙钟流逝）。</summary>
    private readonly System.Diagnostics.Stopwatch _wallClock = System.Diagnostics.Stopwatch.StartNew();

    public TrafficCoordinator Traffic => _traffic;
    public HttpQueueTaskSource TaskSource => _taskSource;
    public RobotFleet Fleet => _fleet;
    public GridDefinition Grid => _grid;

    /// <summary>
    /// 产能统计器。
    /// <para>
    /// <b>刻意复用协调器内部那一个</b>：协调器每步都会 <c>Tick</c> 推进时间基准，
    /// 若这里另建一个独立 tracker，它永远收不到 Tick，仿真时长与加速比会恒为 0，
    /// 而产能分母也失去来源。两个口径（业务单据 / 仿真循环）由同一个 tracker
    /// 分别聚合，读取时按 <see cref="ProductionCycleSource"/> 区分。
    /// </para>
    /// </summary>
    public ProductionTracker Production => _traffic.Production;

    public RcsSimulationManager()
    {
        _grid = GridDefinition.Default;
        _map = GridObstacleMap.From(_grid);

        // 创建 HTTP 任务源并挂载到交通协调器
        _taskSource = new HttpQueueTaskSource();
        _traffic = new TrafficCoordinator(_grid, _map, seed: 20261207)
        {
            RoamEnabled = true,
            TaskSource = _taskSource
        };

        _fleet = new RobotFleet(_grid);
        _fleet.AttachTraffic(_traffic);

        // 业务产能桥接：把任务完成事件记入统计器。时钟从协调器读，
        // 这样业务产能与仿真产能共用同一套时间基准（仿真秒），可直接对比。
        // 墙钟时间用于加速比诊断，取一个自管理器创建起单调的秒表读数。
        _productionBridge = new ProductionCycleBridge(
            _taskSource,
            _traffic.Production,
            () => (_traffic.SimSeconds, _wallClock.Elapsed.TotalSeconds));

        // 默认初始化 4 台小车部署在各角落
        _fleet.AddRobot(new GridPoint(1, 1), GridDirection.East);
        _fleet.AddRobot(new GridPoint(_grid.Columns - 2, 1), GridDirection.West);
        _fleet.AddRobot(new GridPoint(1, _grid.Rows - 2), GridDirection.East);
        _fleet.AddRobot(new GridPoint(_grid.Columns - 2, _grid.Rows - 2), GridDirection.West);
    }

    /// <summary>启动仿真物理时钟循环</summary>
    public void Start()
    {
        _fleet.StartAll();
        _fleet.Engine.Start();
    }

    /// <summary>停止仿真</summary>
    public void Stop()
    {
        _fleet.Engine.Stop();
        _fleet.StopAll();
    }

    /// <summary>
    /// 将外部 WES 任务放入 RCS 调度队列
    /// </summary>
    public bool EnqueueTask(
        string taskId,
        GridPointDto target,
        int workstationId,
        TaskType taskType,
        int priority,
        string? callbackUrl)
    {
        var kind = taskType switch
        {
            TaskType.ShelfPick => TaskKind.ShelfPick,
            TaskType.ShelfDelivery => TaskKind.ReturnDelivery,
            _ => TaskKind.Roam
        };

        var goal = new GridPoint(target.X, target.Y);
        return _taskSource.EnqueueTask(taskId, goal, workstationId, kind, priority, callbackUrl);
    }

    public void Dispose()
    {
        _productionBridge?.Dispose();
        Stop();
        _fleet.Dispose();
    }
}
