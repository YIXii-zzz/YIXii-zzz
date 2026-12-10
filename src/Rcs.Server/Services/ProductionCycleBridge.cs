using Rcs.Core.Production;
using Rcs.Core.Tasks;

namespace Rcs.Server.Services;

/// <summary>
/// 把 RCS 业务任务完成事件桥接进产能统计。
/// <para>
/// <b>为什么需要这一层：</b>事件回调发生在仿真线程，而产能统计还需要仿真时间与
/// 加速比。把「读时钟」与「写统计」集中在一个明确的订阅者里，比散落在管理器各处
/// 更容易核对，也方便测试时替换。
/// </para>
/// <para>
/// <b>线程安全：</b>订阅回调与仿真推进在同一线程（都由 <c>SimulationEngine</c> 驱动）；
/// 统计器自身有锁，是因为 HTTP 请求线程也会读快照。
/// </para>
/// </summary>
public sealed class ProductionCycleBridge : IDisposable
{
    private readonly HttpQueueTaskSource _taskSource;
    private readonly ProductionTracker _tracker;
    private readonly Func<(double SimSeconds, double WallSeconds)> _clock;

    /// <summary>
    /// 创建桥接器并立即开始订阅。
    /// </summary>
    /// <param name="taskSource">业务任务源（提供完成事件）。</param>
    /// <param name="tracker">产能统计器。</param>
    /// <param name="clock">
    /// 时钟读数函数：返回当前仿真秒与墙钟秒。
    /// <para>
    /// 用委托而不是直接依赖交通协调器，是为了让本类可以在无仿真环境（单测）里
    /// 被喂入任意时间，也让「时间从哪来」在构造处一目了然。
    /// </para>
    /// </param>
    public ProductionCycleBridge(
        HttpQueueTaskSource taskSource,
        ProductionTracker tracker,
        Func<(double SimSeconds, double WallSeconds)> clock)
    {
        _taskSource = taskSource ?? throw new ArgumentNullException(nameof(taskSource));
        _tracker = tracker ?? throw new ArgumentNullException(nameof(tracker));
        _clock = clock ?? throw new ArgumentNullException(nameof(clock));

        _taskSource.TaskCompleted += OnTaskCompleted;
    }

    private void OnTaskCompleted(HttpTaskCompletedArgs args)
    {
        var (simSeconds, wallSeconds) = _clock();

        _tracker.OnCycleCompleted(new ProductionEvent(
            SimSeconds: simSeconds,
            WallSeconds: wallSeconds,
            RobotId: args.RobotId,
            Source: ProductionCycleSource.Business,
            Kind: args.Task.Kind,
            DurationSeconds: args.DurationSimSeconds,
            ExternalTaskId: args.Task.TaskId));
    }

    /// <inheritdoc />
    public void Dispose() => _taskSource.TaskCompleted -= OnTaskCompleted;
}
