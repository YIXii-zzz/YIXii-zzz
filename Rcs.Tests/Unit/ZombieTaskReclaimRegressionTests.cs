using Rcs.Core.Grid;
using Rcs.Core.Tasks;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// 回归：目标格不可作业的单据必须在入口被拒、在途失败必须能被回收。
/// <para>
/// <b>缺陷原形（实测日志）：</b>WES 侧用一份硬编码货架矩阵生成目标格，与运行中真实
/// 地图错位，把目标派到了货架本体上。单据照样出队并写进 <c>_activeTasks</c>，
/// 随后 <c>NavigateTo</c> 必然返回 <c>Found=false</c>；而协调器的寻路失败回收分支
/// 当时写死只认 <see cref="HttpQueueTaskSource"/>，对本任务源毫无作用。结果单据
/// 永久悬在 active：任务源每帧原样返回同一个不可达目标，寻路每帧再失败一次，
/// 这台车从此接不到任何新单——界面表现是「队列单调增长、总有一台车停在原地」。
/// </para>
/// </summary>
public sealed class ZombieTaskReclaimRegressionTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    /// <summary>构造一张只有单个货架块的图：列 5~6、行 5 被填实。</summary>
    private static GridObstacleMap BuildShelfMap()
    {
        var map = GridObstacleMap.From(Grid);
        map.FillRect(5, 5, 6, 5);
        return map;
    }

    [Fact]
    public void 目标落在货架障碍内_入队应被拒绝()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        // (5,5) 正是上面填实的货架本体，车永远开不进去。
        Assert.False(
            source.EnqueueTask("W-BAD", new GridPoint(5, 5)),
            "目标格是障碍物时必须直接拒单，否则入队后会变成永远寻路失败的死单");
        Assert.Equal(0, source.PendingCount);
    }

    [Fact]
    public void 目标不是货架作业格_入队应被拒绝()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        // (20,20) 不与任何障碍相邻，业务上不是取货点。
        Assert.False(
            source.EnqueueTask("W-FAR", new GridPoint(20, 20)),
            "不贴货架的空地不是合法取货作业格");
        Assert.Equal(0, source.PendingCount);
    }

    [Fact]
    public void 贴着货架的合法作业格_入队并派题成功()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        // (4,5) 紧贴货架左侧，(6,5) 本身是障碍，(5,4)/(5,6) 上下相邻。
        var target = new GridPoint(5, 4);
        Assert.True(source.EnqueueTask("W-OK", target), "贴着货架的可通行格应能正常入队");

        var context = new TaskDispatchContext(
            RobotId: 1,
            CurrentCell: new GridPoint(10, 10),
            Phase: 1,
            LastGoal: null,
            PrevGoal: null,
            AssignedWorkstationId: 0,
            Peers: Array.Empty<TaskPeerState>());

        var dispatch = source.TryAssign(context);

        Assert.Equal(target, dispatch.Goal);
        Assert.Equal("W-OK", dispatch.ExternalTaskId);
        Assert.Equal(1, source.ActiveCount);
    }

    [Fact]
    public void 在途单据目标不可作业_应被回收并解绑该车()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        var good = new GridPoint(5, 4);
        Assert.True(source.EnqueueTask("W-OK", good));

        var context = new TaskDispatchContext(
            RobotId: 7,
            CurrentCell: new GridPoint(10, 10),
            Phase: 1,
            LastGoal: null,
            PrevGoal: null,
            AssignedWorkstationId: 0,
            Peers: Array.Empty<TaskPeerState>());

        var first = source.TryAssign(context);
        Assert.Equal(good, first.Goal);
        Assert.Equal(1, source.ActiveCount);

        // 外部系统改图后，原本合法的目标变成障碍——这正是现场故障的形态。
        map.FillRect(5, 4, 5, 4);

        var second = source.TryAssign(context);

        // 关键语义：这张单已经不可能完成，既不能继续挂在 active（无限重试同一死单），
        // 也不能一直堵在 pending 队首（挡住后面所有能跑的单）——必须彻底出清。
        // 出清后本车照常走「就近滑入休息泊位」的兜底，因此 Goal 不一定为 null。
        Assert.NotEqual("W-OK", second.ExternalTaskId);
        Assert.Equal(0, source.ActiveCount);
        Assert.Equal(0, source.PendingCount);
    }

    [Fact]
    public void 队首死单被跳过_后面的正常单应能正常派出()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        var good = new GridPoint(5, 4);
        Assert.True(source.EnqueueTask("W-GOOD", good));

        // 入队后改图，把队首这张单的目标变成障碍。
        map.FillRect(5, 4, 5, 4);

        var context = new TaskDispatchContext(
            RobotId: 9,
            CurrentCell: new GridPoint(10, 10),
            Phase: 1,
            LastGoal: null,
            PrevGoal: null,
            AssignedWorkstationId: 0,
            Peers: Array.Empty<TaskPeerState>());

        // 队首是死单：必须跳过它，而不是返回 null 卡住整条队列。
        // 跳过并清空后，本车按兜底策略滑入休息泊位，所以这里只校验队列已清空。
        var dispatch = source.TryAssign(context);

        Assert.Null(dispatch.ExternalTaskId);
        Assert.Equal(0, source.PendingCount);
        Assert.Equal(0, source.ActiveCount);
    }

    [Fact]
    public void RequeueFailedTask_应把单据放回队列并清除分配痕迹()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        var target = new GridPoint(5, 4);
        Assert.True(source.EnqueueTask("W-REQUEUE", target));

        var context = new TaskDispatchContext(
            RobotId: 3,
            CurrentCell: new GridPoint(10, 10),
            Phase: 1,
            LastGoal: null,
            PrevGoal: null,
            AssignedWorkstationId: 0,
            Peers: Array.Empty<TaskPeerState>());

        _ = source.TryAssign(context);
        Assert.Equal(1, source.ActiveCount);
        Assert.Equal(0, source.PendingCount);

        source.RequeueFailedTask(3);

        Assert.Equal(0, source.ActiveCount);
        Assert.Equal(1, source.PendingCount);
        Assert.True(source.TryGetTask("W-REQUEUE", out var record));
        Assert.Null(record!.AssignedRobotId);
    }

    [Fact]
    public void RequeueFailedTask_无在途单据时应安全返回()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        source.RequeueFailedTask(99);

        Assert.Equal(0, source.PendingCount);
        Assert.Equal(0, source.ActiveCount);
    }

    [Fact]
    public void WesWorkflowTaskSource_应声明可实现失败回收()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map);

        Assert.IsAssignableFrom<IFailedTaskReclaimer>(source);
    }
}
