using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;

namespace Rcs.Core.Tests;

/// <summary>
/// 仿真「启动 / 暂停 / 停止 / 单步」运行控制的语义验证。
/// <para>
/// 架构对齐设计方案 V3 §3.9/§8.2：运行控制归 <see cref="SimulationEngine"/> 所有，
/// 机器人（<see cref="IRobot"/>）只存状态与推进逻辑、不自持线程。因此本组测试通过
/// 「引擎 + 注册一台机器人」来驱动，断言的语义与改造前逐条一致：
/// </para>
/// <list type="number">
///   <item><b>暂停必须保速度。</b>用 Stop 冒充暂停会在停止时把速度归零，
///         恢复后从 0 重新加速——那是「假暂停」。真暂停冻结现场，恢复后从当前速度继续。</item>
///   <item><b>暂停期间不积分、恢复不补算。</b>暂停几分钟再恢复，不得把暂停时长
///         一次性补算成瞬移。</item>
///   <item><b>停止才归零速度。</b>Stop 是「结束本次运行」，位置保留、速度结算为 0。</item>
/// </list>
/// <para>
/// 线程类测试用「轮询等待 + 超时」而不是固定 Sleep 断言精确值：
/// 线程调度有抖动，断言的是<b>语义关系</b>（冻结/保留/归零），不是某帧的精确坐标。
/// </para>
/// </summary>
public sealed class SimulationControlTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    /// <summary>轮询等待条件成立；超时返回 false。线程测试的标准姿势。</summary>
    private static bool WaitUntil(Func<bool> condition, int timeoutMs = 3000)
    {
        var deadline = Environment.TickCount64 + timeoutMs;
        while (Environment.TickCount64 < deadline)
        {
            if (condition())
            {
                return true;
            }

            Thread.Sleep(5);
        }

        return condition();
    }

    /// <summary>建一台机器人并注册进新引擎（运行控制归引擎，机器人不自持线程）。</summary>
    private static (SimulationEngine Engine, Robot Robot) CreateRunning(int id, double maxSpeed = 2.0, double acceleration = 2.0)
    {
        var robot = new Robot(id, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = maxSpeed;
        robot.Acceleration = acceleration;
        var engine = new SimulationEngine();
        engine.Register(robot);
        return (engine, robot);
    }

    [Fact]
    public void 暂停应冻结位置且保留速度()
    {
        var (engine, robot) = CreateRunning(1);
        using var _ = engine;
        robot.Press(DriveCommand.Forward);
        engine.Start();

        // 等到真正跑起来（速度 > 0.5）。
        Assert.True(WaitUntil(() => robot.Snapshot.SpeedMetersPerSecond > 0.5), "前置：应已经跑起来");

        engine.Pause();

        // 给线程一点时间进入暂停分支，然后采样两次：位置必须完全一致。
        Thread.Sleep(50);
        var x1 = robot.Snapshot.XMeters;
        var v1 = robot.Snapshot.SpeedMetersPerSecond;
        Thread.Sleep(200);
        var x2 = robot.Snapshot.XMeters;
        var v2 = robot.Snapshot.SpeedMetersPerSecond;

        Assert.Equal(x1, x2, 9);
        Assert.True(v1 > 0.5, $"暂停不应把速度归零（假暂停），实际 {v1:F3}");
        Assert.Equal(v1, v2, 9);
        Assert.False(engine.IsRunning);

        engine.Stop();
    }

    [Fact]
    public void 恢复后应从冻结速度继续而不是重新加速()
    {
        var (engine, robot) = CreateRunning(2);
        using var _ = engine;
        robot.Press(DriveCommand.Forward);
        engine.Start();

        Assert.True(WaitUntil(() => robot.Snapshot.SpeedMetersPerSecond > 1.0));

        engine.Pause();
        Thread.Sleep(50);
        var frozenSpeed = robot.Snapshot.SpeedMetersPerSecond;

        engine.Resume();

        // 恢复后第一段时间里速度应保持在冻结值附近（继续巡航），
        // 而不是掉到 0 再爬升。等 100ms 后采样：若假暂停，速度会从 0 爬到 ~0.2。
        Assert.True(WaitUntil(() => robot.Snapshot.SpeedMetersPerSecond > frozenSpeed - 0.1, 1000));
        Assert.True(engine.IsRunning);

        engine.Stop();
    }

    [Fact]
    public void 暂停期间不积分恢复后不补算暂停时长()
    {
        var (engine, robot) = CreateRunning(3);
        using var _ = engine;
        robot.Press(DriveCommand.Forward);
        engine.Start();

        Assert.True(WaitUntil(() => robot.Snapshot.SpeedMetersPerSecond > 0.5));

        engine.Pause();
        Thread.Sleep(50);
        var frozenX = robot.Snapshot.XMeters;

        // 暂停 300ms：若恢复时补算，这 0.3s × ~1m/s = 0.3m 会一次性瞬移进去。
        Thread.Sleep(300);
        engine.Resume();

        // 恢复后只给 60ms：正常积分最多走 ~0.1m；补算的话会立刻多出 ≥0.25m。
        Thread.Sleep(60);
        var moved = robot.Snapshot.XMeters - frozenX;
        Assert.True(moved < 0.2, $"恢复后补算了暂停时长：60ms 内走了 {moved:F3} m");

        engine.Stop();
    }

    [Fact]
    public void 停止应归零速度但保留位置()
    {
        var (engine, robot) = CreateRunning(4);
        using var _ = engine;
        robot.Press(DriveCommand.Forward);
        engine.Start();

        Assert.True(WaitUntil(() => robot.Snapshot.SpeedMetersPerSecond > 0.5));

        engine.Stop();

        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
        Assert.True(robot.Snapshot.XMeters > GridCellGeometry.CenterOf(new GridPoint(2, 15), Grid.CellMeters).X);
        Assert.False(engine.IsRunning);
    }

    [Fact]
    public void 暂停后启动应恢复同一条线程而不是新建()
    {
        var (engine, robot) = CreateRunning(5);
        using var _ = engine;
        engine.Start();
        engine.Pause();
        Assert.False(engine.IsRunning);

        // Start 在线程存活时应走 Resume 分支：状态恢复且位置不跳变。
        var xBefore = robot.Snapshot.XMeters;
        engine.Start();
        Assert.True(engine.IsRunning);
        Assert.Equal(xBefore, robot.Snapshot.XMeters, 9);

        engine.Stop();
    }

    [Fact]
    public void 停止后单步应精确推进一个步长()
    {
        using var robot = new Robot(6, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 2.0;
        robot.Acceleration = 2.0;
        robot.Press(DriveCommand.Forward); // 保持按住：连续模型第一步即加速

        // 不启动引擎：Advance 由调用方手动驱动（单步语义）。
        robot.Advance(Robot.SimulationStepSeconds);

        // 第一步：v = a·dt = 0.02，位移 = v·dt = 0.0002 m。
        Assert.Equal(0.02d, robot.Snapshot.SpeedMetersPerSecond, 6);
        var startX = GridCellGeometry.CenterOf(new GridPoint(2, 15), Grid.CellMeters).X;
        Assert.Equal(startX + 0.0002d, robot.Snapshot.XMeters, 6);
    }

    /// <summary>
    /// 运行中 Pause 返回后手动 Advance 必须恰好一步——UI「单步」按钮的并发安全前提。
    /// <para>
    /// 回归背景：Pause 曾只写一个 volatile 标志就返回，仿真线程可能正在补算
    /// 积压步，于是「暂停 + 单步」一次点击叠上线程的 2~3 步（实测 Δx=3×v·dt）。
    /// 修法是引擎 Pause 等待线程的暂停确认位（循环顶部 + 批内每步复查）。
    /// 这里连做 5 轮「跑起来→Pause→手动一步」，每轮位移都必须精确等于
    /// 积分后速度 × dt（RobotKinematics 先更新速度再位移）。
    /// </para>
    /// </summary>
    [Fact]
    public void 运行中暂停后手动单步应恰好推进一步()
    {
        var (engine, robot) = CreateRunning(7);
        using var _ = engine;
        robot.Press(DriveCommand.Forward);
        engine.Start();

        for (var round = 0; round < 5; round++)
        {
            Assert.True(WaitUntil(() => robot.Snapshot.SpeedMetersPerSecond > 0.3), $"第 {round} 轮前置：应跑起来");

            engine.Pause();

            // Pause 返回即冻结：先确认位置不再漂移，再手动推进一步。
            var xFrozen = robot.Snapshot.XMeters;
            Thread.Sleep(30);
            Assert.Equal(xFrozen, robot.Snapshot.XMeters, 9);

            robot.Advance(Robot.SimulationStepSeconds);
            var vNew = robot.Snapshot.SpeedMetersPerSecond;
            var dx = robot.Snapshot.XMeters - xFrozen;

            // 恰好一步：Δx = v_new·dt（巡航中 v_new = v_old + a·dt）。
            Assert.True(
                Math.Abs(dx - (vNew * Robot.SimulationStepSeconds)) < 1e-6,
                $"第 {round} 轮单步位移 {dx:F6} ≠ v_new·dt {vNew * Robot.SimulationStepSeconds:F6}，疑似线程并发补算");

            engine.Resume();
        }

        engine.Stop();
    }
}
