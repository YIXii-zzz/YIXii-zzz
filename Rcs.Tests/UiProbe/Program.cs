using System.Reflection;
using Rcs.UI.Forms;
using Rcs.UI.Controls;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;


namespace Rcs.Runbar.Probe;

/// <summary>
/// 运行条行为探针：在进程内构造真实 <see cref="MainForm"/>，用反射取私有控件与机器人，
/// 通过 <c>PerformClick</c> 走真实 Click 事件链，验证「单步」「重置视图」「默认加速度」三项。
/// <para>
/// 为什么不用截图判读：遥测数值画在自绘控件里没有文本可取，截图只能看不能断言；
/// 这里直接读 <c>Robot.Snapshot</c> 与 <c>GridViewport.PixelsPerMeter</c>，判据是数值级的。
/// </para>
/// </summary>
internal static class Program
{
    private static int _failures;

    [STAThread]
    private static int Main()
    {
        ApplicationConfiguration.Initialize();
        using var form = new MainForm();
        form.Show();
        Application.DoEvents();

        var robot = Get<Robot>(form, "_robot");
        var engine = Get<SimulationEngine>(form, "_engine");
        var view = Get<GridViewControl>(form, "_gridView");
        var step = Get<Button>(form, "_stepButton");
        var pause = Get<Button>(form, "_pauseButton");
        var start = Get<Button>(form, "_startButton");
        var accelInput = Get<NumericUpDown>(form, "_accelInput");
        var speedInput = Get<NumericUpDown>(form, "_speedInput");
        var cards = Get<RobotCardList>(form, "_cardList");
        var resetView = FindButton(form, "重置视图")!;

        Console.WriteLine("=== A. 默认速度与加速度 ===");
        Check("速度常量 = 1.5", Math.Abs(Robot.DefaultMaxSpeed - 1.5) < 1e-12);
        Check("加速度常量 = 1.5", Math.Abs(Robot.DefaultAcceleration - 1.5) < 1e-12);
        Check("速度输入框初值 = 1.5", speedInput.Value == 1.5m);
        Check("加速度输入框初值 = 1.5", accelInput.Value == 1.5m);
        Check("机器人实例速度 = 1.5", Math.Abs(robot.MaxSpeed - 1.5) < 1e-12);
        Check("机器人实例加速度 = 1.5", Math.Abs(robot.Acceleration - 1.5) < 1e-12);

        Console.WriteLine("=== B. 重置视图 ===");
        // 期望值按 FitTo 公式独立重算（留边 36px），不依赖初始铺满时机。
        var expectedFit = Math.Min(
            (view.ClientSize.Width - 72d) / view.Viewport.Grid.WidthMeters,
            (view.ClientSize.Height - 72d) / view.Viewport.Grid.HeightMeters);
        Check($"启动即正确铺满（{view.Viewport.PixelsPerMeter:F2} ≈ {expectedFit:F2}）",
            Math.Abs(view.Viewport.PixelsPerMeter - expectedFit) < 1e-6);
        view.Viewport.ZoomAt(new PointF(400, 400), 3d);
        view.Viewport.Pan(120, -80);
        Application.DoEvents();
        Check("缩放后偏离铺满值", Math.Abs(view.Viewport.PixelsPerMeter - expectedFit) > 1.0);
        resetView.PerformClick();
        Check($"点击后恢复铺满缩放（{view.Viewport.PixelsPerMeter:F2} ≈ {expectedFit:F2}）",
            Math.Abs(view.Viewport.PixelsPerMeter - expectedFit) < 1e-6);

        Console.WriteLine("=== C. 运行中点单步（新语义：自动暂停并推进一步）===");
        Check("初始处于运行态", engine.IsRunning);
        // 让车先动起来：按前进键 1.2 s（超过长按阈值进入连续前进），再松键制动前取速度。
        robot.Press(Rcs.Core.Input.DriveCommand.Forward);
        WaitUntil(() => robot.Snapshot.SpeedMetersPerSecond > 0.5, 5000);
        var vBefore = robot.Snapshot.SpeedMetersPerSecond;
        var xBefore = robot.Snapshot.XMeters;
        Check($"单步前已在运动（v={vBefore:F3}）", vBefore > 0.5);

        step.PerformClick();
        Application.DoEvents();
        var vAfter = robot.Snapshot.SpeedMetersPerSecond;
        var xAfter = robot.Snapshot.XMeters;
        Check("单步后仿真已暂停", !engine.IsRunning);
        Check("暂停按钮变灰", !pause.Enabled);
        Check("启动按钮可用", start.Enabled);
        // 状态文字已从「管理台徽标」下放到车队卡片：单车模式下查 R01 那张卡即可。
        Check("卡片状态 = 已暂停", CardStatusText(cards, robot.Id) == "已暂停");
        Check($"一步推进了位移（Δx={xAfter - xBefore:F5} > 0）", xAfter > xBefore);
        Check("一步后速度保留（未归零）", vAfter > 0.4);

        Console.WriteLine("=== D. 暂停态连点单步：每点一次恰好一步 ===");
        var x0 = robot.Snapshot.XMeters;
        var v0 = robot.Snapshot.SpeedMetersPerSecond;
        step.PerformClick();
        var x1 = robot.Snapshot.XMeters;
        var v1 = robot.Snapshot.SpeedMetersPerSecond;
        step.PerformClick();
        var x2 = robot.Snapshot.XMeters;
        // 已确认冻结后不存在线程并发，每次点击恰好一步。
        // 位移用积分后的速度算（v_new·dt）：RobotKinematics.Step 先更新速度再位移，
        // 且长按巡航中每步 Δv = a·dt，故 Δx = (v_old + a·dt)·dt。
        var stepDt = Robot.SimulationStepSeconds;
        Check($"第一点击 Δx = v_new·dt（{x1 - x0:F5} vs {v1 * stepDt:F5}）",
            Math.Abs((x1 - x0) - v1 * stepDt) < 1e-4);
        Check($"第一点击 Δv = a·dt（{v1 - v0:F4}）",
            Math.Abs((v1 - v0) - robot.Acceleration * stepDt) < 1e-6);
        Check($"第二点击继续推进（{x2 - x1:F5} > 0）", x2 > x1 + 1e-6);

        Console.WriteLine("=== E. 单步后按启动可恢复 ===");
        start.PerformClick();
        WaitUntil(() => engine.IsRunning, 2000);
        Check("恢复运行", engine.IsRunning);
        Check("暂停按钮恢复可用", pause.Enabled);
        robot.Release(Rcs.Core.Input.DriveCommand.Forward);

        Console.WriteLine("=== F. 动态载入地图并进行运动导航 ===");
        var loadMethod = typeof(MainForm).GetMethod("LoadMapFromFile", BindingFlags.NonPublic | BindingFlags.Instance)!;
        var mapPath = Path.GetFullPath("maps/small-warehouse.json");
        loadMethod.Invoke(form, new object[] { mapPath });
        Application.DoEvents();

        var newRobot = Get<IRobot>(form, "_robot");
        Check("新地图载入后机器人非空", newRobot != null);
        Check("新地图尺寸已更新为 16 列", Get<Rcs.Core.Grid.GridDefinition>(form, "_grid").Columns == 16);
        Check("引擎处于运行状态", engine.IsRunning);

        // 下发导航目标
        var navMethod = typeof(MainForm).GetMethod("NavigateTo", BindingFlags.NonPublic | BindingFlags.Instance)!;
        navMethod.Invoke(form, new object[] { new Rcs.Core.Grid.GridPoint(8, 2) });
        Application.DoEvents();

        // 等待机器人移动
        var initialX = newRobot!.Snapshot.XMeters;
        WaitUntil(() => Math.Abs(newRobot.Snapshot.XMeters - initialX) > 0.05, 1500);
        Check("载入新地图后机器人正常运动行驶（位移发生改变）", Math.Abs(newRobot.Snapshot.XMeters - initialX) > 0.05);

        Console.WriteLine("=== G. 产能监控看板四大板块自动化断言 ===");
        var tpmVal = Get<Label>(form, "_prodThroughputValue");
        var tpmDet = Get<Label>(form, "_prodThroughputDetail");
        var robVal = Get<Label>(form, "_prodRobotStatusValue");
        var robDet = Get<Label>(form, "_prodRobotTimeDetail");
        var cycVal = Get<Label>(form, "_prodCycleQuantiles");
        var cycDet = Get<Label>(form, "_prodCycleDetail");
        var trfVal = Get<Label>(form, "_prodTrafficWait");
        var trfDet = Get<Label>(form, "_prodTrafficDetail");

        var syncProd = typeof(MainForm).GetMethod("SyncProductionStatus", BindingFlags.NonPublic | BindingFlags.Instance)!;
        syncProd.Invoke(form, null);

        // 1. 单机状态下显示
        Check("单机模式核心产能提示正确", tpmVal.Text.Contains("单车模式"));
        Check("单机模式车辆状态提示正确", robVal.Text == "单机独立运行");

        // 2. 模拟接入多机 TrafficCoordinator 进行多场景测试
        var grid = Get<Rcs.Core.Grid.GridDefinition>(form, "_grid");
        var mockTraffic = new Rcs.Core.Traffic.TrafficCoordinator(grid, new Rcs.Core.Grid.GridObstacleMap(grid.Columns, grid.Rows));
        typeof(MainForm).GetField("_traffic", BindingFlags.NonPublic | BindingFlags.Instance)!.SetValue(form, mockTraffic);

        // 场景 A: 启动 20 秒处于采样阶段 (<60s)
        mockTraffic.Production.Tick(20, 20, activeRobots: 4, registeredRobots: 4, trafficStoppedSeconds: 8.5, conflictWaitCount: 3);
        syncProd.Invoke(form, null);

        Check("采样期核心产能正确显示采样中", tpmVal.Text.Contains("采样中 (已运行 20s / 60s)"));
        Check("采样期核心产能使用警示黄强调色", tpmVal.ForeColor.ToArgb() == Color.FromArgb(0xFA, 0xAD, 0x14).ToArgb());
        Check("采样期机器人状态正确显示投入与注册台数", robVal.Text == "投入 4 / 注册 4 台");
        Check("采样期机器人投入时间正确呈现", robDet.Text.Contains("60s投入") && robDet.Text.Contains("累计投入"));
        Check("少于5件时周期栏显示样本不足", cycVal.Text.Contains("样本不足 (0/5)"));
        Check("交通调度栏正确显示等待时间与冲突次数", trfVal.Text.Contains("等待累计: 8.5s") && trfVal.Text.Contains("冲突停顿: 3次"));

        // 场景 B: 推进到 70 秒并完成 10 件任务（每件耗时 15s），退出采样阶段
        mockTraffic.Production.Tick(0, 0, activeRobots: 4, registeredRobots: 4);
        for (var i = 0; i < 10; i++)
        {
            mockTraffic.Production.Tick(10 + i * 5, 10 + i * 5, activeRobots: 4, registeredRobots: 4);
            mockTraffic.Production.OnCycleCompleted(new Rcs.Core.Production.ProductionEvent(
                SimSeconds: 10 + i * 5,
                WallSeconds: 10 + i * 5,
                RobotId: 1 + (i % 4),
                Source: Rcs.Core.Production.ProductionCycleSource.Simulated,
                Kind: Rcs.Core.Tasks.TaskKind.ShelfPick,
                DurationSeconds: 15.0 + i));
        }
        mockTraffic.Production.Tick(70, 70, activeRobots: 4, registeredRobots: 4);
        syncProd.Invoke(form, null);

        Check("满60秒后实时产能显示数值与单位", tpmVal.Text.Contains("件/分") && !tpmVal.Text.Contains("采样中"));
        Check("满60秒后核心产能使用完成绿强调色", tpmVal.ForeColor.ToArgb() == Color.FromArgb(0x00, 0xB5, 0x78).ToArgb());
        Check("累计产能与单机产能正确计算与展示", tpmDet.Text.Contains("累计:") && tpmDet.Text.Contains("单机:"));
        Check("样本充足时周期栏显示P50与P90分位数", cycVal.Text.Contains("P50:") && cycVal.Text.Contains("P90:"));
        Check("周期详情行显示60s均值与累计完成件数", cycDet.Text.Contains("60s均值:") && cycDet.Text.Contains("累计完成: 10件"));

        form.Close();

        Console.WriteLine();
        Console.WriteLine(_failures == 0 ? "RUNBAR PROBE PASSED" : $"RUNBAR PROBE FAILED ({_failures})");
        return _failures == 0 ? 0 : 1;
    }

    private static T Get<T>(object target, string field) =>
        (T)(target.GetType().GetField(field, BindingFlags.NonPublic | BindingFlags.Instance)?.GetValue(target)
            ?? throw new InvalidOperationException($"field {field} not found"));

    /// <summary>读指定机器人卡片的当前状态文字（卡片自绘，文字存在私有字段里）。</summary>
    private static string CardStatusText(RobotCardList cards, int robotId)
    {
        var card = cards.CardOf(robotId);
        return card is null
            ? "<无卡片>"
            : (string)(card.GetType()
                .GetField("_statusText", BindingFlags.NonPublic | BindingFlags.Instance)?
                .GetValue(card) ?? string.Empty);
    }

    private static Button? FindButton(Control root, string text)
    {
        foreach (Control c in root.Controls)
        {
            if (c is Button b && b.Text == text)
            {
                return b;
            }

            var found = FindButton(c, text);
            if (found is not null)
            {
                return found;
            }
        }

        return null;
    }

    private static void WaitUntil(Func<bool> condition, int timeoutMs)
    {
        var start = Environment.TickCount64;
        while (!condition() && Environment.TickCount64 - start < timeoutMs)
        {
            Application.DoEvents();
            Thread.Sleep(10);
        }
    }

    private static void Check(string name, bool ok)
    {
        Console.WriteLine($"  [{(ok ? "PASS" : "FAIL")}] {name}");
        if (!ok)
        {
            _failures++;
        }
    }
}
