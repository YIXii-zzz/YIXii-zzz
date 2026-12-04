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
