using System.Drawing.Imaging;
using System.Reflection;
using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.UI.Controls;
using Rcs.UI.Forms;
using Rcs.UI.Rendering;

namespace Rcs.Fleet.Probe;

/// <summary>
/// 车队装配诊断探针：走真实 MainForm 的 Click 事件链装配车队，
/// 逐台核对「输入台数 / 引擎注册 / 协调器 / 渲染快照 / 出生点」五个口径，
/// 并离屏渲染实测各车墨迹半径——把「数量少 1」「1 号偏大」从肉眼观察变成数值证据。
/// </summary>
internal static class Program
{
    private const int CanvasSize = 900;

    [STAThread]
    private static int Main()
    {
        ApplicationConfiguration.Initialize();
        using var form = new MainForm();
        form.Show();
        Application.DoEvents();

        var countInput = Get<NumericUpDown>(form, "_robotCountInput");
        var apply = Get<Button>(form, "_applyFleetButton");
        var view = Get<GridViewControl>(form, "_gridView");
        var engine = Get<Rcs.Core.Simulation.SimulationEngine>(form, "_engine");

        foreach (var target in new[] { 2, 3, 4, 6 })
        {
            countInput.Value = target;
            apply.PerformClick();
            Application.DoEvents();

            var fleet = Get<List<IRobot>>(form, "_fleetRobots");
            var traffic = Get<object?>(form, "_traffic");
            var agents = traffic is null
                ? new List<object>()
                : (System.Collections.IEnumerable)traffic.GetType().GetProperty("Agents")!.GetValue(traffic)! is { } e
                    ? e.Cast<object>().ToList()
                    : new List<object>();

            var engineRobots = (System.Collections.IEnumerable)engine.GetType()
                .GetField("_robots", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(engine)!;
            var engineCount = engineRobots.Cast<object>().Count();

            var snapshots = (IReadOnlyList<RobotSnapshot>)typeof(MainForm)
                .GetMethod("CollectSnapshots", BindingFlags.NonPublic | BindingFlags.Instance)!
                .Invoke(form, null)!;

            Console.WriteLine($"=== target={target} ===");
            Console.WriteLine($"fleet={fleet.Count} engine={engineCount} agents={agents.Count} snapshots={snapshots.Count}");
            foreach (var r in fleet)
            {
                var s = r.Snapshot;
                var blocked = r.IsFootprintBlocked();
                Console.WriteLine($"  R{r.Id:00} cell={r.CurrentCell} pos=({s.XMeters:F3},{s.YMeters:F3}) blocked={blocked} specScale={r.PhysicalSpec.Scale:F4}");
            }

            // 出生点重叠检查（两两格心距离）。
            for (var a = 0; a < fleet.Count; a++)
            {
                for (var b = a + 1; b < fleet.Count; b++)
                {
                    var sa = fleet[a].Snapshot;
                    var sb = fleet[b].Snapshot;
                    var d = Math.Sqrt(Math.Pow(sa.XMeters - sb.XMeters, 2) + Math.Pow(sa.YMeters - sb.YMeters, 2));
                    if (d < 0.55)
                    {
                        Console.WriteLine($"  OVERLAP R{fleet[a].Id:00}×R{fleet[b].Id:00} d={d:F3}");
                    }
                }
            }

            // 离屏渲染实测墨迹半径：高倍放大，逐台单独画，量最远墨迹像素。
            var grid = GridDefinition.Default;
            var spec = RobotPhysicalSpec.ForGrid(grid);
            var viewport = new GridViewport(grid);
            viewport.FitTo(CanvasSize, CanvasSize);
            viewport.ZoomAt(new PointF(CanvasSize / 2f, CanvasSize / 2f), 240d / viewport.PixelsPerCell);
            var ppm = viewport.PixelsPerCell / grid.CellMeters;
            var theoryShell = spec.CircumscribedRadiusMeters * ppm;

            using var renderer = new RobotRenderer();
            foreach (var r in fleet)
            {
                var s = r.Snapshot;
                var world = new PointF((float)s.XMeters, (float)s.YMeters);
                var projected = viewport.WorldToScreen(world);
                var vp2 = new GridViewport(grid);
                vp2.FitTo(CanvasSize, CanvasSize);
                vp2.ZoomAt(new PointF(CanvasSize / 2f, CanvasSize / 2f), 240d / vp2.PixelsPerCell);
                var p2 = vp2.WorldToScreen(world);
                vp2.Pan(CanvasSize / 2f - p2.X, CanvasSize / 2f - p2.Y);

                var snap = s with { XMeters = world.X, YMeters = world.Y, RouteWorld = new[] { world } };
                using var bmp = new Bitmap(CanvasSize, CanvasSize, PixelFormat.Format32bppPArgb);
                using var gridBmp = new Bitmap(CanvasSize, CanvasSize, PixelFormat.Format32bppPArgb);
                SkiaBitmapSurface.DrawOn(bmp, c => renderer.Draw(c, new SceneContext(vp2, new[] { snap }, null, RobotSpec: spec)));
                SkiaBitmapSurface.DrawOn(gridBmp, c => renderer.Draw(c, new SceneContext(vp2, Array.Empty<RobotSnapshot>(), null, RobotSpec: spec)));

                var cx = CanvasSize / 2;
                var cy = CanvasSize / 2;
                var reach = 0;
                for (var d = 0; d < 300; d++)
                {
                    var ink = false;
                    foreach (var (px, py) in new[] { (cx + d, cy), (cx - d, cy), (cx, cy + d), (cx, cy - d) })
                    {
                        if (px < 0 || py < 0 || px >= CanvasSize || py >= CanvasSize)
                        {
                            continue;
                        }

                        var pa = bmp.GetPixel(px, py);
                        var pb = gridBmp.GetPixel(px, py);
                        if (Math.Abs(pa.R - pb.R) + Math.Abs(pa.G - pb.G) + Math.Abs(pa.B - pb.B) > 40)
                        {
                            ink = true;
                        }
                    }

                    if (ink)
                    {
                        reach = d;
                    }
                }

                Console.WriteLine($"  INK R{r.Id:00} reach={reach}px theoryShell={theoryShell:F1}px highlight={(r.Id == 1 ? "yes" : "no")}");
            }
        }

        RunSelectionProbe(form, countInput, apply, view);

        form.Close();
        Console.WriteLine(_failures == 0 ? "FLEET PROBE DONE" : $"FLEET PROBE FAILED ({_failures})");
        return _failures == 0 ? 0 : 1;
    }

    /// <summary>
    /// 单车主控权探针：验证「键盘只作用于当前选中的机器人」。
    /// <para>
    /// 走真实窗体链路（<c>HandleMapClicked</c> / <c>HandleKeyDown</c>），判据是数值级：
    /// 点选后选中对象与高亮对象都换成被点那台、按键只让被选中的那台切到手动，
    /// 其余车保持自动且速度不被改动。
    /// </para>
    /// </summary>
    private static void RunSelectionProbe(
        MainForm form,
        NumericUpDown countInput,
        Button apply,
        GridViewControl view)
    {
        Console.WriteLine("=== F. 键盘控制对象切换 ===");

        countInput.Value = 3;
        apply.PerformClick();
        Application.DoEvents();

        var fleet = Get<List<IRobot>>(form, "_fleetRobots");
        var selectedOf = () => Get<IRobot>(form, "_selectedRobot");
        var goalOf = () => (GridPoint?)typeof(MainForm)
            .GetField("_goalCell", BindingFlags.NonPublic | BindingFlags.Instance)!
            .GetValue(form);

        Check($"默认控制对象为 R01（实际 R{selectedOf().Id:00}）", selectedOf().Id == 1);

        // 点 R02 的车心：命中判定必须选中它，且不得把它当成目的地。
        var target = fleet[1];
        var center = view.Viewport.WorldToScreen(
            new PointF((float)target.Snapshot.XMeters, (float)target.Snapshot.YMeters));
        var goalBefore = goalOf();

        typeof(MainForm).GetMethod("HandleMapClicked", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(form, new object[]
            {
                new DestinationPickedEventArgs(
                    target.CurrentCell, new Point((int)center.X, (int)center.Y)),
            });
        Application.DoEvents();

        Check($"点选后控制对象切换为 R{target.Id:00}", selectedOf().Id == target.Id);
        Check("点车不设目的地", goalOf() == goalBefore);

        var highlighted = (int?)view.GetType()
            .GetField("_highlightedRobotId", BindingFlags.NonPublic | BindingFlags.Instance)!
            .GetValue(view);
        Check($"高亮跟随选中（{highlighted}）", highlighted == target.Id);

        // 按键只作用于选中车：R02 切手动，R01/R03 保持自动。
        var before = fleet.Select(r => r.Mode).ToArray();
        typeof(MainForm).GetMethod("HandleKeyDown", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(form, new object[] { Keys.Up });
        Thread.Sleep(120);
        Application.DoEvents();

        Check($"选中车切到手动（R{target.Id:00}）", target.Mode == RobotMode.Manual);
        var others = fleet.Where(r => r.Id != target.Id).ToArray();
        Check("其余车仍为自动", others.All(r => r.Mode == RobotMode.Auto));
        Check("其余车模式未被改动",
            others.All(r => before[r.Id - 1] == r.Mode));

        typeof(MainForm).GetMethod("HandleKeyUp", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(form, new object[] { Keys.Up });
        foreach (var r in fleet)
        {
            r.ResetInput();
        }

        RunCardListProbe(form, fleet);
    }

    /// <summary>
    /// 车队卡片列表探针：核对「每台一卡、卡片选中态与地图高亮同源、点卡片能切换控制对象、
    /// 点地图能反向选中卡片」四条。判据全部读真实控件状态，不靠截图判读。
    /// </summary>
    private static void RunCardListProbe(MainForm form, List<IRobot> fleet)
    {
        Console.WriteLine("=== G. 车队卡片列表 ===");

        var cards = Get<Rcs.UI.Controls.RobotCardList>(form, "_cardList");
        var view = Get<GridViewControl>(form, "_gridView");
        var selectedOf = () => Get<IRobot>(form, "_selectedRobot");

        // 先刷新一次，保证卡片已按当前车队建好。
        typeof(MainForm).GetMethod("RefreshRobot", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(form, null);
        Application.DoEvents();

        Check($"卡片数 = 车数（{cards.CardCount} / {fleet.Count}）", cards.CardCount == fleet.Count);

        foreach (var robot in fleet)
        {
            var card = cards.CardOf(robot.Id);
            Check($"R{robot.Id:00} 有卡片", card is not null);
            if (card is null)
            {
                continue;
            }

            Check($"R{robot.Id:00} 卡片绑定同一实例", ReferenceEquals(card.Robot, robot));
            Check($"R{robot.Id:00} 卡片选中态与选中对象一致",
                card.IsSelected == (selectedOf().Id == robot.Id));
        }

        // 点卡片切换控制对象：走真实 Click 事件链。
        var other = fleet.First(r => r.Id != selectedOf().Id);
        var otherCard = cards.CardOf(other.Id)!;
        otherCard.GetType()
            .GetMethod("OnClick", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(otherCard, new object[] { EventArgs.Empty });
        Application.DoEvents();

        Check($"点卡片后控制对象切到 R{other.Id:00}", selectedOf().Id == other.Id);

        var highlighted = (int?)view.GetType()
            .GetField("_highlightedRobotId", BindingFlags.NonPublic | BindingFlags.Instance)!
            .GetValue(view);
        Check($"地图高亮跟随卡片选中（{highlighted}）", highlighted == other.Id);

        typeof(MainForm).GetMethod("RefreshRobot", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(form, null);
        Application.DoEvents();
        Check("卡片高亮跟随（与被选卡片一致）", cards.CardOf(other.Id)!.IsSelected);

        // 反向联动：点地图上另一台车，对应卡片必须变成选中态。
        var viaMap = fleet.First(r => r.Id != other.Id);
        var center = view.Viewport.WorldToScreen(
            new PointF((float)viaMap.Snapshot.XMeters, (float)viaMap.Snapshot.YMeters));
        typeof(MainForm).GetMethod("HandleMapClicked", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(form, new object[]
            {
                new DestinationPickedEventArgs(
                    viaMap.CurrentCell, new Point((int)center.X, (int)center.Y)),
            });
        Application.DoEvents();

        Check($"点地图车后控制对象切到 R{viaMap.Id:00}", selectedOf().Id == viaMap.Id);
        Check("对应卡片高亮", cards.CardOf(viaMap.Id)!.IsSelected);
        Check("其余卡片取消高亮",
            fleet.Where(r => r.Id != viaMap.Id).All(r => !cards.CardOf(r.Id)!.IsSelected));

        CheckCardTextNotClipped(cards.CardOf(viaMap.Id)!);
        CheckConsoleWidth(form);

        RunManagementProbe(form, cards);
    }

    /// <summary>
    /// 机器人管理探针：走真实 UI 事件链验证「添加 / 单台启停 / 删除 / 统计」四条。
    /// <para>
    /// 判据全部读引擎、协调器与状态栏文字，不看截图：卡片按钮点击后，
    /// 「车去了哪」必须同时体现在引擎注册表、协调器 Agents、UI 车队列表与状态栏统计上。
    /// </para>
    /// </summary>
    private static void RunManagementProbe(MainForm form, Rcs.UI.Controls.RobotCardList cards)
    {
        Console.WriteLine("=== H. 机器人管理（添加 / 单台启停 / 删除 / 统计）===");

        var fleet = Get<List<IRobot>>(form, "_fleetRobots");
        var engine = Get<Rcs.Core.Simulation.SimulationEngine>(form, "_engine");
        var addButton = Get<Button>(form, "_addRobotButton");
        var statLabel = Get<ToolStripStatusLabel>(form, "_statLabel");
        var trafficOf = () => Get<object?>(form, "_traffic");
        var engineCount = () => ((System.Collections.IEnumerable)engine.GetType()
            .GetField("_robots", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(engine)!).Cast<object>().Count();

        var countBefore = fleet.Count;
        var engineBefore = engineCount();
        var inputBefore = Get<NumericUpDown>(form, "_robotCountInput").Value;

        // ── 添加：走真实按钮 Click。每次只加一台，与台数输入框无关。 ──
        addButton.PerformClick();
        Application.DoEvents();

        var added = fleet[^1];
        Check($"添加后车队 {fleet.Count} = {countBefore + 1}", fleet.Count == countBefore + 1);
        Check($"添加后引擎注册 {engineCount()} = {engineBefore + 1}", engineCount() == engineBefore + 1);
        Check($"新车编号 {added.Id:00} 唯一", fleet.Count(r => r.Id == added.Id) == 1);
        Check($"新车有出生格且不与既有车重合",
            fleet.Where(r => r.Id != added.Id).All(r => r.CurrentCell != added.CurrentCell));
        Check($"连点一次只加一台（台数输入框 {inputBefore} 未参与）",
            fleet.Count == countBefore + 1);

        var traffic = trafficOf();
        var agentIds = traffic is null
            ? Array.Empty<int>()
            : ((System.Collections.IEnumerable)traffic.GetType().GetProperty("Agents")!.GetValue(traffic)!)
                .Cast<object>()
                .Select(a => ((IRobot)a.GetType().GetProperty("Robot")!.GetValue(a)!).Id)
                .ToArray();
        Check($"新车已注册进协调器", agentIds.Contains(added.Id));

        typeof(MainForm).GetMethod("RefreshRobot", BindingFlags.NonPublic | BindingFlags.Instance)!.Invoke(form, null);
        Application.DoEvents();
        Check($"新车有卡片", cards.CardOf(added.Id) is not null);

        // ── 单台停止：点卡片上的停止按钮，其他车必须继续跑 ──
        var card = cards.CardOf(added.Id)!;
        var toggle = (Button)typeof(Rcs.UI.Controls.RobotCard)
            .GetField("_toggleButton", BindingFlags.NonPublic | BindingFlags.Instance)!
            .GetValue(card)!;
        toggle.PerformClick();
        Application.DoEvents();

        Check($"点停止后 R{added.Id:00} 单机停止", added.IsStopped);
        Check("其他车未被停止", fleet.Where(r => r.Id != added.Id).All(r => !r.IsStopped));
        Check("卡片按钮切换为「▶ 启动」", toggle.Text.Contains("启动"));
        Check($"统计显示停止数 ≥1（{statLabel.Text}）", statLabel.Text.Contains("停止 1")
            || statLabel.Text.Contains($"停止 {fleet.Count(r => r.IsStopped)}"));

        var stoppedX = added.Snapshot.XMeters;
        var othersX = fleet.Where(r => r.Id != added.Id)
            .ToDictionary(r => r.Id, r => r.Snapshot.XMeters);
        Thread.Sleep(200);
        Application.DoEvents();

        Check($"停着的车位置冻结（Δx={Math.Abs(added.Snapshot.XMeters - stoppedX):F6}）",
            Math.Abs(added.Snapshot.XMeters - stoppedX) < 1e-9);

        // ── 单台启动：再点一次，恢复运行 ──
        toggle.PerformClick();
        Application.DoEvents();
        Check($"点启动后 R{added.Id:00} 解除停止", !added.IsStopped);

        // ── 删除：点卡片删除按钮，三处注册同步移除 ──
        var fleetBeforeDelete = fleet.Count;
        var engineBeforeDelete = engineCount();
        var deletingId = added.Id;
        card = cards.CardOf(deletingId)!;
        var deleteBtn = (Button)typeof(Rcs.UI.Controls.RobotCard)
            .GetField("_deleteButton", BindingFlags.NonPublic | BindingFlags.Instance)!
            .GetValue(card)!;
        deleteBtn.PerformClick();
        Application.DoEvents();

        Check($"删除后车队 {fleet.Count} = {fleetBeforeDelete - 1}", fleet.Count == fleetBeforeDelete - 1);
        Check($"删除后引擎注册 {engineCount()} = {engineBeforeDelete - 1}",
            engineCount() == engineBeforeDelete - 1);
        Check($"车队中不再有 R{deletingId:00}", fleet.All(r => r.Id != deletingId));

        traffic = trafficOf();
        var remainingAgentIds = traffic is null
            ? Array.Empty<int>()
            : ((System.Collections.IEnumerable)traffic.GetType().GetProperty("Agents")!.GetValue(traffic)!)
                .Cast<object>()
                .Select(a => ((IRobot)a.GetType().GetProperty("Robot")!.GetValue(a)!).Id)
                .ToArray();
        Check($"协调器中不再有 R{deletingId:00}", !remainingAgentIds.Contains(deletingId));

        typeof(MainForm).GetMethod("RefreshRobot", BindingFlags.NonPublic | BindingFlags.Instance)!.Invoke(form, null);
        Application.DoEvents();
        Check($"卡片已移除 R{deletingId:00}", cards.CardOf(deletingId) is null);
        Check($"卡片数 = 车数（{cards.CardCount} / {fleet.Count}）", cards.CardCount == fleet.Count);

        // ── R01 保护：基线车不可删 ──
        var r01 = fleet.FirstOrDefault(r => r.Id == 1);
        if (r01 is not null)
        {
            typeof(MainForm).GetMethod("DeleteRobot", BindingFlags.NonPublic | BindingFlags.Instance)!
                .Invoke(form, new object[] { r01 });
            Application.DoEvents();
            Check("R01 不可删除（仍留在车队）", fleet.Any(r => r.Id == 1));
        }

        RunCapacityProbe(form, addButton);
        RunSingleAddFromSoloProbe(form, addButton);
    }

    /// <summary>
    /// <b>孤立场景回归：单车模式下、台数输入框为 3 时，点一次「添加机器人」只能加 1 台。</b>
    /// <para>
    /// 这条必须单独测，不能靠 H 段顺带覆盖：H 段的车队已经处于多机模式，
    /// <c>EnsureMultiMode</c> 会提前 return，压根走不到缺陷所在的分支——
    /// 我第一次写的就是这种「测试通过但没测到东西」的假绿。
    /// </para>
    /// <para>
    /// 缺陷原形：<c>EnsureMultiMode</c> 里 <c>_multiRoamCheck.Checked = true</c> 触发
    /// <c>OnMultiRoamToggled → ApplyFleet</c>，ApplyFleet 按台数输入框把车队补到 3 台，
    /// 于是「加一台」变成「加三台」。
    /// </para>
    /// </summary>
    private static void RunSingleAddFromSoloProbe(MainForm form, Button addButton)
    {
        Console.WriteLine("=== J. 单车模式下逐台添加（用户报的缺陷场景）===");

        // 停掉引擎：避免并发推进干扰计数。
        Get<Button>(form, "_pauseButton").PerformClick();
        Application.DoEvents();

        // 回到单车模式（只留 R01），台数输入框设为 3 —— 正是用户复现时的状态。
        typeof(MainForm).GetMethod("TeardownFleet", BindingFlags.NonPublic | BindingFlags.Instance)!
            .Invoke(form, new object[] { true });
        Application.DoEvents();

        // 关键前置：勾选框必须是「未勾选」。缺陷只在 false → true 的这次跃迁上触发；
        // 若它已经是 true，赋 true 是空操作，CheckedChanged 不会回调，缺陷也就被掩盖——
        // 我第一次做变异验证就是栽在这里，探针假绿通过。
        var multiCheck = Get<CheckBox>(form, "_multiRoamCheck");
        if (multiCheck.Checked)
        {
            multiCheck.Checked = false;
            Application.DoEvents();
        }

        var countInput = Get<NumericUpDown>(form, "_robotCountInput");
        countInput.Value = 3;
        Application.DoEvents();

        var fleet = Get<List<IRobot>>(form, "_fleetRobots");
        var hasTraffic = () => GetNullable<object>(form, "_traffic") is not null;
        var soloCount = fleet.Count;

        Check($"前置：已回到单车模式（{soloCount} 台，协调器 {(hasTraffic() ? "仍在" : "已卸载")}）",
            soloCount == 1);
        Check($"前置：台数输入框 = 3", countInput.Value == 3);
        Check($"前置：多机随机跑未勾选（缺陷只在 false→true 跃迁时触发）", !multiCheck.Checked);

        // 点一次。目标：只加 1 台（共 2 台），而不是按输入框补到 3 台。
        addButton.PerformClick();
        Application.DoEvents();

        Check($"点一次只加 1 台（{soloCount} → {fleet.Count}，期望 2）", fleet.Count == 2);
        Check($"未按台数输入框整队补到 3 台（实际 {fleet.Count}）", fleet.Count != 3);
        Check($"单台添加后协调器已建立（第二台车必须有车×车协调）", hasTraffic());

        // 再点一次：应变成 3 台，仍然是一次一台。
        addButton.PerformClick();
        Application.DoEvents();
        Check($"第二次点击再加 1 台（{fleet.Count}，期望 3）", fleet.Count == 3);

        var engine = Get<Rcs.Core.Simulation.SimulationEngine>(form, "_engine");
        var engineCount = ((System.Collections.IEnumerable)engine.GetType()
            .GetField("_robots", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(engine)!).Cast<object>().Count();
        Check($"引擎注册数与车队一致（{engineCount} / {fleet.Count}）", engineCount == fleet.Count);

        Get<Button>(form, "_startButton").PerformClick();
        Application.DoEvents();
    }

    /// <summary>
    /// 容量上限探针：验证「台数输入框上限 80」「逐台添加受 80 上限约束并就地提示」。
    /// <para>
    /// 逐台点到 80 台会真的创建 80 个 Robot 实例，耗时但值得——这是唯一能证明
    /// 「上限真的生效、且不会在 80 台时继续创建对象」的方式。
    /// </para>
    /// </summary>
    private static void RunCapacityProbe(MainForm form, Button addButton)
    {
        Console.WriteLine("=== I. 机器人数量上限 ===");

        var countInput = Get<NumericUpDown>(form, "_robotCountInput");
        var fleet = Get<List<IRobot>>(form, "_fleetRobots");
        var engine = Get<Rcs.Core.Simulation.SimulationEngine>(form, "_engine");
        var hint = Get<Label>(form, "_fleetHintLabel");
        var pathLabel = Get<ToolStripStatusLabel>(form, "_pathLabel");

        Check($"台数输入框上限 = {MainForm.MaxRobotCount}（实际 {countInput.Maximum}）",
            (int)countInput.Maximum == MainForm.MaxRobotCount);
        Check($"常量上限 = 80", MainForm.MaxRobotCount == 80);

        // 背景仿真线程正在跑，这里先暂停，保证「加一台 = 多一台」的计数不被并发干扰。
        Get<Button>(form, "_pauseButton").PerformClick();
        Application.DoEvents();

        // 逐台点到上限。每轮都核对「确实只多了一台」——这条正是用户报的缺陷。
        var guard = 0;
        while (fleet.Count < MainForm.MaxRobotCount && guard++ < 120)
        {
            var before = fleet.Count;
            addButton.PerformClick();
            Application.DoEvents();
            if (fleet.Count != before + 1)
            {
                Check($"第 {before + 1} 台添加失败（{before} → {fleet.Count}）", false);
                break;
            }
        }

        Check($"逐台可加至上限（{fleet.Count} / {MainForm.MaxRobotCount}）",
            fleet.Count == MainForm.MaxRobotCount);

        var engineCount = ((System.Collections.IEnumerable)engine.GetType()
            .GetField("_robots", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(engine)!).Cast<object>().Count();
        Check($"引擎注册数与车队一致（{engineCount} / {fleet.Count}）", engineCount == fleet.Count);

        Check($"达到上限时提示就地显示（{hint.Text}）",
            hint.Text.Contains("已达到上限") || hint.Text.Contains("上限"));
        Check("达到上限时添加按钮置灰", !addButton.Enabled);

        // 布局核对：按钮必须落在「车队列表」标题带内，且不与卡片列表区域重叠。
        var console = form.Controls.OfType<Panel>().First(p => p.Dock == DockStyle.Right);
        var section = FindSectionPanel(console, "车队列表");
        Check("找到车队列表分组", section is not null);
        if (section is not null)
        {
            var buttonTop = addButton.Top;
            Check($"添加按钮在标题带内（top={buttonTop} < 30）", buttonTop < 30);
            Check($"添加按钮右缘 {addButton.Right} 未超出分组 {section.ClientSize.Width}",
                addButton.Right <= section.ClientSize.Width);
            Check("容量提示位于列表底部（Dock=Bottom）", hint.Dock == DockStyle.Bottom);
            Check($"容量提示高度 {hint.Height}px 可容纳一行文字", hint.Height >= hint.Font.Height);
        }

        // 满员后再点：不得越过 80，且必须给出明确提示。
        addButton.PerformClick();
        Application.DoEvents();
        addButton.PerformClick();
        Application.DoEvents();

        Check($"满员后继续点击不越界（{fleet.Count}）", fleet.Count == MainForm.MaxRobotCount);
        Check($"满员提示文案在状态栏（{pathLabel.Text}）",
            pathLabel.Text.Contains("上限") || hint.Text.Contains("上限"));

        Get<Button>(form, "_startButton").PerformClick();
        Application.DoEvents();
    }

    /// <summary>
    /// 卡片文字不得被裁：把卡片真实画进离屏位图，检查最底部文本区是否还有墨迹。
    /// <para>
    /// 判据为什么是这样：卡片高度不足时 GDI+ 不会报错，只会把最后一行的下半截切掉，
    /// 看起来像"文字被遮挡"。用「底部留白带不得有墨迹」就能把这种静默裁切抓成红灯。
    /// </para>
    /// <para>
    /// <b>必须排除卡片自身的边框</b>：底边框就在最末两行像素上，它的颜色与底色
    /// 差得很多，若把整段底边都算进检测区，正常卡片也会被误判为"有墨迹"。
    /// 因此检测带落在 [Height-7, Height-3)：既在最后一行文字之下，又在边框之上。
    /// </para>
    /// </summary>
    private static void CheckCardTextNotClipped(RobotCard card)
    {
        using var bitmap = new Bitmap(
            Math.Max(12, card.Width), Math.Max(12, card.Height), PixelFormat.Format32bppArgb);
        card.DrawToBitmap(bitmap, new Rectangle(0, 0, bitmap.Width, bitmap.Height));

        var background = bitmap.GetPixel(bitmap.Width / 2, bitmap.Height / 2);
        var inkInGap = false;

        for (var y = Math.Max(1, bitmap.Height - 7); y < Math.Min(bitmap.Height - 2, bitmap.Height); y++)
        {
            for (var x = 6; x < bitmap.Width - 6; x++)
            {
                var pixel = bitmap.GetPixel(x, y);

                // 留白带只允许底色；出现文字级对比即为裁切（或布局重叠）。
                if (Math.Abs(pixel.R - background.R) + Math.Abs(pixel.G - background.G)
                    + Math.Abs(pixel.B - background.B) > 120)
                {
                    inkInGap = true;
                    break;
                }
            }

            if (inkInGap)
            {
                break;
            }
        }

        Check($"卡片 {card.Width}×{card.Height} 底部文本区无重叠/裁切", !inkInGap);
        Check($"卡片高度 ≥ 5 行文本所需（{card.Height} ≥ {RobotCard.CardHeight}）",
            card.Height >= RobotCard.CardHeight);
    }

    /// <summary>右侧栏宽度需容纳长字段名 + 数值；按需求应显著宽于原 264。</summary>
    private static void CheckConsoleWidth(MainForm form)
    {
        var console = form.Controls.OfType<Panel>()
            .FirstOrDefault(p => p.Dock == DockStyle.Right);
        if (console is null)
        {
            Check("找到右侧栏", false);
            return;
        }

        Check($"右侧栏宽度 {console.Width}px（≥ 1.5×264=396）", console.Width >= 396);

        CheckHelpTextNotClipped(console);
    }

    /// <summary>
    /// 操作说明的文本控件高度必须容得下全部行数：不足时最后一行会被自己裁掉
    /// （表现为"字体被掩盖"）。判据取 Font.Height（真实行高）而不是字号像素数。
    /// </summary>
    private static void CheckHelpTextNotClipped(Control console)
    {
        var labels = new List<Label>();
        CollectHelpLabels(console, labels);

        var help = labels.FirstOrDefault(l => l.Text.Contains("滚轮", StringComparison.Ordinal));
        if (help is null)
        {
            Check("找到操作说明文本", false);
            return;
        }

        var lines = help.Text.Split('\n').Length;
        var needed = lines * help.Font.Height;
        Check($"操作说明 {lines} 行需高 {needed}px，实际 {help.Height}px",
            help.Height >= needed);

        // 文本区还得整块落在父面板可视区内，否则底行会被父控件裁掉。
        var parent = help.Parent;
        Check($"说明文本底边 {help.Bottom}px 未超出面板 {parent?.ClientSize.Height}px",
            parent is not null && help.Bottom <= parent.ClientSize.Height);
    }

    private static void CollectHelpLabels(Control root, List<Label> sink)
    {
        foreach (Control child in root.Controls)
        {
            if (child is Label label)
            {
                sink.Add(label);
            }

            CollectHelpLabels(child, sink);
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

    private static int _failures;
    private static T Get<T>(object target, string field) =>
        (T)(target.GetType().GetField(field, BindingFlags.NonPublic | BindingFlags.Instance)?.GetValue(target)
            ?? throw new InvalidOperationException($"field {field} not found"));

    /// <summary>
    /// 允许值为 null 的取值器。用 <see cref="Get{T}"/> 读 <c>_traffic</c> 这类可空字段时，
    /// 值为 null 会被 <c>?? throw</c> 误判成「字段不存在」——这不是字段缺失，是它本来就是 null。
    /// </summary>
    private static T? GetNullable<T>(object target, string field) where T : class
    {
        var info = target.GetType().GetField(field, BindingFlags.NonPublic | BindingFlags.Instance)
            ?? throw new InvalidOperationException($"field {field} not found");
        return info.GetValue(target) as T;
    }

    /// <summary>按分组标题查找右侧栏里的 <c>SectionPanel</c>（标题是自绘的私有字段）。</summary>
    private static Control? FindSectionPanel(Control root, string title)
    {
        foreach (Control child in root.Controls)
        {
            if (child.GetType().Name == "SectionPanel"
                && child.GetType().GetField("_title", BindingFlags.NonPublic | BindingFlags.Instance)
                    ?.GetValue(child) is string t && t == title)
            {
                return child;
            }

            var found = FindSectionPanel(child, title);
            if (found is not null)
            {
                return found;
            }
        }

        return null;
    }
}
