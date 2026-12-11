using Rcs.Contracts.Enums;
using Rcs.Core.Grid;
using Rcs.Core.Tasks;
using Rcs.UI.Forms;
using Rcs.UI.Services;

namespace Rcs.UI;

internal static class Program
{
    private static RcsHttpTaskReceiver? _rcsHttpReceiver;

    /// <summary>
    ///  应用程序主入口：同时呈现 RCS 仿真地图主界面与 WES 仓储工单可视化控制台
    /// </summary>
    [STAThread]
    static void Main()
    {
        Application.SetHighDpiMode(HighDpiMode.PerMonitorV2);
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.SetDefaultFont(new Font("Microsoft YaHei UI", 10.5f));

        var mainForm = new MainForm();
        var wesForm = new WesSimulatorForm();

        // 0. 把 RCS 的真实地图交给 WES：派单目标必须来自同一张图，
        //    否则 WES 按自己那份硬编码货架矩阵选出的格可能正是货架本体，
        //    车永远开不到，单据会悬在 active 里把整台车拖死。
        WesSimulatorForm.UseRcsMap(mainForm.CurrentGrid, mainForm.CurrentObstacleMap);

        // 1. 窗口位置并排排布
        ArrangeWindows(mainForm, wesForm);

        // 2. 启动 RCS 侧轻量 HTTP 服务端 (监听 5000 端口，接收 WES 发送的任务)
        _rcsHttpReceiver = new RcsHttpTaskReceiver();
        _rcsHttpReceiver.TaskReceived += req =>
        {
            var goal = new GridPoint(req.TargetCell.X, req.TargetCell.Y);
            var startTime = DateTime.UtcNow;

            mainForm.BeginInvoke(() =>
            {
                mainForm.EnqueueWesTask(
                    req.TaskId,
                    goal,
                    req.WorkstationId,
                    TaskKind.ShelfPick,
                    req.Priority,
                    req.CallbackUrl,
                    args =>
                    {
                        long durationMs = (long)(DateTime.UtcNow - startTime).TotalMilliseconds;
                        var status = args.IsSuccess ? TaskExecutionStatus.Completed : TaskExecutionStatus.Failed;
                        _ = _rcsHttpReceiver.ReportTaskCompletedAsync(
                            req.CallbackUrl,
                            req.TaskId,
                            args.RobotId,
                            durationMs,
                            status,
                            args.ErrorMessage);
                    });
            });
        };
        _rcsHttpReceiver.Start();

        // 让 WES 能看到「这单落到哪台车」：受理响应里直接带上执行车辆，
        // 拿不到时 WES 再靠状态查询补齐。派的谁只有 RCS 知道，不能让 WES 去猜。
        _rcsHttpReceiver.ResolveAssignedRobot = taskId =>
        {
            try
            {
                return mainForm.Invoke(() => mainForm.FindAssignedRobot(taskId));
            }
            catch (InvalidOperationException)
            {
                return null;
            }
        };

        // 3. 窗体生命周期联动关闭
        mainForm.FormClosed += (_, _) =>
        {
            _rcsHttpReceiver.Dispose();
            if (!wesForm.IsDisposed) wesForm.Close();
        };

        wesForm.FormClosed += (_, _) =>
        {
            _rcsHttpReceiver.Dispose();
            if (!mainForm.IsDisposed) mainForm.Close();
        };

        wesForm.Show();
        Application.Run(mainForm);
    }

    private static void ArrangeWindows(Form mainForm, Form wesForm)
    {
        mainForm.StartPosition = FormStartPosition.Manual;
        wesForm.StartPosition = FormStartPosition.Manual;

        var screen = Screen.PrimaryScreen?.WorkingArea ?? new Rectangle(0, 0, 1920, 1080);
        int totalWidth = screen.Width;
        int totalHeight = screen.Height;

        int wesWidth = Math.Min(820, Math.Max(760, (int)(totalWidth * 0.40)));
        int mainWidth = Math.Max(1000, totalWidth - wesWidth - 30);
        int height = Math.Max(840, totalHeight - 40);

        mainForm.Location = new Point(screen.Left + 10, screen.Top + 10);
        mainForm.Size = new Size(mainWidth, height);

        wesForm.Location = new Point(mainForm.Right + 10, screen.Top + 10);
        wesForm.Size = new Size(wesWidth, height);
    }
}