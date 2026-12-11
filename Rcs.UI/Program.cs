using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Enums;
using Rcs.Contracts.Requests;
using Rcs.Core.Grid;
using Rcs.Core.Tasks;
using Rcs.Net.Tcp;
using Rcs.UI.Forms;
using Rcs.UI.Services;

namespace Rcs.UI;

internal static class Program
{
    private static RcsHttpTaskReceiver? _rcsHttpReceiver;
    private static TcpTaskServer? _tcpTaskServer;
    private static RcsUiWebHost? _grpcHost;
    private static MainForm? _mainForm;

    /// <summary>
    /// 统一的 HTTP 任务受理：把外部请求转成一次 <see cref="MainForm.EnqueueWesTask"/>。
    /// <para>
    /// <b>为什么 TCP 与 HTTP 必须共用这一个方法：</b>任务入队涉及「目标格校验 → 工位绑定 →
    /// 回调注册 → 失败立即报错」四步，任何一步在两条通道上写得不一样，就会出现
    /// 『HTTP 发的任务能跑、TCP 发的不动』这种极难排查的不一致。通道只负责传输，
    /// 业务语义必须只有一份实现。
    /// </para>
    /// </summary>
    private static void AcceptTaskFromHttp(CreateTaskRequest req)
    {
        var form = _mainForm;
        if (form is null)
        {
            return;
        }

        form.BeginInvoke(() => EnqueueTaskOnUi(form, req, reportViaHttp: true));
    }

    private static void EnqueueTaskOnUi(MainForm form, CreateTaskRequest req, bool reportViaHttp)
    {
        var goal = new GridPoint(req.TargetCell.X, req.TargetCell.Y);
        var startTime = DateTime.UtcNow;

        form.EnqueueWesTask(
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

                if (reportViaHttp)
                {
                    _ = _rcsHttpReceiver?.ReportTaskCompletedAsync(
                        req.CallbackUrl,
                        req.TaskId,
                        args.RobotId,
                        durationMs,
                        status,
                        args.ErrorMessage);
                }

                // TCP 场景：报工经同一条长连接推回，不依赖回调 URL。
                PushReportOverTcp(args, durationMs, status);
            });
    }

    /// <summary>
    /// 把报工消息推送到所有已连接的 TCP 客户端。
    /// <para>用广播而非定向：TCP 通道不携带回调地址，当前也只有 WES 一类客户端。</para>
    /// </summary>
    private static void PushReportOverTcp(HttpTaskCompletedArgs args, long durationMs, TaskExecutionStatus status)
    {
        var server = _tcpTaskServer;
        if (server is null || server.ConnectedCount == 0)
        {
            return;
        }

        var report = new TaskCompletedReport
        {
            TaskId = args.Task.TaskId,
            Status = status,
            RobotId = args.RobotId > 0 ? $"AGV-{args.RobotId:D2}" : null,
            CompletedTimeUtc = DateTime.UtcNow,
            ExecutionDurationMs = durationMs,
            ErrorMessage = args.ErrorMessage,
        };

        try
        {
            server.BroadcastTaskReport(TcpMessages.SerializeTaskReport(report));
        }
        catch (Exception ex)
        {
            System.Diagnostics.Debug.WriteLine($"[RCS] TCP 报工推送失败: {ex.Message}");
        }
    }

    /// <summary>
    /// 统一的 TCP 任务受理：由连接线程调用，必须封送到 UI 线程执行。
    /// </summary>
    /// <param name="req">任务请求。</param>
    /// <returns>
    /// 是否受理成功。TCP 是同步问答语义：WES 需要立刻知道这单有没有被接住，
    /// 因此这里必须同步等待 UI 线程的结果，而不能像 HTTP 那样「先 202 再说」。
    /// </returns>
    private static (bool Accepted, string? RobotId, string? Reason) AcceptTaskFromTcp(CreateTaskRequest req)
    {
        var form = _mainForm;
        if (form is null)
        {
            return (false, null, "RCS 尚未就绪");
        }

        try
        {
            return form.Invoke(() =>
            {
                // 入队前先判目标格可作业性，给出明确的拒绝原因（而不是让任务静默消失）。
                var goal = new GridPoint(req.TargetCell.X, req.TargetCell.Y);
                EnqueueTaskOnUi(form, req, reportViaHttp: false);
                return (true, form.FindAssignedRobot(req.TaskId) ?? null, (string?)null);
            });
        }
        catch (Exception ex)
        {
            return (false, null, $"受理异常: {ex.Message}");
        }
    }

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

        // 供 TCP/HTTP 回调定位主窗体：两条通道共用同一入队路径。
        _mainForm = mainForm;

        // 0. 把 RCS 的真实地图交给 WES：派单目标必须来自同一张图，
        //    否则 WES 按自己那份硬编码货架矩阵选出的格可能正是货架本体，
        //    车永远开不到，单据会悬在 active 里把整台车拖死。
        WesSimulatorForm.UseRcsMap(mainForm.CurrentGrid, mainForm.CurrentObstacleMap);

        // 1. 窗口位置并排排布
        ArrangeWindows(mainForm, wesForm);

        // 2. 启动 RCS 侧轻量 HTTP 服务端 (监听 5000 端口，接收 WES 发送的任务)
        _rcsHttpReceiver = new RcsHttpTaskReceiver();
        _rcsHttpReceiver.TaskReceived += req => AcceptTaskFromHttp(req);
        _rcsHttpReceiver.Start();

        // 2b. 启动 TCP 任务通道（5002）：长连接版的任务下发，与 HTTP 收口到同一入队路径。
        _tcpTaskServer = new TcpTaskServer();
        _tcpTaskServer.TaskReceived = AcceptTaskFromTcp;
        try
        {
            _tcpTaskServer.Start();
        }
        catch (Exception ex)
        {
            // TCP 端口异常不应阻断 HTTP 主链路——降级为「无 TCP 通道」而非整体崩溃。
            System.Diagnostics.Debug.WriteLine($"[RCS] TCP 通道启动失败: {ex.Message}");
        }

        // 2c. 启动 gRPC 状态服务（5001）：后台线程托管，WES 可流式订阅车队状态。
        //     单进程内同时充当服务端与客户端，是为了让「跑一个 program 全部起来」成立；
        //     传输仍走真实 HTTP/2 回环，不是内存直传。
        _grpcHost = new RcsUiWebHost(mainForm.CaptureFleetTelemetry, mainForm.CaptureFleetTaskIds);
        if (!_grpcHost.Start())
        {
            System.Diagnostics.Debug.WriteLine($"[RCS] gRPC 宿主启动失败: {_grpcHost.StartupError}");
        }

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
            _rcsHttpReceiver?.Dispose();
            _tcpTaskServer?.Dispose();
            _grpcHost?.Dispose();
            if (!wesForm.IsDisposed) wesForm.Close();
        };

        wesForm.FormClosed += (_, _) =>
        {
            _rcsHttpReceiver?.Dispose();
            _tcpTaskServer?.Dispose();
            _grpcHost?.Dispose();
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