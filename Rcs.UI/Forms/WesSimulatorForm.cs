using System.Net;
using System.Net.Http.Json;
using System.Text.Json;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;
using Rcs.Contracts.Requests;
using Rcs.Contracts.Responses;
using Rcs.Core.Grid;
using Rcs.Core.Tasks;
using Rcs.Net;
using Rcs.Net.Grpc;
using Rcs.Net.Tcp;
using Rcs.Net.Telemetry;

namespace Rcs.UI.Forms;

/// <summary>
/// 任务下发通道。
/// <para>
/// 两条通道的差别不是「新/旧」，而是语义不同：
/// <list type="bullet">
///   <item><b>HTTP</b>：请求-响应，一问一答，连接用完即关。适合查询与偶发下发。</item>
///   <item><b>TCP</b>：长连接，双向持续通信，可主动推送报工。适合任务流持续下发。</item>
/// </list>
/// </para>
/// </summary>
public enum TaskChannel
{
    /// <summary>HTTP 短连接。</summary>
    Http,

    /// <summary>TCP 长连接。</summary>
    Tcp,
}

/// <summary>
/// 车辆状态的数据来源。
/// </summary>
public enum TelemetrySource
{
    /// <summary>UDP 遥测广播（5Hz，无连接，最新值语义）。</summary>
    Udp,

    /// <summary>gRPC 流式订阅（4Hz，可靠有序，含结构化字段）。</summary>
    Grpc,
}

/// <summary>
/// 仿真 WES（仓储执行系统）交互式可视化面板
/// <para>
/// 知识点实践：
/// 1. HTTP 客户端 (HttpClient)：向 RCS 发送任务请求 (POST /api/v1/tasks)；
/// 2. HTTP 服务端 (HttpListener)：监听本地回调端点 (POST /api/wes/callback/task-report/) 接收 RCS 异步报工。
/// </para>
/// </summary>
public sealed class WesSimulatorForm : Form
{
    private readonly HttpClient _httpClient = new() { Timeout = TimeSpan.FromSeconds(5) };
    private readonly HttpListener _listener = new();
    private readonly System.Windows.Forms.Timer _waveTimer = new();
    private readonly Random _random = new(42);
    private int _orderSeq = 0;
    private bool _isListening = false;

    // UI 控件
    private Label _lblStatus = null!;
    private NumericUpDown _numTargetX = null!;
    private NumericUpDown _numTargetY = null!;
    private NumericUpDown _numWs = null!;
    private ComboBox _cboTaskType = null!;
    private ComboBox _cboChannel = null!;
    private NumericUpDown _numPriority = null!;
    private Button _btnSend = null!;
    private Button _btnAutoWave = null!;
    private DataGridView _gridOrders = null!;
    private DataGridView _gridFleet = null!;
    private Label _lblTelemetryState = null!;
    private ComboBox _cboTelemetrySource = null!;
    private ListBox _lstLogs = null!;

    /// <summary>UDP 遥测接收端（5Hz 车队状态，来自 RCS）。</summary>
    private readonly FleetTelemetryReceiver _telemetryReceiver = new();

    /// <summary>
    /// TCP 任务通道客户端（长连接）。
    /// <para>
    /// 与 HTTP 客户端并存：面板上可选择本次任务走哪条通道，
    /// 直观对照「短连接请求-响应」与「长连接持续推送」的差别。
    /// </para>
    /// </summary>
    private readonly TcpTaskClient _tcpClient = new();

    /// <summary>当前任务下发通道。</summary>
    private TaskChannel _channel = TaskChannel.Http;

    /// <summary>
    /// gRPC 车队状态客户端（流式订阅）。
    /// <para>
    /// 与 UDP 遥测并存，用于对照两种「服务端推、客户端收」的实现：
    /// UDP 是无连接、可丢、按帧覆盖；gRPC 是有连接、可靠、按流有序。
    /// </para>
    /// </summary>
    private readonly FleetStateClient _grpcClient = new();

    /// <summary>最近一次 gRPC 推送的快照（UI 线程读取）。</summary>
    private Grpc.Fleet.V1.FleetSnapshot? _latestGrpcSnapshot;

    /// <summary>车辆状态面板刷新定时器（UI 线程，200ms）。</summary>
    private readonly System.Windows.Forms.Timer _fleetUiTimer = new();

    private const string RcsBaseUrl = RcsEndpoints.RestBaseUrl;
    private const string CallbackPrefix = RcsEndpoints.WesCallbackListenPrefix;

    public WesSimulatorForm()
    {
        InitializeUi();
        StartCallbackServer();
        StartTelemetryReceiver();
        StartTcpClient();
        StartGrpcClient();

        _waveTimer.Interval = 800; // 优化为 800ms 高频节奏，保证仓储订单源源不断
        _waveTimer.Tick += (_, _) => SendRandomTask();
    }

    /// <summary>
    /// 启动 gRPC 流式订阅（车队状态）。
    /// </summary>
    private void StartGrpcClient()
    {
        _grpcClient.StateUpdated += snapshot =>
        {
            // 只暂存快照，由 _fleetUiTimer 统一重绘——每帧都 BeginInvoke 会打满 UI 消息队列。
            // 先发布快照再置标志位：读方以标志位为准，否则可能看到「有新数据」但读到 null。
            Volatile.Write(ref _latestGrpcSnapshot, snapshot);
            Volatile.Write(ref _hasGrpcData, 1);
        };

        _grpcClient.WatchFailed += reason =>
        {
            if (!IsHandleCreated || IsDisposed) return;
            BeginInvoke(() => Log($"[gRPC Client] {reason}"));
        };

        _grpcClient.StartWatch();
    }

    private int _hasGrpcData;

    /// <summary>
    /// 启动 TCP 长连接客户端，并把收到的受理/报工消息写进日志与看板。
    /// </summary>
    private void StartTcpClient()
    {
        _tcpClient.Connected += () =>
        {
            if (!IsHandleCreated || IsDisposed) return;
            BeginInvoke(() => Log($"[TCP Client] ✔ 已连接 RCS 任务通道 tcp://127.0.0.1:{RcsEndpoints.TcpTaskPort}"));
        };

        _tcpClient.Disconnected += reason =>
        {
            if (!IsHandleCreated || IsDisposed) return;
            BeginInvoke(() => Log($"[TCP Client] ✖ {reason}"));
        };

        _tcpClient.TaskAccepted += ack =>
        {
            if (!IsHandleCreated || IsDisposed) return;
            BeginInvoke(() => HandleTcpAccepted(ack));
        };

        _tcpClient.TaskReported += report =>
        {
            if (!IsHandleCreated || IsDisposed) return;
            BeginInvoke(() => HandleTaskCompleted(report));
        };

        _tcpClient.ServerError += msg =>
        {
            if (!IsHandleCreated || IsDisposed) return;
            BeginInvoke(() => Log($"[TCP Client] 服务端错误: {msg}"));
        };

        _tcpClient.Start();
    }

    /// <summary>处理 TCP 受理回执：更新看板状态与执行车辆。</summary>
    private void HandleTcpAccepted(TaskAcceptedMessage ack)
    {
        Log($"[TCP Client] <- 受理回执: {ack.TaskId} accepted={ack.Accepted}" +
            (ack.AssignedRobotId is null ? "" : $" robot={ack.AssignedRobotId}") +
            (ack.RejectReason is null ? "" : $" reason={ack.RejectReason}"));

        foreach (DataGridViewRow row in _gridOrders.Rows)
        {
            if (row.Cells["TaskId"].Value?.ToString() != ack.TaskId)
            {
                continue;
            }

            if (ack.Accepted)
            {
                row.Cells["Status"].Value = ack.AssignedRobotId is null ? "Pending" : "Assigned";
                if (ack.AssignedRobotId is not null)
                {
                    row.Cells["Robot"].Value = ack.AssignedRobotId;
                }
            }
            else
            {
                row.Cells["Status"].Value = "Rejected";
                row.DefaultCellStyle.BackColor = Color.FromArgb(255, 230, 230);
            }

            break;
        }
    }

    /// <summary>
    /// 启动 UDP 遥测接收。
    /// <para>
    /// <b>为什么只订阅不收发送：</b>WES 是遥测的<b>消费方</b>。让它反向发送毫无业务意义，
    /// 还会引入「谁是权威状态源」的歧义。单向流动是这套协议的基本契约。
    /// </para>
    /// </summary>
    private void StartTelemetryReceiver()
    {
        _telemetryReceiver.FrameReceived += OnTelemetryFrameReceived;

        try
        {
            _telemetryReceiver.Start();
            Log($"[UDP Client] 遥测监听已启动: udp://127.0.0.1:{_telemetryReceiver.ListenPort} (5Hz)");
        }
        catch (Exception ex)
        {
            // 端口被占用等情况不应阻断整个 WES 控制台——降级为「无遥测」而非崩溃。
            Log($"[UDP Client 告警] 遥测监听启动失败: {ex.Message}");
        }

        _fleetUiTimer.Interval = 200;
        _fleetUiTimer.Tick += (_, _) => RefreshFleetPanel();
        _fleetUiTimer.Start();
    }

    /// <summary>
    /// 收到一帧遥测（在 socket 线程上），封送回 UI 线程刷新面板。
    /// <para>这里不直接刷控件：跨线程改控件会抛异常，也会让报文密集时 UI 卡死。</para>
    /// </summary>
    private void OnTelemetryFrameReceived(IReadOnlyList<RobotTelemetry> robots)
    {
        // 面板由 _fleetUiTimer 定时整体重绘，这里只做计数，避免每帧都排队 BeginInvoke。
        Interlocked.Increment(ref _telemetryFrameCount);
    }

    private long _telemetryFrameCount;

    /// <summary>
    /// 车辆状态面板当前的数据来源。
    /// <para>
    /// 两种源都能产出同样的状态，但语义完全不同——把它们并列展示是本需求的目的：
    /// <list type="bullet">
    ///   <item><b>UDP</b>：无连接、可丢、按帧覆盖，最新值语义，带宽极省；</item>
    ///   <item><b>gRPC</b>：HTTP/2 长流、可靠有序、自带单据号等结构化字段。</item>
    /// </list>
    /// </para>
    /// </summary>
    private TelemetrySource _telemetrySource = TelemetrySource.Udp;

    /// <summary>
    /// 重绘车辆状态面板。
    /// </summary>
    private void RefreshFleetPanel()
    {
        if (_gridFleet.IsDisposed)
        {
            return;
        }

        UpdateChannelStatusLabel();

        if (_telemetrySource == TelemetrySource.Grpc)
        {
            RefreshFleetPanelFromGrpc();
        }
        else
        {
            RefreshFleetPanelFromUdp();
        }
    }

    /// <summary>刷新顶部状态标签，同时展示两条链路各自是否健康。</summary>
    private void UpdateChannelStatusLabel()
    {
        var udpOnline = _telemetryReceiver.TotalFramesReceived > 0
            && _telemetryReceiver.LastFrameAtUtc is { } last
            && DateTime.UtcNow - last <= FleetTelemetryReceiver.StaleTimeout;

        var grpcOnline = Volatile.Read(ref _hasGrpcData) == 1;

        var udpPart = udpOnline
            ? $"UDP ✔ {_telemetryReceiver.TotalFramesReceived}帧"
            : "UDP ✖";

        var grpcPart = grpcOnline
            ? $"gRPC ✔ {_grpcClient.FramesReceived}帧"
            : "gRPC ⏳";

        var active = _telemetrySource == TelemetrySource.Grpc ? "gRPC" : "UDP";
        _lblTelemetryState.Text =
            $"数据源: {active}   |   {udpPart}   |   {grpcPart}   |   " +
            $"UDP 丢畸形 {_telemetryReceiver.TotalMalformedFrames}";

        _lblTelemetryState.ForeColor = _telemetrySource == TelemetrySource.Grpc
            ? Color.FromArgb(120, 60, 160)
            : (udpOnline ? Color.FromArgb(46, 117, 89) : Color.DimGray);
    }

    /// <summary>用 gRPC 流式快照填充面板。</summary>
    private void RefreshFleetPanelFromGrpc()
    {
        var snapshot = _latestGrpcSnapshot;
        if (snapshot is null || snapshot.Robots.Count == 0)
        {
            _gridFleet.Rows.Clear();
            return;
        }

        EnsureRowCount(snapshot.Robots.Count);

        for (var i = 0; i < snapshot.Robots.Count; i++)
        {
            var r = snapshot.Robots[i];
            var row = _gridFleet.Rows[i];

            row.Cells["FRobot"].Value = r.RobotId;
            row.Cells["FCell"].Value = $"({r.CellX},{r.CellY})";
            row.Cells["FHeading"].Value = HeadingNameOf(r.Heading);
            row.Cells["FSpeed"].Value = r.SpeedMps.ToString("F2");
            row.Cells["FPhase"].Value = r.WorkflowPhase.ToString();
            row.Cells["FWs"].Value = r.AssignedWorkstationId == 0 ? "-" : r.AssignedWorkstationId.ToString();
            row.Cells["FStatus"].Value = DescribeGrpcState(r);
            row.Cells["FWait"].Value = r.WaitSteps.ToString();

            row.DefaultCellStyle.ForeColor = Color.FromArgb(120, 60, 160);
        }
    }

    /// <summary>
    /// 把 proto 的 <c>North/East/South/West</c> 转成面板通用的中文方位。
    /// <para>两个面板显示同一份状态，写法必须一致，否则用户会以为是两组不同的数据。</para>
    /// </summary>
    private static string HeadingNameOf(string heading) => heading switch
    {
        "North" => "北",
        "East" => "东",
        "South" => "南",
        "West" => "西",
        _ => heading,
    };

    private static string DescribeGrpcState(Grpc.Fleet.V1.RobotState r)
    {
        if (r.IsStopped) return "已停止";
        if (r.IsUnderManualControl) return "手动接管";
        if (r.IsRotating) return "旋转中";
        if (r.IsMoving) return "行驶中";
        if (!string.IsNullOrEmpty(r.CurrentTaskId)) return $"作业中 {r.CurrentTaskId}";
        if (r.Arrived) return "到达待命";
        return "空闲";
    }

    /// <summary>用 UDP 遥测填充面板。</summary>
    private void RefreshFleetPanelFromUdp()
    {
        var snapshot = _telemetryReceiver.GetSnapshot();
        if (snapshot.Count == 0)
        {
            _gridFleet.Rows.Clear();
            return;
        }

        EnsureRowCount(snapshot.Count);

        for (var i = 0; i < snapshot.Count; i++)
        {
            var state = snapshot[i];
            var t = state.Telemetry;
            var row = _gridFleet.Rows[i];

            row.Cells["FRobot"].Value = $"AGV-{t.RobotId:D2}";
            row.Cells["FCell"].Value = state.IsStale ? "—" : $"({t.CellX},{t.CellY})";
            row.Cells["FHeading"].Value = HeadingName(t.HeadingDegrees);
            row.Cells["FSpeed"].Value = state.IsStale ? "—" : $"{t.SpeedCentimetersPerSecond / 100d:F2}";
            row.Cells["FPhase"].Value = state.IsStale ? "—" : t.WorkflowPhase.ToString();
            row.Cells["FWs"].Value = state.IsStale ? "—" : (t.AssignedWorkstationId == 0 ? "-" : t.AssignedWorkstationId.ToString());
            row.Cells["FStatus"].Value = state.IsStale ? "遥测中断" : DescribeFlags(t.Flags);
            row.Cells["FWait"].Value = state.IsStale ? "—" : t.WaitSteps.ToString();

            row.DefaultCellStyle.ForeColor = state.IsStale ? Color.Gray : Color.Black;
        }
    }

    /// <summary>
    /// 对齐行数。
    /// <para>
    /// 不用 <c>Rows.Clear()</c> 重建：那会丢掉选中行与滚动位置，
    /// 面板每 200ms 重绘一次时用户完全无法操作。
    /// </para>
    /// </summary>
    private void EnsureRowCount(int count)
    {
        while (_gridFleet.Rows.Count < count)
        {
            _gridFleet.Rows.Add();
        }

        while (_gridFleet.Rows.Count > count)
        {
            _gridFleet.Rows.RemoveAt(_gridFleet.Rows.Count - 1);
        }
    }

    private static string HeadingName(ushort degrees) => degrees switch
    {
        0 => "北",
        90 => "东",
        180 => "南",
        270 => "西",
        _ => $"{degrees}°",
    };

    private static string DescribeFlags(RobotStateFlags flags)
    {
        if (flags.HasFlag(RobotStateFlags.Stopped))
        {
            return "已停止";
        }

        if (flags.HasFlag(RobotStateFlags.UnderManualControl))
        {
            return "手动接管";
        }

        if (flags.HasFlag(RobotStateFlags.Rotating))
        {
            return "旋转中";
        }

        if (flags.HasFlag(RobotStateFlags.Moving))
        {
            return "行驶中";
        }

        if (flags.HasFlag(RobotStateFlags.Arrived))
        {
            return flags.HasFlag(RobotStateFlags.HasExternalTask) ? "作业中" : "到达待命";
        }

        return "空闲";
    }

    private void InitializeUi()
    {
        Text = "仿真 WES 仓储执行系统 - 可视化控制台";
        Size = new Size(820, 880);
        StartPosition = FormStartPosition.Manual;
        FormBorderStyle = FormBorderStyle.Sizable;
        Font = new Font("Microsoft YaHei UI", 10.5F, FontStyle.Regular, GraphicsUnit.Point);

        var topPanel = new Panel { Dock = DockStyle.Top, Height = 210, Padding = new Padding(12) };
        var centerPanel = new Panel { Dock = DockStyle.Fill, Padding = new Padding(12) };
        var bottomPanel = new Panel { Dock = DockStyle.Bottom, Height = 215, Padding = new Padding(12) };

        // 1. 顶部配置与派发区
        var grpConfig = new GroupBox { Text = "工单下发控制台 (HTTP Client -> RCS)", Dock = DockStyle.Fill };
        
        _lblStatus = new Label
        {
            Text = $"RCS 端点: {RcsBaseUrl} | 回调监听: {CallbackPrefix}",
            Location = new Point(15, 26),
            AutoSize = true,
            ForeColor = Color.DarkSlateGray
        };

        var lblX = new Label { Text = "目标 X:", Location = new Point(15, 62), AutoSize = true };
        _numTargetX = new NumericUpDown { Location = new Point(78, 58), Width = 65, Minimum = 1, Maximum = 34, Value = 15 };

        var lblY = new Label { Text = "目标 Y:", Location = new Point(155, 62), AutoSize = true };
        _numTargetY = new NumericUpDown { Location = new Point(218, 58), Width = 65, Minimum = 1, Maximum = 22, Value = 10 };

        var lblWs = new Label { Text = "工位:", Location = new Point(295, 62), AutoSize = true };
        _numWs = new NumericUpDown { Location = new Point(345, 58), Width = 55, Minimum = 1, Maximum = 4, Value = 1 };

        var lblType = new Label { Text = "类型:", Location = new Point(415, 62), AutoSize = true };
        _cboTaskType = new ComboBox { Location = new Point(465, 58), Width = 130, DropDownStyle = ComboBoxStyle.DropDownList };
        _cboTaskType.Items.AddRange(new object[] { "货架取货", "工位送货", "漫游移动" });
        _cboTaskType.SelectedIndex = 0;

        var lblPri = new Label { Text = "优先级:", Location = new Point(610, 62), AutoSize = true };
        _numPriority = new NumericUpDown { Location = new Point(670, 58), Width = 55, Minimum = 1, Maximum = 9, Value = 1 };

        _btnSend = new Button
        {
            Text = "🚀 发送搬运任务 (POST)",
            Location = new Point(15, 115),
            Width = 210,
            Height = 42,
            BackColor = Color.FromArgb(0, 122, 204),
            ForeColor = Color.White,
            FlatStyle = FlatStyle.Flat
        };
        _btnSend.Click += async (_, _) => await OnManualSendClicked();

        _btnAutoWave = new Button
        {
            Text = "⏱️ 启动自动波次发单",
            Location = new Point(245, 115),
            Width = 210,
            Height = 42,
            BackColor = Color.FromArgb(46, 117, 89),
            ForeColor = Color.White,
            FlatStyle = FlatStyle.Flat
        };
        _btnAutoWave.Click += (_, _) => ToggleAutoWave();

        var lblChannel = new Label { Text = "下发通道:", Location = new Point(475, 121), AutoSize = true };
        _cboChannel = new ComboBox
        {
            Location = new Point(560, 117),
            Width = 150,
            DropDownStyle = ComboBoxStyle.DropDownList,
        };
        _cboChannel.Items.AddRange(new object[] { "HTTP (短连接)", "TCP (长连接)" });
        _cboChannel.SelectedIndex = 0;
        _cboChannel.SelectedIndexChanged += (_, _) =>
        {
            _channel = _cboChannel.SelectedIndex == 1 ? TaskChannel.Tcp : TaskChannel.Http;
            Log($"[WES] 任务下发通道切换为 {_channel}");
        };

        grpConfig.Controls.AddRange(new Control[]
        {
            _lblStatus, lblX, _numTargetX, lblY, _numTargetY, lblWs, _numWs,
            lblType, _cboTaskType, lblPri, _numPriority, _btnSend, _btnAutoWave,
            lblChannel, _cboChannel
        });
        topPanel.Controls.Add(grpConfig);

        // 2. 中部：左工单流水 + 右车辆实时状态（UDP 遥测驱动）
        var splitCenter = new SplitContainer
        {
            Dock = DockStyle.Fill,
            Orientation = Orientation.Vertical,
            SplitterDistance = 480,
            SplitterWidth = 6,
        };

        var grpGrid = new GroupBox { Text = "实时工单流转看板 (HTTP 业务视图)", Dock = DockStyle.Fill };
        _gridOrders = new DataGridView
        {
            Dock = DockStyle.Fill,
            ReadOnly = true,
            AllowUserToAddRows = false,
            SelectionMode = DataGridViewSelectionMode.FullRowSelect,
            RowHeadersVisible = false,
            AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill
        };
        _gridOrders.Columns.Add("TaskId", "工单编号");
        _gridOrders.Columns.Add("Type", "类型");
        _gridOrders.Columns.Add("Target", "目标格");
        // 这一列是「货最终要送到哪个工作台」，不是「由谁来搬」。
        // 叫「工位」会让人误以为它是分配对象，实际承接任务的是某台小车（见「执行车辆」）。
        _gridOrders.Columns.Add("Workstation", "送达工位");
        _gridOrders.Columns.Add("Robot", "执行车辆");
        _gridOrders.Columns.Add("Status", "执行状态");
        _gridOrders.Columns.Add("Duration", "耗时(ms)");
        grpGrid.Controls.Add(_gridOrders);
        splitCenter.Panel1.Controls.Add(grpGrid);

        // 右侧：车辆实时状态（数据全部来自 UDP 遥测，与左侧 HTTP 业务视图互为对照）
        var grpFleet = new GroupBox { Text = "车队实时状态 (UDP 遥测 5Hz)", Dock = DockStyle.Fill };
        var fleetLayout = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 2,
        };
        fleetLayout.RowStyles.Add(new RowStyle(SizeType.Absolute, 30F));
        fleetLayout.RowStyles.Add(new RowStyle(SizeType.Percent, 100F));

        _lblTelemetryState = new Label
        {
            Text = "数据源: UDP   |   等待 RCS 广播…",
            Dock = DockStyle.Fill,
            TextAlign = ContentAlignment.MiddleLeft,
            ForeColor = Color.DimGray,
            Padding = new Padding(4, 0, 0, 0),
        };

        _cboTelemetrySource = new ComboBox
        {
            Dock = DockStyle.Right,
            Width = 150,
            DropDownStyle = ComboBoxStyle.DropDownList,
            Margin = new Padding(0),
        };
        _cboTelemetrySource.Items.AddRange(new object[] { "UDP 遥测", "gRPC 流式" });
        _cboTelemetrySource.SelectedIndex = 0;
        _cboTelemetrySource.SelectedIndexChanged += (_, _) =>
        {
            _telemetrySource = _cboTelemetrySource.SelectedIndex == 1
                ? TelemetrySource.Grpc
                : TelemetrySource.Udp;
            Log($"[WES] 车辆状态数据源切换为 {_telemetrySource}");
        };

        var headerPanel = new Panel { Dock = DockStyle.Fill };
        headerPanel.Controls.Add(_cboTelemetrySource);
        headerPanel.Controls.Add(_lblTelemetryState);

        _gridFleet = new DataGridView
        {
            Dock = DockStyle.Fill,
            ReadOnly = true,
            AllowUserToAddRows = false,
            AllowUserToDeleteRows = false,
            SelectionMode = DataGridViewSelectionMode.FullRowSelect,
            RowHeadersVisible = false,
            AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill,
        };
        _gridFleet.Columns.Add("FRobot", "车辆");
        _gridFleet.Columns.Add("FCell", "位置");
        _gridFleet.Columns.Add("FHeading", "朝向");
        _gridFleet.Columns.Add("FSpeed", "速度(m/s)");
        _gridFleet.Columns.Add("FPhase", "阶段");
        _gridFleet.Columns.Add("FWs", "工位");
        _gridFleet.Columns.Add("FStatus", "状态");
        _gridFleet.Columns.Add("FWait", "等待步");

        fleetLayout.Controls.Add(headerPanel, 0, 0);
        fleetLayout.Controls.Add(_gridFleet, 0, 1);
        grpFleet.Controls.Add(fleetLayout);
        splitCenter.Panel2.Controls.Add(grpFleet);

        centerPanel.Controls.Add(splitCenter);

        // 3. 底部日志窗
        var grpLogs = new GroupBox { Text = "报文交互追踪 (HTTP / UDP / TCP / gRPC)", Dock = DockStyle.Fill };
        _lstLogs = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false, DrawMode = DrawMode.OwnerDrawFixed, ItemHeight = 18 };
        _lstLogs.DrawItem += OnLogDrawItem;
        grpLogs.Controls.Add(_lstLogs);
        bottomPanel.Controls.Add(grpLogs);

        Controls.Add(centerPanel);
        Controls.Add(bottomPanel);
        Controls.Add(topPanel);
    }

    private async Task OnManualSendClicked()
    {
        _btnSend.Enabled = false;
        try
        {
            int x = (int)_numTargetX.Value;
            int y = (int)_numTargetY.Value;
            int ws = (int)_numWs.Value;
            int pri = (int)_numPriority.Value;
            var type = _cboTaskType.SelectedIndex switch
            {
                1 => TaskType.ShelfDelivery,
                2 => TaskType.Move,
                _ => TaskType.ShelfPick
            };

            await DispatchTaskAsync(new GridPointDto(x, y), ws, type, pri);
        }
        finally
        {
            _btnSend.Enabled = true;
        }
    }

    private void ToggleAutoWave()
    {
        if (_waveTimer.Enabled)
        {
            _waveTimer.Stop();
            _btnAutoWave.Text = "⏱️ 启动自动波次发单";
            _btnAutoWave.BackColor = Color.FromArgb(46, 117, 89);
            Log("[WES] 自动波次生成已暂停");
        }
        else
        {
            _waveTimer.Start();
            _btnAutoWave.Text = "⏹️ 停止自动波次发单";
            _btnAutoWave.BackColor = Color.FromArgb(180, 50, 50);
            Log("[WES] 自动波次生成已启动 (首批注入 8 单，随后每 800ms 持续发单)");

            // 启动波次时，首批直接不吝啬地注入 8 个货架工单，让所有小车立刻有活干！
            for (int i = 0; i < 8; i++)
            {
                SendRandomTask();
            }
        }
    }

    /// <summary>
    /// 仅提取紧贴立体货架两侧/上下的真实作业格（严格杜绝空地与休息区）
    /// <para>
    /// <b>为什么不在这里写死货架矩阵：</b>候选格必须与实际装载的地图一致。此处曾硬编码
    /// 一份货架坐标（列块 6-9/12-16/19-23/26-30/32-34、行对 3-4/7-8/11-12/15-16），
    /// 而 <c>MainForm</c> 的默认地图是另一份（列块 4-8/12-16/20-24/28-32、行对含 19-20）。
    /// 两份错位的结果是：派出的目标落进货架内部，车根本开不过去，寻路必然失败。
    /// 现在改为按图表与障碍图现场推导，地图怎么改都不会再漂移。
    /// </para>
    /// </summary>
    /// <summary>
    /// 与 RCS 主界面一致的网格与障碍图，由 <see cref="UseRcsMap"/> 注入。
    /// <para>
    /// <b>为什么由外部注入而不是各自 new 一份：</b>WES 只负责「派哪里」，
    /// 但派出的格必须真的可作业。地图的唯一权威在 RCS 侧（可被用户载入替换），
    /// WES 自己复制一份几何定义，就是要靠人肉同步两个硬编码矩阵——这正是
    /// 曾把目标派进货架内部、导致车辆寻路永久失败的根因。
    /// </para>
    /// </summary>
    private static GridDefinition? _shelfGrid;
    private static GridObstacleMap? _shelfMap;
    private static readonly List<GridPointDto> _validCells = new();

    /// <summary>
    /// 注入 RCS 侧正在使用的网格与障碍图，随后据此重建作业格候选集。
    /// <para>需在派单前调用一次；未注入时按默认 36×24 仓储地图推导。</para>
    /// </summary>
    public static void UseRcsMap(GridDefinition grid, GridObstacleMap obstacles)
    {
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(obstacles);

        _shelfGrid = grid;
        _shelfMap = obstacles;
        _validCells.Clear();
        RebuildShelfCells();
    }

    /// <summary>
    /// 当前地图下的合法取货作业格（每次访问时按最新地图校验并重建）。
    /// </summary>
    private static GridPointDto[] ValidShelfOperationCells
    {
        get
        {
            RebuildShelfCells();
            return _validCells.ToArray();
        }
    }

    /// <summary>
    /// 按当前已知地图重建候选作业格：只保留「在图内、不是障碍、且紧贴货架」的格。
    /// </summary>
    private static void RebuildShelfCells()
    {
        var grid = _shelfGrid ?? GridDefinition.Default;
        var map = _shelfMap ?? GridObstacleMap.CreateDemo(grid);

        if (!ReferenceEquals(grid, _shelfGrid) || !ReferenceEquals(map, _shelfMap))
        {
            _shelfGrid = grid;
            _shelfMap = map;
        }

        if (_validCells.Count > 0)
        {
            return;
        }

        for (var row = 0; row < grid.Rows; row++)
        {
            for (var col = 0; col < grid.Columns; col++)
            {
                var cell = new GridPoint(col, row);
                if (map.IsBlocked(cell))
                {
                    continue;
                }

                if (ShelfTopology.IsShelfAdjacent(map, cell))
                {
                    _validCells.Add(new GridPointDto(col, row));
                }
            }
        }
    }

    private void SendRandomTask()
    {
        if (ValidShelfOperationCells.Length == 0) return;
        var target = ValidShelfOperationCells[_random.Next(ValidShelfOperationCells.Length)];

        // 覆盖 1~8 全部工作台，支持系统全局均衡负载（0 为动态自适应，1~8 为指定对应工作台）
        int ws = _random.Next(0, 9);
        int pri = _random.Next(1, 5);
        var type = _random.Next(0, 2) == 0 ? TaskType.ShelfPick : TaskType.ShelfDelivery;
        _ = DispatchTaskAsync(target, ws, type, pri);
    }

    private async Task DispatchTaskAsync(GridPointDto target, int ws, TaskType type, int priority)
    {
        string taskId = $"WES-{DateTime.Now:yyyyMMddHHmmss}-{Interlocked.Increment(ref _orderSeq):D3}";
        var req = new CreateTaskRequest
        {
            TaskId = taskId,
            TargetCell = target,
            WorkstationId = ws,
            TaskType = type,
            Priority = priority,
            CallbackUrl = CallbackPrefix
        };

        // 插入表格
        int rowIdx = _gridOrders.Rows.Add(taskId, type.ToString(), $"({target.X},{target.Y})", ws, "-", "Sending", "-");
        var row = _gridOrders.Rows[rowIdx];

        // TCP 通道：长连接直写，不等 HTTP 往返。
        // 受理结果由服务端经同一连接异步回传（HandleTcpAccepted 更新看板）。
        if (_channel == TaskChannel.Tcp)
        {
            if (!_tcpClient.IsConnected)
            {
                row.Cells["Status"].Value = "NoConnection";
                row.DefaultCellStyle.BackColor = Color.FromArgb(255, 230, 230);
                Log($"[TCP Client] 连接未就绪，无法下发 {taskId}");
                return;
            }

            var ok = _tcpClient.SendTask(req);
            if (ok)
            {
                Log($"[TCP Client] -> {taskId} 已写入长连接 tcp://127.0.0.1:{RcsEndpoints.TcpTaskPort}");
                return;
            }

            row.Cells["Status"].Value = "SendFailed";
            row.DefaultCellStyle.BackColor = Color.FromArgb(255, 230, 230);
            Log($"[TCP Client] 写入失败: {taskId}");
            return;
        }

        Log($"[HTTP Client] POST -> {RcsBaseUrl}/api/v1/tasks | TaskId: {taskId}, Target: ({target.X},{target.Y})");

        try
        {
            var resp = await _httpClient.PostAsJsonAsync($"{RcsBaseUrl}/api/v1/tasks", req);
            if (resp.IsSuccessStatusCode)
            {
                row.Cells["Status"].Value = "Pending";
                row.DefaultCellStyle.BackColor = Color.FromArgb(240, 248, 255);
                Log($"[HTTP Client] <- 接收 RCS 响应: {(int)resp.StatusCode} {resp.StatusCode}");

                // 受理响应可能带回执行车辆（派题在下一帧才发生，常常还没有）。
                // 拿不到就交给轮询补齐，看板上「执行车辆」列不会一直空着——
                // 那一列空着会让人误以为系统把单派给了工位而不是小车。
                var accepted = await TryReadAssignedRobotAsync(resp);
                if (accepted is not null)
                {
                    row.Cells["Robot"].Value = accepted;
                    row.Cells["Status"].Value = "Assigned";
                }
                else
                {
                    _ = PollRobotAssignmentAsync(taskId, row);
                }
            }
            else
            {
                row.Cells["Status"].Value = "Failed";
                row.DefaultCellStyle.BackColor = Color.FromArgb(255, 230, 230);
                Log($"[HTTP Client] <- RCS 拒绝任务: {resp.StatusCode}");
            }
        }
        catch (Exception ex)
        {
            row.Cells["Status"].Value = "NetworkError";
            row.DefaultCellStyle.BackColor = Color.FromArgb(255, 220, 220);
            Log($"[HTTP Client 异常] 无法连接到 RCS: {ex.Message}");
        }
    }

    /// <summary>
    /// 从受理响应里读出执行车辆；响应没有该字段或为空时返回 null。
    /// <para>用宽松的 JSON 解析而不是强类型 DTO：这条字段是可选增强，
    /// 服务端换实现时不应把整条派单流程带崩。</para>
    /// </summary>
    private static async Task<string?> TryReadAssignedRobotAsync(HttpResponseMessage resp)
    {
        try
        {
            using var doc = JsonDocument.Parse(await resp.Content.ReadAsStringAsync());
            if (doc.RootElement.TryGetProperty("assignedRobotId", out var prop)
                && prop.ValueKind == JsonValueKind.String)
            {
                return prop.GetString();
            }
        }
        catch (JsonException)
        {
            // 响应结构不符合预期时静默退回轮询，不影响派单本身。
        }

        return null;
    }

    /// <summary>
    /// 轮询任务状态，补齐「执行车辆」列。
    /// <para>
    /// <b>为什么需要轮询：</b>任务受理时协调器尚未派题，响应里没有车辆；
    /// 归属在之后某一帧才确定。若只在最终报工时回填，这一列在整个执行期间都是「-」，
    /// 界面看起来就像系统把任务分配给了工位而不是小车。
    /// </para>
    /// </summary>
    private async Task PollRobotAssignmentAsync(string taskId, DataGridViewRow row)
    {
        // 阶梯轮询：前 20 次（高频 500ms，共 10s）；随后 50 次（平缓 1000ms，共 50s），总计平稳覆盖 60s 派单窗口
        const int maxAttempts = 70;
        for (var attempt = 0; attempt < maxAttempts; attempt++)
        {
            var delayMs = attempt < 20 ? 500 : 1000;
            await Task.Delay(delayMs);
            if (_httpClient is null || row.DataGridView is null || row.IsNewRow)
            {
                return; // 窗体或行已销毁，停止轮询。
            }

            var currentStatus = row.Cells["Status"].Value?.ToString();
            if (currentStatus is "Completed" or "Failed" or "Rejected")
            {
                return; // 工单已达终态，无需再轮询接单车辆
            }

            try
            {
                using var statusResp = await _httpClient.GetAsync($"{RcsBaseUrl}/api/v1/tasks/{Uri.EscapeDataString(taskId)}");
                if (!statusResp.IsSuccessStatusCode)
                {
                    continue;
                }

                using var doc = JsonDocument.Parse(await statusResp.Content.ReadAsStringAsync());
                if (!doc.RootElement.TryGetProperty("data", out var data)
                    || !data.TryGetProperty("assignedRobotId", out var robotProp)
                    || robotProp.ValueKind != JsonValueKind.String)
                {
                    continue;
                }

                var robot = robotProp.GetString();
                if (string.IsNullOrWhiteSpace(robot))
                {
                    continue;
                }

                BeginInvoke(() =>
                {
                    if (row.DataGridView is not null && !row.IsNewRow)
                    {
                        row.Cells["Robot"].Value = robot;
                        if (Equals(row.Cells["Status"].Value, "Pending"))
                        {
                            row.Cells["Status"].Value = "Assigned";
                        }
                    }
                });
                return;
            }
            catch (Exception ex) when (ex is HttpRequestException or TaskCanceledException or JsonException)
            {
                // 网络抖动或响应格式变化：继续下一轮，不打断派单。
            }
        }
    }

    /// <summary>
    /// 启动本地轻量 HTTP 服务端接收 RCS 异步报工回调
    /// </summary>
    private void StartCallbackServer()
    {
        try
        {
            _listener.Prefixes.Add(CallbackPrefix);
            _listener.Start();
            _isListening = true;
            _listener.BeginGetContext(OnHttpRequestReceived, null);
            Log($"[HTTP Server] WES 报工回调服务已成功监听: {CallbackPrefix}");
        }
        catch (Exception ex)
        {
            Log($"[HTTP Server 告警] 监听端点启动失败: {ex.Message} (若端口占用或需管理员权限)");
        }
    }

    private void OnHttpRequestReceived(IAsyncResult ar)
    {
        if (!_isListening) return;

        HttpListenerContext context;
        try
        {
            context = _listener.EndGetContext(ar);
            _listener.BeginGetContext(OnHttpRequestReceived, null); // 循环接收下一个
        }
        catch
        {
            return;
        }

        try
        {
            if (context.Request.HttpMethod == "POST")
            {
                using var reader = new StreamReader(context.Request.InputStream, context.Request.ContentEncoding);
                string json = reader.ReadToEnd();
                var report = JsonSerializer.Deserialize<TaskCompletedReport>(json, new JsonSerializerOptions
                {
                    PropertyNameCaseInsensitive = true
                });

                if (report is not null)
                {
                    BeginInvoke(() => HandleTaskCompleted(report));
                }

                byte[] respBytes = "{\"code\":0,\"message\":\"OK\"}"u8.ToArray();
                context.Response.ContentType = "application/json";
                context.Response.StatusCode = 200;
                context.Response.OutputStream.Write(respBytes);
                context.Response.Close();
            }
        }
        catch (Exception ex)
        {
            Log($"[HTTP Server 处理异常] {ex.Message}");
        }
    }

    private void HandleTaskCompleted(TaskCompletedReport report)
    {
        Log($"[HTTP Server] <- 收到 RCS 报工! TaskId: {report.TaskId}, 小车: {report.RobotId}, 状态: {report.Status}, 用时: {report.ExecutionDurationMs}ms");

        foreach (DataGridViewRow row in _gridOrders.Rows)
        {
            if (row.Cells["TaskId"].Value?.ToString() == report.TaskId)
            {
                if (report.Status == TaskExecutionStatus.Failed)
                {
                    row.Cells["Status"].Value = "Failed";
                    row.Cells["Robot"].Value = "-";
                    row.Cells["Duration"].Value = "-";
                    row.DefaultCellStyle.BackColor = Color.FromArgb(255, 230, 230); // 浅红色失败
                }
                else
                {
                    row.Cells["Status"].Value = "Completed";
                    row.Cells["Robot"].Value = !string.IsNullOrWhiteSpace(report.RobotId) && report.RobotId != "-"
                        ? report.RobotId
                        : (row.Cells["Robot"].Value ?? "-");
                    row.Cells["Duration"].Value = report.ExecutionDurationMs;
                    row.DefaultCellStyle.BackColor = Color.FromArgb(220, 255, 220); // 绿色完成
                }
                break;
            }
        }
    }

    private void Log(string message)
    {
        if (InvokeRequired)
        {
            BeginInvoke(() => Log(message));
            return;
        }

        string time = DateTime.Now.ToString("HH:mm:ss");
        _lstLogs.Items.Insert(0, $"[{time}] {message}");
        if (_lstLogs.Items.Count > 100)
        {
            _lstLogs.Items.RemoveAt(_lstLogs.Items.Count - 1);
        }
    }

    /// <summary>
    /// 按通道给日志着色：一眼能看出这条报文走的是哪条路。
    /// <para>
    /// 四条通道的报文混在一个列表里时，纯文本界面无法快速区分「这条是 HTTP 响应还是
    /// UDP 帧」——而本系统要演示的正是四通道并存。着色是最低成本的区分手段。
    /// </para>
    /// </summary>
    private void OnLogDrawItem(object? sender, DrawItemEventArgs e)
    {
        if (e.Index < 0 || e.Index >= _lstLogs.Items.Count)
        {
            return;
        }

        var text = _lstLogs.Items[e.Index]?.ToString() ?? string.Empty;
        var color = text.Contains("[UDP", StringComparison.Ordinal) ? Color.FromArgb(110, 110, 110)
            : text.Contains("[TCP", StringComparison.Ordinal) ? Color.FromArgb(20, 120, 60)
            : text.Contains("[gRPC", StringComparison.Ordinal) ? Color.FromArgb(120, 60, 160)
            : text.Contains("[HTTP", StringComparison.Ordinal) ? Color.FromArgb(0, 90, 180)
            : Color.Black;

        e.DrawBackground();
        using var brush = new SolidBrush(color);
        e.Graphics.DrawString(text, e.Font ?? Font, brush, e.Bounds);
        e.DrawFocusRectangle();
    }

    protected override void OnFormClosing(FormClosingEventArgs e)
    {
        _waveTimer.Stop();
        _fleetUiTimer.Stop();
        _telemetryReceiver.FrameReceived -= OnTelemetryFrameReceived;
        _telemetryReceiver.Dispose();
        _tcpClient.Dispose();
        _grpcClient.Dispose();
        _isListening = false;
        try { _listener.Stop(); } catch { }
        _httpClient.Dispose();
        base.OnFormClosing(e);
    }
}
