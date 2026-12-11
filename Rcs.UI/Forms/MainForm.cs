using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Pathfinding;
using Rcs.Core.Persistence;
using Rcs.Core.Production;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;
using Rcs.UI.Controls;
using Rcs.UI.Input;
using Rcs.UI.Services;

namespace Rcs.UI.Forms;

/// <summary>
/// 主窗体：上方参数条，中间栅格视图，下方状态栏。地图上只有一台机器人。
/// <para>
/// <b>线程模型（本项目最关键的设计，接手时务必先看懂这段）：</b>
/// </para>
/// <list type="number">
///   <item>
///     <b>UI 线程</b>：接收键盘事件。它<b>不</b>直接改机器人坐标，只调用
///     <see cref="Robot.Press"/> / <see cref="Robot.Release"/>，把「想怎么开」这个
///     意图塞进机器人内部的指令队列。之所以要这样隔离，是因为 WPF/WinForms 的
///     键盘事件会连发（OS 自动重复），直接把每次 KeyDown 当一次「前进」会导致
///     一按住就瞬移若干格。
///   </item>
///   <item>
///     <b>仿真线程</b>：由 <see cref="SimulationEngine.Start"/> 启动（统一引擎，不为每台
///     机器人建线程），按固定 10 ms 步长逐台调用 <see cref="IRobot.Advance"/> 推进
///     位置、速度、朝向，并消费指令队列。速度/加速度积分只发生在这里，
///     因此无论 UI 卡多久，位移曲线都是正确的。
///   </item>
///   <item>
///     <b>快照</b>：仿真线程每次更新后产出一个不可变 <see cref="RobotSnapshot"/>，
///     通过 <c>volatile</c> 字段发布。UI 定时器每次只读一次这个引用，
///     读到的要么是旧快照要么是新快照，不存在「读到一半」的撕裂状态，
///     因此整个项目<b>没有</b>一处 <c>Invoke</c> / <c>lock</c> 出现在 UI 代码里。
///   </item>
/// </list>
/// <para>
/// 前进/左转/右转全部由键盘驱动（方向键或 WASD）。
/// </para>
/// </summary>
public sealed class MainForm : Form
{
    /// <summary>
    /// 重绘定时器间隔，约 60 FPS。
    /// <para>
    /// 注意：它<b>只</b>负责把最新快照画到屏幕上，<b>不</b>参与位移积分。
    /// 因此即使这个定时器被系统拖到 25 ms 才触发一次（实测 Windows 下 16 ms
    /// 请求的实际间隔约 24.9 ms），机器人的运动速度也不会变慢，只是画面更卡。
    /// 这是本项目把「仿真」与「渲染」彻底解耦的直接收益。
    /// </para>
    /// </summary>
    private const int RenderIntervalMs = 16;

    /// <summary>
    /// 地图定义（默认 30×30 格，每格 0.55 m）。
    /// <para>
    /// <b>非 readonly</b>：载入地图文件会整体换掉尺寸与格距。改它必须连带重建全部机器人——
    /// <see cref="Robot"/> 在构造函数里就把 <see cref="GridDefinition"/> 与按格距反解出的
    /// <see cref="RobotPhysicalSpec"/> 固化进实例，换图后旧实例的边界与缩放全部失效。
    /// </para>
    /// </summary>
    private GridDefinition _grid = GridDefinition.Default;

    /// <summary>栅格视图控件：负责 SkiaSharp 绘制、鼠标缩放拖动、以及把键盘事件转发出来。</summary>
    private readonly GridViewControl _gridView;

    /// <summary>
    /// 唯一的一台机器人（只存状态与推进逻辑，不自持线程）。
    /// <para>
    /// 声明为 <see cref="IRobot"/> 契约而非具体类型：本窗体对机器人的全部操作
    /// （状态读取/手动驾驶/导航）都走统一接口。将来扩成多机器人时，
    /// 只需把这里换成 <c>RobotFleet</c> 并循环渲染快照，交互代码无需重写。
    /// </para>
    /// </summary>
    private IRobot _robot;

    /// <summary>
    /// 统一仿真引擎：启动/停止/暂停/恢复归它所有（设计方案 V3 §3.9/§8.2）。
    /// 当前只注册一台；多机时逐台 Register，引擎按编号升序统一推进。
    /// </summary>
    private readonly SimulationEngine _engine = new();

    /// <summary>
    /// 演示地图的障碍物（货架、立柱）。
    /// <para>
    /// 它同时被三方共读：机器人拿它规划路径、视图拿它画障碍块、状态栏拿它显示障碍数。
    /// 因为寻路是只读的（已在断言中验证），共享同一个实例不需要加锁。
    /// </para>
    /// </summary>
    private GridObstacleMap _map = GridObstacleMap.CreateDemo(GridDefinition.Default);

    /// <summary>
    /// R01 的起步格（左下角）。载入地图后左下角可能变成障碍，届时重新选一个可通行格，
    /// 「回到起点」按钮以它为真源，而不是每次现算 <c>(0, Rows-1)</c>。
    /// </summary>
    private GridPoint _homeCell;

    /// <summary>当前寻路目标格；null 表示未指定目的地。</summary>
    private GridPoint? _goalCell;

    /// <summary>
    /// 目的地规划器：把「点了哪一格」变成「能不能去、怎么去」。
    /// <para>
    /// 它内部持有障碍地图与当前算法，所以切换下拉框时要同步替换。
    /// 用字段持有而不是每次新建，是因为它承载了算法选择这个状态。
    /// </para>
    /// </summary>
    private DestinationPlanner _planner;

    /// <summary>最高速度输入框（m/s）。默认 1.5，改动即刻生效，不需要重启仿真。</summary>
    private readonly NumericUpDown _speedInput = new();

    /// <summary>加速度输入框（m/s²）。默认 1.5，改动即刻生效。</summary>
    private readonly NumericUpDown _accelInput = new();

    /// <summary>WinForms 定时器，仅在 UI 线程触发，因此可以直接改控件状态。</summary>
    private readonly System.Windows.Forms.Timer _renderTimer = new();

    /// <summary>
    /// UDP 遥测发布桥（5Hz，经真实 socket 广播给 WES 侧）。
    /// <para>
    /// 为 null 表示当前没有协调器（单车模式），不产生任何网络流量。
    /// 由 <see cref="RefreshRobot"/> 每帧驱动，内部自行节流到 200ms。
    /// </para>
    /// </summary>
    private FleetTelemetryPublisher? _telemetryPublisher;

    /// <summary>状态栏左侧：地图尺寸与物理尺寸概览。</summary>
    private readonly ToolStripStatusLabel _mapLabel = new();

    /// <summary>状态栏最右：实时缩放比例。<c>Spring = true</c> 把它推到最右边。</summary>
    private readonly ToolStripStatusLabel _robotLabel = new() { Spring = true, TextAlign = ContentAlignment.MiddleRight };

    /// <summary>状态栏中间：寻路结果提醒（算法、代价、扩展节点数）。</summary>
    private readonly ToolStripStatusLabel _pathLabel = new();

    // ── 右侧「车队管理栏」：遥测细节已全部下放到卡片，不再单独维护 1 号车读数 ──

    /// <summary>寻路算法选择下拉框：A* 与 Dijkstra。</summary>
    private readonly ComboBox _algorithmInput = new();

    // ── 运行控制工具栏 ──
    private readonly Button _startButton = new();
    private readonly Button _pauseButton = new();
    private readonly Button _stopButton = new();
    private readonly Button _stepButton = new();

    /// <summary>仿真是否正在推进（启动且未暂停）。决定工具栏按钮的可用态。</summary>
    private bool _simRunning = true;

    /// <summary>是否处于暂停（线程已停但可一键恢复，区别于停止）。</summary>
    private bool _simPaused;

    // ── 多机随机跑（新增功能，默认关闭；关闭时单车行为一字不变）──

    /// <summary>多机交通协调器；null 表示尚未启用多机模式。</summary>
    private TrafficCoordinator? _traffic;

    /// <summary>WES 结合五阶段工作流的任务派发源</summary>
    private WesWorkflowTaskSource? _wesWorkflowSource;

    /// <summary>多机随机跑开关。</summary>
    private readonly CheckBox _multiRoamCheck = new();

    /// <summary>机器人数量输入（2~<see cref="MaxRobotCount"/>）。整队装配口径，与单台添加互不影响。</summary>
    private readonly NumericUpDown _robotCountInput = new();

    /// <summary>全图机器人数量的硬上限。</summary>
    public const int MaxRobotCount = 80;

    /// <summary>应用数量按钮：重建车队并启用协调。</summary>
    private readonly Button _applyFleetButton = new();

    /// <summary>多机状态标签：台数/仲裁事件。</summary>
    private readonly ToolStripStatusLabel _fleetLabel = new();

    /// <summary>当前参与多机的机器人（含 R01）；空列表表示单车模式。</summary>
    private readonly List<IRobot> _fleetRobots = new();

    /// <summary>
    /// 待出场车辆数：装配车队时只让 R01 先入场，其余排进这里，
    /// 按「上一台驶离工位中心后，下一台才从空闲工作台正中心出发」的节奏逐台投放。
    /// <para>
    /// <b>为什么不做成一次性全部出现：</b>一次性把所有车摆到各自工位中心，
    /// 会同时有 4 台车抢同一条左侧纵廊，第一帧就互相锁死；真实仓库也是
    /// 一台车驶出工位、进入主干道之后，下一台才开始动作。
    /// </para>
    /// </summary>
    private int _pendingSpawnCount;

    /// <summary>上一台被投放的车（用于判定它是否已驶离工位正中心）。</summary>
    private IRobot? _lastSpawnedRobot;

    /// <summary>上一台车被投放时的工位正中心格；它离开这一格才允许下一台出场。</summary>
    private GridPoint? _lastSpawnCenter;

    /// <summary>距下一次投放的剩余帧数；≤0 表示当前可以投放。</summary>
    private int _spawnCooldownFrames;

    /// <summary>两台车出场的最大间隔帧数（约 0.8 秒）：避免上一台迟迟不动时整车队被永久卡住。</summary>
    private const int SpawnMaxWaitFrames = 50;

    /// <summary>「＋ 添加机器人」按钮：每次点击只新增一台，与「台数 + 应用车队」的整队装配逻辑分离。</summary>
    private readonly Button _addRobotButton = new();

    /// <summary>车队列表下方的容量提示：显示「当前 N / 80」，达到上限时给出明确提示。</summary>
    private readonly Label _fleetHintLabel = new();

    /// <summary>车队统计标签：运行 / 停止 / 等待 / 任务完成数。</summary>
    private readonly ToolStripStatusLabel _statLabel = new();

    /// <summary>已被删除机器人的历史完成任务数归档（删除后仍计入总产能统计）。</summary>
    private int _retiredCompletedTasks;

    /// <summary>抑制「多机随机跑」勾选框的程序化改动引发整队重建/卸载。</summary>
    private bool _suppressMultiToggle;

    /// <summary>
    /// 当前被键盘控制的机器人。单车模式恒为 <see cref="_robot"/>；
    /// 多机模式下由鼠标点选切换（点击地图上的机器人即选中），键盘指令只作用于它。
    /// </summary>
    private IRobot _selectedRobot;

    /// <summary>用户是否显式点击选中了机器人（未点击前不显示高亮圈）</summary>
    private bool _hasUserSelectedRobot;

    /// <summary>
    /// 「恢复导航」按钮：手动接管期间任务被挂起，点它立即对原目的地重新寻路。
    /// 无挂起任务时禁用（灰掉比隐藏更好：用户能看到这个能力存在）。
    /// </summary>
    private readonly Button _resumeButton = new();

    /// <summary>
    /// 右侧可滚动的机器人卡片列表：每台一卡，点击卡片与点击地图机器人等价。
    /// 它自己不存选中状态，只负责显示 <see cref="_selectedRobot"/> 并上报点击。
    /// </summary>
    private readonly RobotCardList _cardList = new();

    /// <summary>右侧「车队管理栏」宽度：卡片里位置一行带格坐标 + 两个米坐标，需足够宽。</summary>
    private const int ConsolePanelWidth = 400;

    // ── 右侧监控面板：实时寻路、调度与车队运行状态同步标签 ─────────────
    private readonly Label _sidePathStatus = new();
    private readonly Label _sideFleetStatus = new();
    private readonly Label _sideStatStatus = new();

    /// <summary>右侧监控栏「产能」行：全队合计产能与周期统计（兼容保留）。</summary>
    private readonly Label _sideProductionStatus = new();

    // ── 产能与调度 4 大板块监控标签 ──────────────────────────────
    // 1. 核心产能
    private readonly Label _prodThroughputValue = new();
    private readonly Label _prodThroughputDetail = new();
    // 2. 机器人运行
    private readonly Label _prodRobotStatusValue = new();
    private readonly Label _prodRobotTimeDetail = new();
    // 3. 任务周期
    private readonly Label _prodCycleQuantiles = new();
    private readonly Label _prodCycleDetail = new();
    // 4. 交通调度
    private readonly Label _prodTrafficWait = new();
    private readonly Label _prodTrafficDetail = new();

    // ── 地图文件（Persistence 的 UI 入口）──────────────────────────────

    /// <summary>当前地图名称，来自文件（保存时写回，状态栏显示）。</summary>
    private string _mapName = "演示地图";

    /// <summary>当前地图对应的文件路径；null 表示尚未保存到磁盘（「保存」会转为「另存为」）。</summary>
    private string? _mapFilePath;

    /// <summary>
    /// 地图操作菜单条目。挂在主菜单栏，<b>不动</b>现有两条工具条的行内布局——
    /// 那两条是逐像素排好的，插入按钮会挤掉「安全包络」和「重置视图」。
    /// </summary>
    private readonly ToolStripMenuItem _mapMenu = new("地图(&M)");

    /// <summary>诊断与运行日志菜单。</summary>
    private readonly ToolStripMenuItem _diagMenu = new("诊断与日志(&D)");

    /// <summary>主菜单栏本身。窗体通过 <see cref="Form.MainMenuStrip"/> 识别它，Alt 快捷键才会生效。</summary>
    private readonly MenuStrip _menuStrip = new();

    /// <summary>
    /// 构造窗体：先建视图与机器人，再挂事件，最后启动仿真引擎与重绘定时器。
    /// <para>
    /// 顺序很重要：<c>ApplySpeed/ApplyAcceleration</c> 必须在 <c>_engine.Start()</c> 之前，
    /// 否则仿真线程会先用默认值跑几帧，出现「一开始速度不对」的现象。
    /// </para>
    /// </summary>
    public MainForm()
    {
        // 默认载入「密集长条货架与左侧工作台仓」（优先加载 maps/shelf-warehouse.json，若无则内存安全生成）
        var (defaultDoc, defaultPath) = ResolveDefaultMap();
        _grid = defaultDoc.ToGrid();
        _map = defaultDoc.ToObstacleMap();
        _mapName = defaultDoc.Name;
        _mapFilePath = defaultPath;

        _gridView = new GridViewControl(_grid);

        // 单机器人：优先从最左侧工作台通道寻找合法起步格
        var defaultSpec = RobotPhysicalSpec.ForGrid(_grid);
        var home = FindSuitableHomeCell(_grid, _map, defaultSpec) ?? new GridPoint(0, _grid.Rows - 1);
        _homeCell = home;
        _robot = new Robot(1, _grid, _homeCell, GridDirection.East);
        _selectedRobot = _robot;

        // 把同一张障碍地图同时交给机器人与视图：
        // 机器人用它规划路径（绕开货架），视图用它把货架画出来。
        _robot.SetObstacleMap(_map);
        _gridView.SetObstacleMap(_map);

        // 车体物理参数：渲染层靠它把米换算成像素，画出与实车一致的比例。
        // 与机器人内部用的是同一个规格对象（都由 RobotPhysicalSpec.ForGrid 反解缩放），
        // 因此画面上的车身边界就是碰撞判定认定的边界。
        _gridView.SetRobotSpec(_robot.PhysicalSpec);

        // 默认算法必须是「迪杰斯特拉时间最优」，与下拉框的 SelectedIndex = 3 保持一致。
        var defaultFinder = OrientedPathfinderAdapter.Create(
            new OrientedDijkstraPathfinder(),
            _grid,
            _robot.PhysicalSpec,
            _robot.MaxSpeed,
            _robot.Acceleration);

        _planner = new DestinationPlanner(_map, defaultFinder);
        _robot.Pathfinder = defaultFinder;

        Text = "RCS-Lite 机器人调度仿真控制系统";
        StartPosition = FormStartPosition.CenterScreen;
        ClientSize = new Size(1500, 920);
        MinimumSize = new Size(1180, 720);
        // 窗体底色与渲染器背景色保持一致，避免缩放窗口时边缘闪一下别的颜色。
        BackColor = UiTheme.Background;

        var header = BuildHeader();
        var status = BuildStatusStrip();
        var console = BuildConsolePanel();

        _gridView.Dock = DockStyle.Fill;
        _gridView.ViewChanged += (_, _) => UpdateStatus();

        // 键盘事件由视图控件转发过来。走自定义事件而不是直接订阅 KeyDown，
        // 是因为箭头键默认会被 WinForms 当成「焦点导航」吞掉，必须在控件里重写 IsInputKey 才行。
        _gridView.DriveKeyDown += (_, key) => HandleKeyDown(key);
        _gridView.DriveKeyUp += (_, key) => HandleKeyUp(key);

        // 失焦时必须复位输入状态：否则按住方向键再 Alt+Tab 出去，
        // 仿真线程会以为键还按着，机器人会一直跑个不停。
        _gridView.DriveFocusLost += (_, _) => _selectedRobot.ResetInput();

        // 单击地图：命中机器人 → 选中它；点空白 → 给当前选中车设目的地。
        // 命中判定在 MainForm 而不是控件里做，因为只有这里认识全部机器人实例。
        _gridView.DestinationPicked += (_, args) => HandleMapClicked(args);

        // 现代科技布局：顶部单排 Header (Top 48px) → 底部状态栏 (Bottom 28px) → 右侧控制与属性面板 (Right 410px) → 中央画布 (Fill)
        Controls.Add(_gridView);
        Controls.Add(console);
        Controls.Add(status);
        Controls.Add(header);

        _renderTimer.Interval = RenderIntervalMs;
        _renderTimer.Tick += (_, _) => RefreshRobot();

        ApplySpeed();
        ApplyAcceleration();
        _engine.Register(_robot);
        _engine.Start();
        _renderTimer.Start();

        // 键盘事件只送给持有焦点的控件；不主动 Focus 的话，程序刚起来按键毫无反应。
        _gridView.Focus();

        RefreshRobot();
    }

    /// <summary>
    /// 把「按下了某个键」翻译成驾驶指令并投递给<b>当前选中</b>的机器人。
    /// <para>
    /// 这里<b>故意</b>不做任何「是不是重复按下」的判断 —— 去重由
    /// <see cref="Robot.Press"/> 内部的输入状态机完成，因为那里才有
    /// 「当前这一帧是否已经在推进」的完整上下文。UI 只负责忠实转发。
    /// </para>
    /// </summary>
    private void HandleKeyDown(Keys key)
    {
        if (DriveKeyMap.TryMap(key, out var command))
        {
            _selectedRobot.Press(command);
        }
    }

    /// <summary>
    /// 把「松开了某个键」翻译成驾驶指令，让机器人结算这次按住的时长。
    /// 松键时长决定了是「走一格」还是「连续走」，判定逻辑在仿真线程里。
    /// </summary>
    private void HandleKeyUp(Keys key)
    {
        if (DriveKeyMap.TryMap(key, out var command))
        {
            _selectedRobot.Release(command);
        }
    }

    /// <summary>
    /// 切换键盘控制对象：清空旧车按键状态（防按键卡住）、更新选中与高亮。
    /// <para>
    /// <b>为什么切换必须 ResetInput：</b>若用户按着 R01 的前进键时点选了 R02，
    /// R01 的输入状态机仍认为上键按着，会一直跑；R02 收到松键前也不会动。
    /// 切换即清空两台车的按键状态，保证控制权平滑移交、无残留指令。
    /// </para>
    /// </summary>
    private void SelectRobot(IRobot robot)
    {
        if (ReferenceEquals(_selectedRobot, robot))
        {
            // 已在控制这台：只把焦点还给画布，保证键盘控制立刻可用（点卡片后常见）。
            _gridView.Focus();
            return;
        }

        _selectedRobot.ResetInput();
        _selectedRobot = robot;
        _hasUserSelectedRobot = true;

        // 卡片列表跟随选中：卡片高亮与地图高亮共用这一个真相源。
        _cardList.ScrollTo(_selectedRobot.Id);

        _gridView.Focus();
        RefreshRobot();
    }

    /// <summary>
    /// 构建顶部单排现代科技 Header：
    /// 左侧：橙色定位 Logo + RCS-Lite 标题 +「系统模型」橙色高亮 Tab + 运营管理/全局配置 Tab + 地图/诊断菜单；
    /// 右侧：▶ 启动 / ⏸ 暂停 / ⏹ 停止 / ⏭ 单步 四个实色高对比胶囊大按钮 + admin 用户标识。
    /// 一举取代原先的三排杂乱堆叠，顶部仅留此一排（48px）。
    /// </summary>
    private Panel BuildHeader()
    {
        var header = new Panel
        {
            Dock = DockStyle.Top,
            Height = 58,
            BackColor = UiTheme.HeaderBackground,
            Padding = new Padding(16, 0, 16, 0),
        };

        header.Paint += (_, e) =>
        {
            using var line = new Pen(UiTheme.HeaderLine);
            e.Graphics.DrawLine(line, 0, header.Height - 1, header.Width, header.Height - 1);
        };

        // ── 左侧流式区域 ──
        var leftFlow = new FlowLayoutPanel
        {
            Dock = DockStyle.Left,
            AutoSize = true,
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
            Padding = new Padding(0, 10, 0, 0),
        };

        // 1. 橙色定位 Logo 标志（参考图 1 左上角）
        var logoBox = new PictureBox
        {
            Size = new Size(28, 28),
            Margin = new Padding(0, 4, 10, 0),
            BackColor = Color.Transparent,
        };
        logoBox.Paint += (_, e) =>
        {
            e.Graphics.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
            using var fill = new SolidBrush(UiTheme.AccentOrange);
            e.Graphics.FillEllipse(fill, 1, 1, 26, 26);
            using var white = new SolidBrush(Color.White);
            e.Graphics.FillEllipse(white, 9, 9, 10, 10);
        };

        var titleLabel = new Label
        {
            Text = "RCS-Lite",
            ForeColor = Color.White,
            Font = new Font("Microsoft YaHei UI", 14f, FontStyle.Bold),
            AutoSize = true,
            Margin = new Padding(0, 2, 18, 0),
        };

        // 2. 模块 Tab：系统模型（当前高亮橙色）、运营管理、全局配置
        var activeTab = new Label
        {
            Text = "系统模型",
            ForeColor = Color.White,
            BackColor = UiTheme.AccentOrange,
            Font = new Font("Microsoft YaHei UI", 11f, FontStyle.Bold),
            TextAlign = ContentAlignment.MiddleCenter,
            Size = new Size(100, 36),
            Margin = new Padding(0, 0, 8, 0),
        };

        var tab2 = new Label
        {
            Text = "运营管理",
            ForeColor = UiTheme.HeaderTabText,
            Font = new Font("Microsoft YaHei UI", 10.5f),
            TextAlign = ContentAlignment.MiddleCenter,
            Size = new Size(88, 36),
            Margin = new Padding(0, 0, 6, 0),
        };

        var tab3 = new Label
        {
            Text = "全局配置",
            ForeColor = UiTheme.HeaderTabText,
            Font = new Font("Microsoft YaHei UI", 10.5f),
            TextAlign = ContentAlignment.MiddleCenter,
            Size = new Size(88, 36),
            Margin = new Padding(0, 0, 14, 0),
        };

        // 3. 菜单条（地图与诊断）
        var menuStrip = BuildMenuStrip();
        menuStrip.Margin = new Padding(0, 0, 0, 0);

        leftFlow.Controls.AddRange(new Control[]
        {
            logoBox, titleLabel, activeTab, tab2, tab3, menuStrip
        });

        // ── 右侧流式区域（仿真 4 个彩色实色按钮 + admin 状态） ──
        var rightFlow = new FlowLayoutPanel
        {
            Dock = DockStyle.Right,
            AutoSize = true,
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
            Padding = new Padding(0, 10, 0, 0),
        };

        ConfigureRunButton(_startButton, "▶ 启动", UiTheme.Success, Color.White);
        _startButton.Click += (_, _) => StartSimulation();

        ConfigureRunButton(_pauseButton, "⏸ 暂停", UiTheme.AccentYellow, Color.White);
        _pauseButton.Click += (_, _) => PauseSimulation();

        ConfigureRunButton(_stopButton, "⏹ 停止", UiTheme.Alert, Color.White);
        _stopButton.Click += (_, _) => StopSimulation();

        ConfigureRunButton(_stepButton, "⏭ 单步", UiTheme.AccentBlue, Color.White);
        _stepButton.Click += (_, _) => StepSimulation();

        var userLabel = new Label
        {
            Text = "👤 admin",
            ForeColor = Color.White,
            Font = new Font("Microsoft YaHei UI", 10.5f),
            AutoSize = true,
            Margin = new Padding(14, 8, 10, 0),
        };

        var helpTopLabel = new Label
        {
            Text = "帮助",
            ForeColor = UiTheme.HeaderTabText,
            Font = new Font("Microsoft YaHei UI", 10.5f),
            AutoSize = true,
            Margin = new Padding(4, 8, 0, 0),
        };

        rightFlow.Controls.AddRange(new Control[]
        {
            _startButton, _pauseButton, _stopButton, _stepButton, userLabel, helpTopLabel
        });

        header.Controls.Add(leftFlow);
        header.Controls.Add(rightFlow);

        UpdateRunButtons();
        return header;
    }

    /// <summary>运行条按钮的统一样式：高对比度实色胶囊钮，绝非透明，文字充足内边距不遮挡。</summary>
    private static void ConfigureRunButton(Button button, string text, Color bg, Color fg)
    {
        button.Text = text;
        button.Size = new Size(96, 38);
        button.FlatStyle = FlatStyle.Flat;
        button.BackColor = bg;
        button.ForeColor = fg;
        button.Font = new Font("Microsoft YaHei UI", 10.5f, FontStyle.Bold);
        button.FlatAppearance.BorderSize = 0;
        button.FlatAppearance.MouseOverBackColor = ControlPaint.Light(bg, 0.2f);
        button.Cursor = Cursors.Hand;
        button.Margin = new Padding(0, 0, 10, 0);
    }

    /// <summary>按运行状态刷新按钮可用态并保持实色视觉特征。</summary>
    private void UpdateRunButtons()
    {
        _startButton.Enabled = !_simRunning;
        _pauseButton.Enabled = _simRunning;
        _stopButton.Enabled = _simRunning || _simPaused;
        _stepButton.Enabled = true;

        _startButton.BackColor = _startButton.Enabled ? UiTheme.Success : Color.FromArgb(0x40, UiTheme.Success);
        _pauseButton.BackColor = _pauseButton.Enabled ? UiTheme.AccentYellow : Color.FromArgb(0x40, UiTheme.AccentYellow);
        _stopButton.BackColor = _stopButton.Enabled ? UiTheme.Alert : Color.FromArgb(0x40, UiTheme.Alert);
        _stepButton.BackColor = _stepButton.Enabled ? UiTheme.AccentBlue : Color.FromArgb(0x40, UiTheme.AccentBlue);
    }

    /// <summary>启动统一引擎（已在跑则无操作）。暂停后按它即从原地恢复。</summary>
    private void StartSimulation()
    {
        _engine.Start();
        _simRunning = true;
        _simPaused = false;
        UpdateRunButtons();
        _gridView.Focus();
    }

    /// <summary>
    /// 暂停：<b>冻结现场，原样续跑</b>。位置、速度、剩余路径、目的地、
    /// 交通预约与资历全部保留，按启动后从冻结的那一刻继续——用户可以
    /// 暂停下来观察，再无损继续，从头到尾都是同一个任务。
    /// </summary>
    private void PauseSimulation()
    {
        _engine.Pause();
        _simRunning = false;
        _simPaused = true;
        UpdateRunButtons();
        RefreshRobot();
        _gridView.Focus();
    }

    /// <summary>
    /// 停止：<b>结束本次运行并清空任务状态</b>，与暂停严格区分。
    /// <para>
    /// 具体清什么：每台车的速度归零（由引擎 Stop 结算）、导航目的地与剩余路径丢弃、
    /// 手动挂起任务作废；交通协调层的预约表、拥堵记忆、各车 Goal/资历/冷却全部归零。
    /// 再按启动时车队是「没有任务」的状态，由协调器重新随机派题——
    /// 而不是接着旧目的地继续跑（那样两个按钮在用户眼里就没有区别）。
    /// </para>
    /// <para>
    /// <b>不动位置与朝向</b>：车停在原地不动，只是任务现场清空。
    /// 需要连位置一起回到起点时用「复位」按钮，两者语义不同，不合并。
    /// </para>
    /// </summary>
    private void StopSimulation()
    {
        _engine.Stop();
        _simRunning = false;
        _simPaused = false;

        // 协调层现场清零：预约/拥堵/任务/资历。必须在引擎停线程之后做，
        // 否则仿真线程可能正在读这些字段。
        _traffic?.ResetState();

        // 逐台清任务：目的地、路径、挂起标记、按键状态。ResetRoute 保留位置与朝向。
        foreach (var robot in EnumerateRobots())
        {
            robot.ResetRoute();
        }

        // 目的准星与状态栏提示一并清空，避免界面上残留一个已经作废的目标。
        _goalCell = null;
        _gridView.SetGoal(null);
        _pathLabel.Text = "已停止 · 任务已清空（启动后重新随机派题）";
        _pathLabel.ForeColor = UiTheme.AccentBlue;

        UpdateRunButtons();
        RefreshRobot();
        _gridView.Focus();
    }

    /// <summary>
    /// 单步：由 UI 线程手动推进一个固定步长，逐帧观察加速/制动/旋转过程。
    /// <para>
    /// 运行中点击会先自动暂停再推进——否则按钮在跑动时变灰，扁平暗色样式下
    /// 禁用态与可用态几乎无法区分，用户只会觉得「点了没反应」。
    /// 暂停后仿真线程存活但不积分，停止时线程已退出，两种情况都不存在并发推进。
    /// </para>
    /// <para>
    /// 推进本身复用引擎的 <see cref="SimulationEngine.StepSingle"/>：协调裁决、
    /// 单机停止过滤、按编号升序逐台 Advance 的口径与仿真线程完全一致，
    /// UI 不再自己维护一套分支（否则单步与运行会出现两套行为）。
    /// </para>
    /// </summary>
    private void StepSimulation()
    {
        if (_simRunning)
        {
            PauseSimulation();
        }

        _engine.StepSingle();
        RefreshRobot();
    }

    // ── 多机随机跑：车队装配 / 协调开关 / 多机渲染 ─────────────────────

    /// <summary>
    /// 勾选/取消「多机随机跑」：勾选时开启内部漫游调度（多机自由随机跑）；
    /// 取消时关闭内部漫游调度（由外部 WES 系统发放任务），但保留车队在场。
    /// </summary>
    private void OnMultiRoamToggled()
    {
        // 程序内部切模式时不得再触发一次装配/卸载（否则会把刚删除/刚添加的车重新拆掉）。
        if (_suppressMultiToggle)
        {
            return;
        }

        var isRoam = _multiRoamCheck.Checked;
        if (isRoam)
        {
            // 确保车队存在
            if (_traffic is null || _fleetRobots.Count <= 1)
            {
                ApplyFleet();
            }

            if (_traffic is not null)
            {
                _traffic.RoamEnabled = true;
                if (_wesWorkflowSource is not null)
                {
                    _wesWorkflowSource.RoamAllowed = true;
                }
                foreach (var agent in _traffic.Agents)
                {
                    agent.RoamEnabled = true;
                }
            }

            if (!_simRunning)
            {
                StartSimulation();
            }
        }
        else
        {
            // 关闭内部无任务随机漫游，保留多机在场持续接收并执行 WES 派单
            // 注意：_traffic.RoamEnabled 与 agent.RoamEnabled 是调度器驱动任务源的自驱动时钟，必须保持开启，
            // 才能让空闲小车随时出队执行 WES 工单；是否漫游由 _wesWorkflowSource.RoamAllowed 独立控制。
            if (_traffic is not null)
            {
                _traffic.RoamEnabled = true;
                if (_wesWorkflowSource is not null)
                {
                    _wesWorkflowSource.RoamAllowed = false;
                }
                foreach (var agent in _traffic.Agents)
                {
                    agent.RoamEnabled = true;
                }
            }
        }

        _gridView.Focus();
    }

    /// <summary>
    /// 装配车队：R01 保留 + 其余按「一台一台从工作台正中心驶出」的节奏投放。
    /// <para>
    /// <b>不是一次性全部出现：</b>这里只为待出场车辆预留编号，实际注册进引擎与
    /// 协调器由 <see cref="PumpSpawnQueue"/> 在渲染帧里逐台完成——上一台驶离
    /// 工位正中心之后，下一台才从空闲工作台的 <see cref="WorkstationZone.CenterCell"/> 出发。
    /// </para>
    /// </summary>
    private void ApplyFleet()
    {
        var target = (int)_robotCountInput.Value;

        // 先清掉旧的多机现场（保留 R01），再重建，避免编号/注册残留。
        TeardownFleet(keepRobotOne: true);

        // 整队重建时 R01 也回到可运行态，否则上一轮的「单机停止」会沿用到新车队。
        _engine.StartRobot(_robot.Id);

        _wesWorkflowSource = new WesWorkflowTaskSource(_grid, _map) { RoamAllowed = false };
        _traffic = new TrafficCoordinator(_grid, _map)
        {
            OneWayFlowEnabled = false,
            RoamEnabled = true, // 由协调器统一驱动 TaskSource
            TaskSource = _wesWorkflowSource
        };
        _traffic.Register(_robot);

        // 协调器就绪后立即挂上 UDP 遥测：从此刻起状态才会流向 WES 面板。
        // 重建车队时会先释放旧发布器（TeardownFleet 里），此处必然拿到新的协调器。
        EnsureTelemetryPublisher();

        // 【去重】TeardownFleet(keepRobotOne) 已把 R01 留在列表里；
        // 这里只在缺失时补入，否则 R01 会被加两次——快照重复画两遍（1 号看起来更大）、
        // 新车编号从 3 起跳、台数虚高 1。
        if (!_fleetRobots.Contains(_robot))
        {
            _fleetRobots.Add(_robot);
        }

        // 待出场数量：目标台数减去已入场的 R01。真正的 Robot 对象在出场那一刻才构造，
        // 这样「排队中」的车不会占着地图格，也不会被画成一个还没启动的空壳。
        _pendingSpawnCount = Math.Max(0, target - _fleetRobots.Count);
        _lastSpawnedRobot = _robot;
        _lastSpawnCenter = _robot.CurrentCell;
        _spawnCooldownFrames = SpawnIntervalFrames;

        foreach (var agent in _traffic.Agents)
        {
            agent.RoamEnabled = true;
        }

        _engine.Traffic = _traffic;
        _suppressMultiToggle = true;
        _multiRoamCheck.Checked = false;
        _suppressMultiToggle = false;

        // 若引擎停着，装配后自动启动，让用户立刻看到多机跑起来。
        if (!_simRunning)
        {
            StartSimulation();
        }

        if (!_fleetRobots.Contains(_selectedRobot))
        {
            _selectedRobot = _robot;
        }

        SyncRobotCountInput();
        RefreshRobot();
    }

    /// <summary>
    /// 单台进场节奏：上一台出场后至少间隔这么久，下一台才开始从工位中心驶出
    /// （约 0.5 秒 @60fps，够它先直行离开中心格，不与下一台的直行轨迹打架）。
    /// </summary>
    private const int SpawnIntervalFrames = 30;

    /// <summary>
    /// 出场水泵：每个渲染帧调用一次，条件满足就投放一台车。
    /// <para>
    /// <b>出场条件（两个都满足）：</b>
    /// ① 距上一台投放已过 <see cref="SpawnIntervalFrames"/>；
    /// ② 上一台车已经离开它出生时的工位正中心格（确实「开出去了」），
    ///    或等待已超过 <see cref="SpawnMaxWaitFrames"/>（它被堵住时不能让整队永久卡死）。
    /// </para>
    /// </summary>
    private void PumpSpawnQueue()
    {
        if (_pendingSpawnCount <= 0 || _traffic is null)
        {
            return;
        }

        if (_spawnCooldownFrames > 0)
        {
            _spawnCooldownFrames--;
            return;
        }

        // 上一台还压在自己工位正中心：等它驶出，但最多等到超时。
        if (_lastSpawnedRobot is { } previous
            && _lastSpawnCenter is { } previousCenter
            && previous.CurrentCell == previousCenter)
        {
            _spawnCooldownFrames = 0;
            if (++_spawnWaitFrames <= SpawnMaxWaitFrames)
            {
                return;
            }
        }

        _spawnWaitFrames = 0;

        var used = new HashSet<GridPoint>(_fleetRobots.Select(r => r.CurrentCell));
        var nextId = _fleetRobots.Count == 0 ? _robot.Id + 1 : _fleetRobots.Max(r => r.Id) + 1;
        var start = PickSpawnCell(used, new Random(nextId * 7919));
        if (start is null)
        {
            // 当前各工作台均有前车未离开：不要强行把待出场队列归零，保持排队并在下一帧继续尝试！
            _spawnCooldownFrames = 10;
            return;
        }

        var spawnWs = WarehouseLayout.FindWorkstation(start.Value);
        var initialDir = spawnWs?.IsRightSide == true ? GridDirection.West : GridDirection.East;
        var robot = new Robot(nextId, _grid, start.Value, initialDir);
        robot.SetObstacleMap(_map);
        robot.MaxSpeed = (double)_speedInput.Value;
        robot.Acceleration = (double)_accelInput.Value;
        robot.Pathfinder = CreateCurrentSelectedPathfinder();

        _engine.Register(robot);
        _traffic.Register(robot).RoamEnabled = true;
        _fleetRobots.Add(robot);

        _lastSpawnedRobot = robot;
        _lastSpawnCenter = start.Value;
        _spawnCooldownFrames = SpawnIntervalFrames;
        _pendingSpawnCount--;

        SyncRobotCountInput();
    }

    /// <summary>上一台车压在工位中心已等待的帧数（配合 <see cref="SpawnMaxWaitFrames"/> 超时兜底）。</summary>
    private int _spawnWaitFrames;

    /// <summary>卸载多机：注销多余机器人、摘掉协调器，回到单车模式。</summary>
    private void TeardownFleet(bool keepRobotOne = true)
    {
        _engine.Traffic = null;
        _traffic = null;

        // 出场队列必须一并清干净：否则上一轮没投完的台数会在下一轮
        // 悄悄多派车，用户看到的台数与输入框永远对不上。
        _pendingSpawnCount = 0;
        _lastSpawnedRobot = null;
        _lastSpawnCenter = null;
        _spawnCooldownFrames = 0;
        _spawnWaitFrames = 0;

        foreach (var robot in _fleetRobots.ToArray())
        {
            if (keepRobotOne && ReferenceEquals(robot, _robot))
            {
                // 保留的基线车必须解除单机停止锁定，否则回到单车模式后按什么都动不了。
                _engine.StartRobot(robot.Id);
                continue;
            }

            _retiredCompletedTasks += robot.CompletedTaskCount;
            _engine.Unregister(robot.Id);
            robot.Dispose();
        }

        _fleetRobots.Clear();
        if (keepRobotOne)
        {
            _fleetRobots.Add(_robot);
        }

        if (!_fleetRobots.Contains(_selectedRobot))
        {
            _selectedRobot = _robot;
        }

        _fleetLabel.Text = string.Empty;
        RefreshRobot();
    }

    /// <summary>
    /// 在可通行格上选一个互不重叠的起点：
    /// 【严格工作台防卡准则】：
    /// 必须且只能在「整个工作台区域没有任何其他车辆占用、且没有被任何车辆预定为终点正在驶入」
    /// 的工作台中心创建！只有当前一辆车彻底离开该工作台后，后一辆车才能被允许从该工作台创建出发。
    /// </summary>
    private GridPoint? PickSpawnCell(HashSet<GridPoint> used, Random random)
    {
        var policy = new ClearancePolicy(_map, _grid, _robot.PhysicalSpec);

        // 阶段 1：首选既没有物理占用、也没有在途车辆把它当终点的工作台中心
        var completelyFreeWsCenters = new List<GridPoint>();
        foreach (var ws in WarehouseLayout.Workstations)
        {
            var center = ws.CenterCell;

            // ① 物理占用：车中心在工位内部或驶出格 → 占用。
            //
            // 【为什么不再用「车体投影是否压到工位」当判据（实测踩过）】
            // 旧实现用 `traffic.Occupancy.Of(r.Id)`（含 0.06 m 安全边距的包围盒投影）
            // 判断车体是否伸入工位，导致<b>刚从工位驶出、正常开往出口格的车</b>
            // 被判成「工位被占用」。
            //
            // 实测（4 车 120 s，<c>ws-block-diag</c>）：1200 次采样里有 80 次
            // 四个工作台全部被判死。其中大量样本是
            // <c>pos=(0.634,1.925)</c> 这类位姿——车中心已在列 1 主干道，
            // 但车尾 0.634−0.1678=0.466 仍压着工位边界 0.55，投影含边距后
            // 更会伸到 0.406。于是「工位明明空着」却报无空闲工作台。
            //
            // 语义上这是过严：车已经在驶出通道上，工位核心区是空的；
            // 它尾部的临时覆盖由<b>几何冲突</b>（交通层）负责，不该阻止投放。
            // 真正需要拦住的是「车还在工位/出口格里」——那时新车会正面撞上它。
            var wsOccupied = false;
            foreach (var r in _fleetRobots)
            {
                if (ws.Contains(r.CurrentCell) || r.CurrentCell == ws.ExitCell)
                {
                    wsOccupied = true;
                    break;
                }
            }

            // ② 在场集合（待出场队列里已占用的格，包含出口格）
            if (!wsOccupied)
            {
                if (used.Contains(ws.ExitCell))
                {
                    wsOccupied = true;
                }

                for (var r = ws.StartRow; r <= ws.EndRow; r++)
                {
                    for (var c = ws.StartColumn; c <= ws.EndColumn; c++)
                    {
                        if (used.Contains(new GridPoint(c, r)))
                        {
                            wsOccupied = true;
                            break;
                        }
                    }
                    if (wsOccupied) { break; }
                }
            }

            // ③ 【关键】意图占用：有车辆已把它选为目的地、正在驶入
            //    这一步缺失会直接造成死锁：回车放货的车正开进工位，新生成的车恰好落在同一格，
            //    两车车体贴死，谁也动不了（物理占用此刻还没覆盖到工位，判据看不见）。
            if (!wsOccupied && IsWorkstationClaimedByIncomingRobot(ws))
            {
                wsOccupied = true;
            }

            if (!wsOccupied && !_map.IsBlocked(center) && policy.CanRotateInPlace(center))
            {
                completelyFreeWsCenters.Add(center);
            }
        }

        if (completelyFreeWsCenters.Count > 0)
        {
            return completelyFreeWsCenters[random.Next(completelyFreeWsCenters.Count)];
        }

        // 如果全部 4 个工作台均有车正在作业、或正被驶入，此时不得强行在工位内部塞车，返回 null 稍后等待投放！
        return null;
    }

    /// <summary>
    /// 该工作台是否已被某台车「预定为终点并正在驶入」。
    /// <para>
    /// <b>为什么不能只判工位内部格：</b>回工作台放货是两段式——先开到下方入口缓冲格
    /// （<see cref="WorkstationZone.BelowEntranceCell"/>），再拐进中心格。
    /// 车在入口缓冲格那一段时，车体还没压到工位内部，但它的下一步就是中心格；
    /// 此刻在中心生成新车，两车立刻迎面贴死。因此入口格与驶出格都要算进「被预定」。
    /// </para>
    /// <para>
    /// <b>为什么不用「路径经过」当判据：</b>列 1~2 是主干道，途经入口格的货运车很多；
    /// 若按路径经过判定，几乎每个工位都会被误标成「有人要进」。真正表达意图的是
    /// 导航目的地与协调器派题目标——只有它们落在工位作业范围才说明这台车
    /// 是<b>专门</b>冲着这个工位来的。
    /// </para>
    /// <para>
    /// <b>【只看目标格不够，必须同时看工作流阶段】（实测踩过）</b>
    /// <see cref="WorkstationZone.OwnsTargetCell"/> 包含
    /// <see cref="WorkstationZone.BelowEntranceCell"/>，而它是
    /// <c>(1, row+1)</c>——<b>列 1 是全图主干道</b>。任何一台车只要随机派题的
    /// 目标恰好落在这一格（完全可能），就会被判成「要进这个工位」。
    /// </para>
    /// <para>
    /// 实测（16 车 120 s，采样 1200 次，<c>ws-block-diag</c>）：因「意图占用」被
    /// 判死的工作台共 152 次，其中 <c>BelowEntrance</c> 占 <b>572/671 ≈ 85%</b>
    /// （WS3 286 次、WS1 252 次），而 <c>Center</c> 只有 20 次。
    /// 表现就是用户看到的「工作台明明空着，却提示无空闲工作台」。
    /// </para>
    /// <para>
    /// 因此判据收紧为：<b>车确实处于回程交付阶段（phase 2/3/4）且绑定的就是本台</b>，
    /// 才认为它「专门冲着这个工位来」。这样路过的车、以及碰巧把主干道格当随机目标的
    /// 车都不会再误占工位。
    /// </para>
    /// </summary>
    private bool IsWorkstationClaimedByIncomingRobot(WorkstationZone ws)
    {
        // 协调器层的派题目标：同时具备「阶段 + 绑定台 + 目标格在作业范围」才算意图。
        //
        // 物理上真的已经开到工位或入口格的车，由 PickSpawnCell 的判据①承担，
        // 这里只负责「还在路上但已经承诺要来」的车。
        if (_traffic is not null)
        {
            foreach (var agent in _traffic.Agents)
            {
                if (agent.Robot.Arrived || agent.Robot.IsStopped)
                {
                    continue;
                }

                if (agent.WorkflowPhase is not (2 or 3))
                {
                    continue;
                }

                if (agent.AssignedWorkstationId != ws.Id)
                {
                    continue;
                }

                if (agent.Goal is { } goal && ws.OwnsTargetCell(goal))
                {
                    // 仅当小车已真正进入进站动线（Phase 3 中心放货），
                    // 或处于 Phase 2（正下方格）但距工位中心在 4 格近距离内（即将进站）时，才判定锁定工位中心；
                    // 远在远端货架区（十几秒路程开外）的小车不锁死当前物理空闲的工作台中心，允许加车顺畅驶离！
                    if (agent.WorkflowPhase is 3)
                    {
                        return true;
                    }

                    var distToCenter = Math.Abs(agent.Robot.CurrentCell.Column - ws.CenterCell.Column)
                                     + Math.Abs(agent.Robot.CurrentCell.Row - ws.CenterCell.Row);
                    if (distToCenter <= 4)
                    {
                        return true;
                    }
                }
            }
        }

        // 兜底：未挂协调器（单机模式）或机器人尚未被派题时，只认工位内部格。
        // 工位内部格不会被任何过路车当目标，因此这一条没有误判风险。
        foreach (var robot in _fleetRobots)
        {
            if (robot.Arrived || robot.IsStopped)
            {
                continue;
            }

            if (robot.NavigationDestination is { } destination && ws.Contains(destination))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 把「＋ 添加机器人」摆到车队列表标题带右侧。
    /// <para>
    /// 按钮尺寸已含充足内边距，宽度可能超过窄面板的可用区。超出父容器时
    /// WinForms 会静默裁掉右侧（文字看起来就少了几个字），所以这里把宽度
    /// 限制到「面板宽 - 右间距 - 标题占位」以内。
    /// </para>
    /// </summary>
    private void PlaceAddRobotButton(Control header)
    {
        const int rightMargin = 12;
        const int topMargin = 4;
        const int titleReserve = 96; // 左侧黄色刻度块 +「车队列表」标题占位

        var available = Math.Max(60, header.ClientSize.Width - rightMargin - titleReserve);
        var needed = TextRenderer.MeasureText(_addRobotButton.Text, _addRobotButton.Font).Width + 40;
        var height = TextRenderer.MeasureText(_addRobotButton.Text, _addRobotButton.Font).Height + 16;

        _addRobotButton.Size = new Size(Math.Min(needed, available), height);

        var x = header.ClientSize.Width - _addRobotButton.Width - rightMargin;
        _addRobotButton.Location = new Point(Math.Max(titleReserve, x), topMargin);
    }

    /// <summary>多机模式下把全部快照交给视图；单车模式保持原单快照通道。</summary>
    private IReadOnlyList<RobotSnapshot> CollectSnapshots()
    {
        if (_traffic is null || _fleetRobots.Count == 0)
        {
            return new[] { _robot.Snapshot };
        }

        var list = new List<RobotSnapshot>(_fleetRobots.Count);
        foreach (var robot in _fleetRobots)
        {
            list.Add(robot.Snapshot);
        }

        return list;
    }

    /// <summary>
    /// 构建右侧属性与控制面板：运动参数与算法配置 + 车队调度控制 + 车队卡片列表 + 快捷操作指南。
    /// 一体化整合原顶部散落的各种参数与选项，排版布局合理，文字内边距充足绝不遮挡。
    /// </summary>
    private Panel BuildConsolePanel()
    {
        var panel = new Panel
        {
            Dock = DockStyle.Right,
            Width = 490,
            BackColor = UiTheme.Panel,
            Padding = new Padding(0),
        };

        // 左边缘 1px 分隔线，与画布分界
        panel.Paint += (_, e) =>
        {
            using var line = new Pen(UiTheme.Line);
            e.Graphics.DrawLine(line, 0, 0, 0, panel.Height);
        };

        // ── 1. 运动与寻路参数段 ──────────────────────────────
        var motionSection = new SectionPanel("运动与寻路配置")
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0),
        };

        var motionFlow = new FlowLayoutPanel
        {
            Dock = DockStyle.Fill,
            FlowDirection = FlowDirection.TopDown,
            WrapContents = false,
            BackColor = Color.Transparent,
            Padding = new Padding(0),
        };

        // 速度与加速度行
        var speedAccelRow = new FlowLayoutPanel
        {
            Size = new Size(456, 34),
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
            Margin = new Padding(0, 0, 0, 2),
        };

        var speedCaption = new Label { Text = "速度", ForeColor = UiTheme.Muted, AutoSize = true, Margin = new Padding(0, 5, 4, 0), Font = new Font("Microsoft YaHei UI", 10f) };
        ConfigureDecimal(_speedInput, (decimal)Robot.DefaultMaxSpeed, 0.1m, 20m, 0.5m);
        _speedInput.Width = 74;
        _speedInput.Margin = new Padding(0, 1, 2, 0);
        _speedInput.ValueChanged += (_, _) => ApplySpeed();
        var speedUnit = new Label { Text = "m/s", ForeColor = UiTheme.Muted, AutoSize = true, Margin = new Padding(0, 5, 18, 0), Font = new Font("Microsoft YaHei UI", 10f) };

        var accelCaption = new Label { Text = "加速度", ForeColor = UiTheme.Muted, AutoSize = true, Margin = new Padding(0, 5, 4, 0), Font = new Font("Microsoft YaHei UI", 10f) };
        ConfigureDecimal(_accelInput, (decimal)Robot.DefaultAcceleration, 0.1m, 20m, 0.1m);
        _accelInput.Width = 74;
        _accelInput.Margin = new Padding(0, 1, 2, 0);
        _accelInput.ValueChanged += (_, _) => ApplyAcceleration();
        var accelUnit = new Label { Text = "m/s²", ForeColor = UiTheme.Muted, AutoSize = true, Margin = new Padding(0, 5, 0, 0), Font = new Font("Microsoft YaHei UI", 10f) };

        speedAccelRow.Controls.AddRange(new Control[] { speedCaption, _speedInput, speedUnit, accelCaption, _accelInput, accelUnit });

        // 寻路算法下拉行
        var algoRow = new FlowLayoutPanel
        {
            Size = new Size(456, 34),
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
            Margin = new Padding(0, 0, 0, 2),
        };

        var algoCaption = new Label { Text = "算法", ForeColor = UiTheme.Muted, AutoSize = true, Margin = new Padding(0, 5, 8, 0), Font = new Font("Microsoft YaHei UI", 10f) };
        _algorithmInput.DropDownStyle = ComboBoxStyle.DropDownList;
        _algorithmInput.Width = 320;
        _algorithmInput.FlatStyle = FlatStyle.Flat;
        _algorithmInput.BackColor = UiTheme.Sunken;
        _algorithmInput.ForeColor = UiTheme.Text;
        _algorithmInput.Font = new Font("Microsoft YaHei UI", 10f);
        _algorithmInput.Margin = new Padding(0, 1, 0, 0);

        if (_algorithmInput.Items.Count == 0)
        {
            _algorithmInput.Items.AddRange(new object[]
            {
                new PathfinderChoice(new AStarPathfinder(), "A* 寻路"),
                new PathfinderChoice(new DijkstraPathfinder(), "迪杰斯特拉寻路"),
                new PathfinderChoice(() => CreateTimedFinder(new OrientedAStarPathfinder()), "A* 时间最优"),
                new PathfinderChoice(() => CreateTimedFinder(new OrientedDijkstraPathfinder()), "迪杰斯特拉时间最优"),
            });
            _algorithmInput.SelectedIndex = 3;
            _algorithmInput.SelectedIndexChanged += (_, _) => OnAlgorithmChanged();
        }
        algoRow.Controls.AddRange(new Control[] { algoCaption, _algorithmInput });

        // 快捷导航按钮行（导航右上角 + 回到起点）
        var navRow = new FlowLayoutPanel
        {
            Size = new Size(456, 38),
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
            Margin = new Padding(0, 0, 0, 2),
        };

        var navigateButton = CreateButton("🎯 导航右上角", UiTheme.AccentOrange, primary: true);
        navigateButton.Size = new Size(155, 34);
        navigateButton.Margin = new Padding(0, 0, 12, 0);
        navigateButton.Click += (_, _) => NavigateToTopRight();

        var resetButton = CreateButton("🔄 回到起点", UiTheme.Text, primary: false);
        resetButton.Size = new Size(130, 34);
        resetButton.Margin = new Padding(0, 0, 0, 0);
        resetButton.Click += (_, _) => ResetRobot();

        navRow.Controls.AddRange(new Control[] { navigateButton, resetButton });

        // 视图开关行
        var viewRow = new FlowLayoutPanel
        {
            Size = new Size(456, 32),
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
        };

        var routeCheck = new CheckBox
        {
            Text = "显示路径",
            Checked = false,
            ForeColor = UiTheme.Text,
            AutoSize = true,
            FlatStyle = FlatStyle.Flat,
            Font = new Font("Microsoft YaHei UI", 10f),
            Margin = new Padding(0, 4, 14, 0),
        };
        routeCheck.CheckedChanged += (_, _) => _gridView.SetRouteVisible(routeCheck.Checked);

        var clearanceCheck = new CheckBox
        {
            Text = "安全包络",
            ForeColor = UiTheme.Text,
            AutoSize = true,
            FlatStyle = FlatStyle.Flat,
            Font = new Font("Microsoft YaHei UI", 10f),
            Margin = new Padding(0, 4, 14, 0),
        };
        clearanceCheck.CheckedChanged += (_, _) => _gridView.SetClearanceVisible(clearanceCheck.Checked);

        var resetViewButton = CreateButton("重置视图", UiTheme.Muted);
        resetViewButton.Size = new Size(96, 30);
        resetViewButton.Margin = new Padding(0, 0, 0, 0);
        resetViewButton.Click += (_, _) => { _gridView.ResetView(); _gridView.Focus(); };

        viewRow.Controls.AddRange(new Control[] { routeCheck, clearanceCheck, resetViewButton });

        motionFlow.Controls.AddRange(new Control[] { speedAccelRow, algoRow, navRow, viewRow });
        motionSection.Controls.Add(motionFlow);

        // ── 2. 车队调度控制段 ──────────────────────────────
        var fleetControlSection = new SectionPanel("车队调度控制")
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0),
        };

        var fleetControlFlow = new FlowLayoutPanel
        {
            Dock = DockStyle.Fill,
            FlowDirection = FlowDirection.TopDown,
            WrapContents = false,
            BackColor = Color.Transparent,
            Padding = new Padding(0),
        };

        var fleetRow1 = new FlowLayoutPanel
        {
            Size = new Size(456, 34),
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
            Margin = new Padding(0, 0, 0, 2),
        };

        _multiRoamCheck.Text = "多机随机跑";
        _multiRoamCheck.ForeColor = UiTheme.Text;
        _multiRoamCheck.AutoSize = true;
        _multiRoamCheck.FlatStyle = FlatStyle.Flat;
        _multiRoamCheck.Font = new Font("Microsoft YaHei UI", 10f);
        _multiRoamCheck.Margin = new Padding(0, 4, 10, 0);
        _multiRoamCheck.CheckedChanged += (_, _) => OnMultiRoamToggled();

        var countCaption = new Label { Text = "台数", ForeColor = UiTheme.Muted, AutoSize = true, Margin = new Padding(0, 5, 4, 0), Font = new Font("Microsoft YaHei UI", 10f) };
        _robotCountInput.Minimum = 2;
        _robotCountInput.Maximum = MaxRobotCount;
        _robotCountInput.Value = 2;
        _robotCountInput.Width = 65;
        _robotCountInput.Font = new Font("Microsoft YaHei UI", 10f);
        _robotCountInput.BackColor = UiTheme.Sunken;
        _robotCountInput.ForeColor = UiTheme.Text;
        _robotCountInput.BorderStyle = BorderStyle.FixedSingle;
        _robotCountInput.Margin = new Padding(0, 1, 12, 0);

        _applyFleetButton.Text = "应用车队";
        _applyFleetButton.Size = new Size(105, 30);
        _applyFleetButton.FlatStyle = FlatStyle.Flat;
        _applyFleetButton.BackColor = Color.FromArgb(0xE8, 0xF4, 0xFF);
        _applyFleetButton.ForeColor = UiTheme.AccentBlue;
        _applyFleetButton.Font = new Font("Microsoft YaHei UI", 9.5f, FontStyle.Bold);
        _applyFleetButton.FlatAppearance.BorderColor = UiTheme.AccentBlue;
        _applyFleetButton.Margin = new Padding(0, 0, 0, 0);
        _applyFleetButton.Click += (_, _) => ApplyFleet();

        fleetRow1.Controls.AddRange(new Control[] { _multiRoamCheck, countCaption, _robotCountInput, _applyFleetButton });

        var fleetRow2 = new FlowLayoutPanel
        {
            Size = new Size(456, 36),
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
        };

        _addRobotButton.Text = "＋ 添加机器人";
        _addRobotButton.FlatStyle = FlatStyle.Flat;
        _addRobotButton.BackColor = Color.FromArgb(0xE6, 0xF8, 0xF0);
        _addRobotButton.ForeColor = UiTheme.Success;
        _addRobotButton.Font = new Font("Microsoft YaHei UI", 9.5f, FontStyle.Bold);
        _addRobotButton.FlatAppearance.BorderColor = UiTheme.Success;
        _addRobotButton.Size = new Size(140, 32);
        _addRobotButton.Margin = new Padding(0, 0, 12, 0);
        _addRobotButton.Click += (_, _) => AddSingleRobot();

        _resumeButton.Text = "恢复导航";
        _resumeButton.Size = new Size(115, 32);
        _resumeButton.FlatStyle = FlatStyle.Flat;
        _resumeButton.BackColor = UiTheme.Button;
        _resumeButton.ForeColor = UiTheme.AccentBlue;
        _resumeButton.Font = new Font("Microsoft YaHei UI", 9.5f, FontStyle.Bold);
        _resumeButton.FlatAppearance.BorderColor = UiTheme.ButtonBorder;
        _resumeButton.Enabled = false;
        _resumeButton.Click += (_, _) => ResumeOrJoinDispatchSelectedRobot();

        fleetRow2.Controls.AddRange(new Control[] { _addRobotButton, _resumeButton });

        fleetControlFlow.Controls.AddRange(new Control[] { fleetRow1, fleetRow2 });
        fleetControlSection.Controls.Add(fleetControlFlow);

        // ── 3. 车队卡片列表段 ──────────────────────────────
        var fleetSection = new SectionPanel("车队列表")
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0),
        };

        _fleetHintLabel.AutoSize = false;
        _fleetHintLabel.ForeColor = UiTheme.Muted;
        _fleetHintLabel.Font = new Font("Microsoft YaHei UI", 9.5f);
        _fleetHintLabel.TextAlign = ContentAlignment.MiddleLeft;
        _fleetHintLabel.Dock = DockStyle.Bottom;
        _fleetHintLabel.Height = 22;

        var fleetBody = new Panel
        {
            Dock = DockStyle.Fill,
            BackColor = UiTheme.Panel,
            Padding = new Padding(0),
        };

        _cardList.Dock = DockStyle.Fill;
        _cardList.RobotSelected += (_, robot) => SelectRobot(robot);
        _cardList.RobotStartStopRequested += (_, robot) => ToggleRobotRunning(robot);
        _cardList.RobotDeleteRequested += (_, robot) => DeleteRobot(robot);

        fleetBody.Controls.Add(_cardList);
        fleetBody.Controls.Add(_fleetHintLabel);
        fleetSection.Controls.Add(fleetBody);

        // ── 4. 车队列表下方的实时调度与产能监控面板 ────────
        var monitorSection = new SectionPanel("调度与综合监控")
        {
            Dock = DockStyle.Fill,
            Margin = new Padding(0),
        };

        var monitorBox = new Panel
        {
            Dock = DockStyle.Fill,
            BackColor = UiTheme.Sunken,
            Padding = new Padding(6, 4, 6, 4),
            AutoScroll = false,
        };
        monitorBox.Paint += (_, e) =>
        {
            using var pen = new Pen(UiTheme.Line);
            e.Graphics.DrawRectangle(pen, 0, 0, monitorBox.Width - 1, monitorBox.Height - 1);
        };

        // 板块 1：核心产能
        var prodGroup = CreateMonitorGroup("产能", UiTheme.Success, _prodThroughputValue, _prodThroughputDetail);
        // 板块 2：机器人运行
        var robotGroup = CreateMonitorGroup("车辆", UiTheme.AccentBlue, _prodRobotStatusValue, _prodRobotTimeDetail);
        // 板块 3：任务周期
        var cycleGroup = CreateMonitorGroup("周期", UiTheme.AccentOrange, _prodCycleQuantiles, _prodCycleDetail);
        // 板块 4：交通调度
        var trafficGroup = CreateMonitorGroup("交通", Color.FromArgb(0x60, 0x62, 0x66), _prodTrafficWait, _prodTrafficDetail);

        monitorBox.Controls.Add(trafficGroup);
        monitorBox.Controls.Add(cycleGroup);
        monitorBox.Controls.Add(robotGroup);
        monitorBox.Controls.Add(prodGroup);
        monitorSection.Controls.Add(monitorBox);

        // ── 5. 贴在最下方的极简提示 ────────────────────────
        var bottomTipLabel = new Label
        {
            Dock = DockStyle.Fill,
            Text = "提示：W/A/S/D 方向键行驶 · 单击空白设目的地 · 滚轮缩放",
            ForeColor = Color.FromArgb(0x90, 0x93, 0x99),
            Font = new Font("Microsoft YaHei UI", 9.5f),
            TextAlign = ContentAlignment.MiddleCenter,
            BackColor = Color.Transparent,
            Margin = new Padding(0),
        };

        // 采用 TableLayoutPanel 严格分区：运动(225) + 车队控制(146) + 车队卡片(100%) + 综合监控(296) + 底部提示(24)
        var layout = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 5,
            BackColor = UiTheme.Panel,
            Padding = new Padding(0),
        };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 225f)); // 运动与寻路
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 146f)); // 车队控制
        layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100f));  // 车队卡片列表（可滚动）
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 296f)); // 调度与综合监控（四大独立板块）
        layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 24f));  // 最下方贴边微型操作提示

        layout.Controls.Add(motionSection, 0, 0);
        layout.Controls.Add(fleetControlSection, 0, 1);
        layout.Controls.Add(fleetSection, 0, 2);
        layout.Controls.Add(monitorSection, 0, 3);
        layout.Controls.Add(bottomTipLabel, 0, 4);

        panel.Controls.Add(layout);
        return panel;
    }

    /// <summary>
    /// 构建底部状态栏。三个标签的分工见各自字段注释；
    /// 具体文字内容由 <see cref="UpdateStatus"/> 每帧刷新。
    /// </summary>
    private StatusStrip BuildStatusStrip()
    {
        UpdateMapLabel();
        _mapLabel.ForeColor = UiTheme.Muted;
        _robotLabel.ForeColor = UiTheme.Muted;
        _pathLabel.ForeColor = UiTheme.AccentYellow;

        var status = new StatusStrip
        {
            SizingGrip = false,
            BackColor = Color.FromArgb(0xF7, 0xF8, 0xFA),
            Padding = new Padding(10, 4, 10, 4),
            Font = new Font("Microsoft YaHei UI", 10f),
        };
        status.Items.Add(_mapLabel);
        status.Items.Add(_pathLabel);
        status.Items.Add(_fleetLabel);
        status.Items.Add(_statLabel);
        status.Items.Add(_robotLabel);
        return status;
    }

    /// <summary>
    /// 刷新状态栏的地图信息（尺寸、格距、障碍数、车体尺寸、来源文件）。
    /// <para>
    /// 抽成方法而不是写在 <see cref="BuildStatusStrip"/> 里，是因为载入地图后这些数字
    /// 全部会变。<b>状态栏是用户判断「地图真的换了没有」的第一现场</b>，
    /// 只在构造时算一次会让它长期显示旧地图的尺寸。
    /// </para>
    /// </summary>
    private void UpdateMapLabel()
    {
        var spec = _robot.PhysicalSpec;
        var source = _mapFilePath is null ? "未保存" : Path.GetFileName(_mapFilePath);

        _mapLabel.Text = $"地图 {_mapName} · {_grid.Columns}×{_grid.Rows} · 每格 {_grid.CellMeters:F2} m · 障碍 {_map.BlockedCount} 格"
            + $" · 车体 {spec.BodyLengthMeters * 1000:F0}×{spec.BodyWidthMeters * 1000:F0} mm"
            + $"（实机 {RobotPhysicalSpec.RealBodyLengthMeters * 1000:F0}×{RobotPhysicalSpec.RealBodyWidthMeters * 1000:F0} mm × {spec.Scale:P1}）"
            + $" · {source}";
    }

    /// <summary>
    /// 把一个 <see cref="NumericUpDown"/> 配置成统一风格的十进制输入框。
    /// 抽出来是因为速度和加速度两个框的样式必须完全一致，逐行复制以后很容易改漏。
    /// </summary>
    /// <param name="input">目标控件。</param>
    /// <param name="value">初始值。</param>
    /// <param name="minimum">允许的最小值，防止用户输入 0 或负数导致除零/倒车。</param>
    /// <param name="maximum">允许的最大值，避免填出离谱数字把机器人甩到地图外。</param>
    /// <param name="increment">点上下箭头时的步进量。</param>
    private static void ConfigureDecimal(
        NumericUpDown input,
        decimal value,
        decimal minimum,
        decimal maximum,
        decimal increment)
    {
        input.DecimalPlaces = 1;
        input.Minimum = minimum;
        input.Maximum = maximum;
        input.Increment = increment;
        input.Value = value;
        input.Width = 84;
        input.Font = new Font("Microsoft YaHei UI", 10.5f);
        input.BackColor = UiTheme.Sunken;
        input.ForeColor = UiTheme.Text;
        input.BorderStyle = BorderStyle.FixedSingle;
    }

    /// <summary>
    /// 创建高对比度、清晰可见、有充裕文字安全边距的现代化按钮。
    /// <paramref name="primary"/> 为真时用实心橙色底白色粗体字（主操作，参考图 RCS-Lite 风格），
    /// 否则用纯白底高对比灰边框（次级操作），杜绝透明或与背景融成一团。
    /// </summary>
    private static Button CreateButton(string text, Color accent, bool primary = false)
    {
        var font = new Font("Microsoft YaHei UI", 10.5f, primary ? FontStyle.Bold : FontStyle.Regular);
        var measured = TextRenderer.MeasureText(text, font);
        var width = Math.Max(measured.Width + 32, text.Length > 3 ? 120 : 76);
        var height = Math.Max(36, measured.Height + 14);

        var button = new Button
        {
            Text = text,
            Size = new Size(width, height),
            FlatStyle = FlatStyle.Flat,
            BackColor = primary ? accent : UiTheme.Button,
            ForeColor = primary ? Color.White : UiTheme.Text,
            Font = font,
            Cursor = Cursors.Hand,
        };
        button.FlatAppearance.BorderColor = primary ? accent : UiTheme.ButtonBorder;
        button.FlatAppearance.BorderSize = 1;
        button.FlatAppearance.MouseOverBackColor = primary
            ? ControlPaint.Light(accent, 0.15f)
            : Color.FromArgb(0xF2, 0xF4, 0xF7);
        return button;
    }

    /// <summary>
    /// 把输入框的数值写给机器人。属性写入是线程安全的，
    /// 仿真线程下一帧就会用新值，所以拖动数字能实时看到起步、刹停的手感变化。
    /// 多机模式下同步写给全部车队成员。
    /// </summary>
    private void ApplySpeed()
    {
        _robot.MaxSpeed = (double)_speedInput.Value;
        foreach (var robot in _fleetRobots)
        {
            robot.MaxSpeed = (double)_speedInput.Value;
        }
    }

    /// <summary>同上，把加速度写给机器人（含车队）。</summary>
    private void ApplyAcceleration()
    {
        _robot.Acceleration = (double)_accelInput.Value;
        foreach (var robot in _fleetRobots)
        {
            robot.Acceleration = (double)_accelInput.Value;
        }
    }

    /// <summary>
    /// 构造一个「按时间规划」的寻路器：把朝向感知算法包进通用接口。
    /// <para>
    /// <b>为什么成本模型用工厂而不是直接传实例？</b>
    /// 因为最高速度与加速度在界面上是可实时调整的。若这里把当前值固化进模型，
    /// 用户改完速度后寻路仍在用旧参数——而两者的不一致<b>不会报错</b>，
    /// 只会让“预计 5.9 秒”和实际跑出来的时间慢慢脱节。
    /// </para>
    /// <para>
    /// 起始朝向先给一个占位值（朝东）。真正的值由 <see cref="Robot.PlanLocked"/> 与
    /// <see cref="DestinationPlanner.PlanToCell"/> 在每次规划前写入。
    /// </para>
    /// </summary>
    private IPathfinder CreateTimedFinder(IOrientedPathfinder inner)
        => OrientedPathfinderAdapter.Create(
            inner,
            _grid,
            _robot.PhysicalSpec,
            _robot.MaxSpeed,
            _robot.Acceleration);

    /// <summary>
    /// 把下拉框选中的算法交给机器人与规划器，并在已有目的地时立即重算。
    /// <para>
    /// 这里体现依赖倒置的实际价值：界面只把 <see cref="IPathfinder"/> 这个抽象塞进去，
    /// 机器人内部完全不知道来的是 A*、Dijkstra，还是把朝向感知算法包了一层的适配器。
    /// <summary>
    /// 获取当前下拉框所选算法的全新独立实例；若未选择则回退到默认的时间最优迪杰斯特拉。
    /// </summary>
    private IPathfinder CreateCurrentSelectedPathfinder()
    {
        if (_algorithmInput.SelectedItem is PathfinderChoice choice)
        {
            return choice.CreateFinder();
        }

        return CreateTimedFinder(new OrientedDijkstraPathfinder());
    }

    /// <summary>
    /// 统一应用寻路算法：把界面下拉框里的算法同步给当前机器人与规划器。
    /// <para>
    /// 注意 <see cref="_planner"/> 也要换：它是真正执行"合法性检查 + 寻路"的对象。
    /// 只换机器人而不换规划器，就会变成"用 A* 校验、用 Dijkstra 行驶"这种半截切换。
    /// </para>
    /// </summary>
    private void ApplyPathfinder()
    {
        if (_algorithmInput.SelectedItem is not PathfinderChoice choice)
        {
            return;
        }

        // 每次切换都重新构造：时间寻路的成本模型要吃到当前的实时速度与加速度。
        var finder = choice.CreateFinder();

        _robot.Pathfinder = finder;
        _planner = new DestinationPlanner(_map, finder);

        // 多机模式：全部车队成员同步换算法，为每台车赋予独立的算法实例，点击任一台重规划口径一致。
        foreach (var robot in _fleetRobots)
        {
            robot.Pathfinder = choice.CreateFinder();
        }
    }

    /// <summary>
    /// 地图单击入口：先做机器人命中判定——点到某台车上即选中它
    /// （键盘控制对象切换，不设目的地）；点空白格才给当前选中车设目的地。
    /// 命中判定放 MainForm 而不是控件里，因为只有这里认识全部机器人实例。
    /// <para>
    /// <b>判据是屏幕距离而不是格子相等</b>：手动驾驶的车常常停在格间任意一点，
    /// 甚至跨在两格之间，用 <c>CurrentCell</c> 相等去判会漏点（明明车就在光标下，
    /// 却因为取整落到邻格而设了目的地）。这里用车体屏幕尺寸做半径，命中手感与
    /// 「点到这台车」一致；半径取外接半对角线，保证车头车尾都在可点范围内。
    /// </para>
    /// </summary>
    /// <param name="args">点击事件数据。</param>
    private void HandleMapClicked(DestinationPickedEventArgs args)
    {
        // 单车模式只有一个控制对象，点车没有「切换」可言——保持原有的「设目的地」语义，
        // 否则点在车上会什么都不做，用户会以为程序卡了。
        var hit = EnumerateRobots().Skip(1).Any() ? HitTestRobot(args.Screen) : null;
        if (hit is not null)
        {
            SelectRobot(hit);
            _pathLabel.ForeColor = UiTheme.AccentBlue;
            _pathLabel.Text = $"已选中 R{hit.Id:00}（键盘控制对象）";
            RefreshRobot();
            _gridView.Focus();
            return;
        }

        HandleDestinationPicked(args);
    }

    /// <summary>
    /// 屏幕坐标命中哪台车：取车体半径内最近的一台（多车叠靠时优先点中最近的那台）。
    /// 无命中返回 null，交由上层按「设目的地」处理。
    /// </summary>
    private IRobot? HitTestRobot(Point screen)
    {
        var viewport = _gridView.Viewport;
        var spec = _robot.PhysicalSpec;

        // 车体半径换成像素：半对角线 + 4px 容差，让车身边缘外一点点也能点中。
        var radiusMeters = (Math.Sqrt((spec.BodyLengthMeters * spec.BodyLengthMeters)
            + (spec.BodyWidthMeters * spec.BodyWidthMeters)) / 2d) + 0.06;
        var radiusPixels = (radiusMeters * viewport.PixelsPerMeter) + 4d;

        IRobot? best = null;
        var bestDistance = double.MaxValue;

        foreach (var robot in EnumerateRobots())
        {
            var snapshot = robot.Snapshot;
            var center = viewport.WorldToScreen(new PointF((float)snapshot.XMeters, (float)snapshot.YMeters));
            var dx = center.X - screen.X;
            var dy = center.Y - screen.Y;
            var distance = Math.Sqrt((dx * dx) + (dy * dy));

            if (distance <= radiusPixels && distance < bestDistance)
            {
                best = robot;
                bestDistance = distance;
            }
        }

        return best;
    }

    /// <summary>
    /// 枚举当前存在的全部机器人：多机模式取车队，单车模式只有 R01。
    /// 点选命中与快照采集共用它，避免两处各写一套「单车/多机」分支。
    /// </summary>
    private IReadOnlyList<IRobot> EnumerateRobots()
        => _traffic is not null && _fleetRobots.Count > 0 ? _fleetRobots : new[] { _robot };

    /// <summary>
    /// 添加一台机器人：分配唯一编号 → 配置参数 → 引擎注册 → 协调器注册 → 加入 UI 列表。
    /// <para>
    /// <b>每次点击只加一台</b>：与「台数 + 应用车队」的整队装配逻辑完全分离，
    /// 不读取也不修改台数输入框。上限为 <see cref="MaxRobotCount"/>，达到后
    /// 在列表下方就地提示，不再重复构造对象。
    /// </para>
    /// <para>
    /// 若仍处于单车模式，会先建立交通协调器并挂载到引擎——单台车不需要协调，
    /// 但一旦有第二台车，车×车预约与限速就必须存在，否则两车会直接重叠。
    /// </para>
    /// </summary>
    private void AddSingleRobot()
    {
        var current = EnumerateRobots();
        if (current.Count >= MaxRobotCount)
        {
            _pathLabel.ForeColor = UiTheme.Alert;
            _pathLabel.Text = $"机器人数量已达上限（{MaxRobotCount} 台）";
            UpdateFleetHint();
            return;
        }

        EnsureMultiMode();

        var nextId = _fleetRobots.Count == 0 ? _robot.Id + 1 : _fleetRobots.Max(r => r.Id) + 1;
        var used = new HashSet<GridPoint>(_fleetRobots.Select(r => r.CurrentCell));
        var start = PickSpawnCell(used, new Random(nextId * 7919));
        if (start is null)
        {
            _pathLabel.ForeColor = UiTheme.Alert;
            _pathLabel.Text = "暂无可用的空闲工作台（有车正在作业或正驶入），请稍后再添加";
            UpdateFleetHint();
            return;
        }

        var spawnWs = WarehouseLayout.FindWorkstation(start.Value);
        var initialDir = spawnWs?.IsRightSide == true ? GridDirection.West : GridDirection.East;
        var robot = new Robot(nextId, _grid, start.Value, initialDir);
        robot.SetObstacleMap(_map);
        robot.MaxSpeed = (double)_speedInput.Value;
        robot.Acceleration = (double)_accelInput.Value;
        robot.Pathfinder = CreateCurrentSelectedPathfinder();

        _engine.Register(robot);
        _traffic!.Register(robot).RoamEnabled = true;
        _fleetRobots.Add(robot);

        _pathLabel.ForeColor = UiTheme.Success;
        _pathLabel.Text = $"已添加 R{robot.Id:00} @ ({start.Value.Column},{start.Value.Row})";
        SyncRobotCountInput();
        RefreshRobot();
        _gridView.Focus();
    }

    /// <summary>
    /// 确保进入多机模式：未启用时建立协调器并注册现有全部机器人。
    /// <para>
    /// <b>必须抑制勾选框回调</b>：<c>_multiRoamCheck.Checked = true</c> 会触发
    /// <see cref="OnMultiRoamToggled"/> → <see cref="ApplyFleet"/>，而 ApplyFleet 会按
    /// 台数输入框一次性把车队补到那个数字——「点一次添加机器人却加了 N 台」
    /// 的根因就在这里。进入多机模式只应挂上协调器，不该替你整队重建。
    /// </para>
    /// </summary>
    private void EnsureMultiMode()
    {
        if (_traffic is not null)
        {
            if (_fleetRobots.Count == 0)
            {
                _fleetRobots.Add(_robot);
            }

            return;
        }

        _wesWorkflowSource ??= new WesWorkflowTaskSource(_grid, _map) { RoamAllowed = false };
        _traffic = new TrafficCoordinator(_grid, _map)
        {
            RoamEnabled = true,
            OneWayFlowEnabled = false,
            TaskSource = _wesWorkflowSource
        };
        _engine.Traffic = _traffic;

        if (_fleetRobots.Count == 0)
        {
            _fleetRobots.Add(_robot);
        }

        foreach (var robot in _fleetRobots)
        {
            _traffic.Register(robot).RoamEnabled = true;
        }

        _suppressMultiToggle = true;
        _multiRoamCheck.Checked = false;
        _suppressMultiToggle = false;
    }

    /// <summary>把台数输入框同步到当前实际台数（逐台添加后让两个口径不再对不上）。</summary>
    private void SyncRobotCountInput()
    {
        var count = EnumerateRobots().Count;
        var clamped = Math.Clamp(count, (int)_robotCountInput.Minimum, (int)_robotCountInput.Maximum);
        if (_robotCountInput.Value != clamped)
        {
            _robotCountInput.Value = clamped;
        }
    }

    /// <summary>刷新列表下方容量提示：正常显示「当前 N / 80」，满员时给出全量提示。</summary>
    private void UpdateFleetHint()
    {
        var count = EnumerateRobots().Count;
        if (count >= MaxRobotCount)
        {
            _fleetHintLabel.ForeColor = UiTheme.Alert;
            _fleetHintLabel.Text = $"机器人数量已达到上限（{MaxRobotCount} 台）";
            _addRobotButton.Enabled = false;
        }
        else
        {
            _fleetHintLabel.ForeColor = UiTheme.Muted;
            _fleetHintLabel.Text = $"共 {count} 台 · 上限 {MaxRobotCount}";
            _addRobotButton.Enabled = true;
        }
    }

    /// <summary>
    /// 单台启停：复用 <see cref="SimulationEngine.StartRobot"/> / <see cref="SimulationEngine.StopRobot"/>。
    /// 停止只冻结该车运动并保留其真实空间占用，其他机器人照常运行。
    /// </summary>
    private void ToggleRobotRunning(IRobot robot)
    {
        if (robot.IsStopped)
        {
            _engine.StartRobot(robot.Id);
            _pathLabel.ForeColor = UiTheme.Success;
            _pathLabel.Text = $"R{robot.Id:00} 已启动";
        }
        else
        {
            _engine.StopRobot(robot.Id);
            _pathLabel.ForeColor = UiTheme.AccentYellow;
            _pathLabel.Text = $"R{robot.Id:00} 已停止（保留空间占用，其他车绕行）";
        }

        RefreshRobot();
        _gridView.Focus();
    }

    /// <summary>
    /// 删除一台机器人：停止运动 → 清理协调器预约与关联状态 → 从引擎注销 → 从 UI 列表移除。
    /// <para>
    /// <b>至少保留一台</b>：单车模式是本程序的基线场景，全部删空会让画布与状态栏失去主体；
    /// 删除到只剩一台时自动退回单车模式（协调器卸载、被删车的完成任务数归档）。
    /// </para>
    /// </summary>
    private void DeleteRobot(IRobot robot)
    {
        // R01 是单车基线：车体规格、复位起点、状态栏地图信息都以它为真源，
        // 删掉它会让「单车模式」失去主体，因此只允许删除后加的车。
        if (ReferenceEquals(robot, _robot))
        {
            _pathLabel.ForeColor = UiTheme.Alert;
            _pathLabel.Text = "R01 是基线机器人，不能删除（其他车可删）";
            return;
        }

        var all = EnumerateRobots();
        if (all.Count <= 1)
        {
            _pathLabel.ForeColor = UiTheme.Alert;
            _pathLabel.Text = "至少保留一台机器人";
            return;
        }

        _engine.StopRobot(robot.Id);
        robot.ResetRoute();
        _retiredCompletedTasks += robot.CompletedTaskCount;
        _traffic?.Unregister(robot.Id);
        _engine.Unregister(robot.Id);
        _fleetRobots.Remove(robot);

        if (!ReferenceEquals(robot, _robot))
        {
            robot.Dispose();
        }

        // 选中对象被删：切到剩余的第一台。
        if (ReferenceEquals(_selectedRobot, robot))
        {
            _selectedRobot = _fleetRobots.FirstOrDefault() ?? _robot;
            _goalCell = null;
            _gridView.SetGoal(null);
        }

        // 只剩一台：退回单车模式（单台车没有车×车冲突，协调器不再需要）。
        // 勾选框的同步用抑制标志完成，不能让它触发 TeardownFleet——那会把
        // 用户保留的那台车也一并销毁。
        if (_fleetRobots.Count == 1)
        {
            _traffic = null;
            _engine.Traffic = null;
            _suppressMultiToggle = true;
            _multiRoamCheck.Checked = false;
            _multiRoamCheck.Text = "多机随机跑";
            _suppressMultiToggle = false;
        }

        _pathLabel.ForeColor = UiTheme.Alert;
        _pathLabel.Text = $"已删除 R{robot.Id:00}（预约与状态已清理）";
        SyncRobotCountInput();
        RefreshRobot();
        _gridView.Focus();
    }

    /// <summary>
    /// 给当前选中的机器人设定目的地（用户点击空白格的完整流程，对应课题的七个步骤）。
    /// <list type="number">
    ///   <item>点击 —— 由控件转发过来，已含屏幕坐标与格子。</item>
    ///   <item>屏幕坐标转网格坐标 —— 控件已用 <c>ScreenToCell</c> 完成。</item>
    ///   <item>检查合法性 —— <see cref="DestinationPlanner.PlanToCell"/> 内部完成。</item>
    ///   <item>调用 A* 计算路径 —— 同上，走当前选中的算法。</item>
    ///   <item>获取路径节点集合 —— 结果里的 <c>Path</c>。</item>
    ///   <item>按路径逐点移动 —— <see cref="Robot.NavigateAlong"/> 接管。</item>
    ///   <item>到达目标 —— 由定时器轮询 <see cref="Robot.Arrived"/> 判定。</item>
    /// </list>
    /// </summary>
    /// <param name="args">点击事件数据。</param>
    private void HandleDestinationPicked(DestinationPickedEventArgs args)
    {
        var robot = _selectedRobot;

        // 用"重规划起点格"作为寻路起点：行进中它是前方第一个未走到的格心，
        // 新路径从前方接上，不回退已走过的格心（Floor 当前格的格心可能已在身后，
        // 首步垂直时还会因跳过判据造出对角线段）。静止时它等于当前格。
        var from = robot.PlanningStartCell;

        // 朝向必须一并传入：时间代价寻路要靠它决定“起步前需不需要先转个弯”。
        // 几何寻路会忽略这个参数，因此传了也不会改变旧行为。
        var heading = Robot.DirectionFromRadians(robot.Snapshot.HeadingRadians);
        var request = _planner.PlanToCell(args.Cell, from, heading);

        if (!request.Accepted)
        {
            // 失败也要给出精确原因，并把状态栏染成告警色，
            // 让用户知道"我这一下点到了哪儿、为什么不行"。
            _pathLabel.ForeColor = UiTheme.Alert;
            _pathLabel.Text = request.Message;

            // 目标格不合法时清除旧的目标标记，避免残留的准星误导用户。
            _goalCell = null;
            _gridView.SetGoal(null);
            RefreshRobot();
            return;
        }

        _goalCell = request.Cell;
        _gridView.SetGoal(request.Cell);
        _gridView.SetRouteAlgorithm(robot.Pathfinder.Name);

        // 第 6 步：把算好的路径直接交给机器人，避免重复寻路导致"校验的路径"与"走的路径"不一致。
        robot.NavigateAlong(request.Path!);

        _pathLabel.ForeColor = UiTheme.AccentYellow;
        _pathLabel.Text = FormatSearchSummary(robot.Pathfinder, request.Cell, request.Path!);

        RefreshRobot();
        _gridView.Focus();
    }

    /// <summary>
    /// 把一次寻路结果格式化成状态栏文案。
    /// <para>
    /// <b>为什么必须集中到这一个方法？</b>因为「点击设目的地」和「按钮导航 / 切换算法重算」
    /// 是两条不同的入口，最初各自拼了一句话，于是同一个状态栏出现了两种格式：
    /// 点击显示「目标 (x,y)：N 个节点，代价 M 格」，按钮显示「代价 M 格 · 扩展 N 节点」。
    /// 用户看到的就是「换个算法文案都变了」，误以为两个算法的输出结构不同。
    /// </para>
    /// <para>
    /// 统一之后格式固定为「算法 · 目标 · 代价 · 扩展 · 耗时」，
    /// 两种算法之间只有<b>数字</b>不同，这才能在并排对比时一眼看出差异：
    /// 代价（最短路径长度）应当完全相同，扩展节点数应当 A* 明显更少。
    /// </para>
    /// <para>
    /// <b>扩展数的单位必须统一成「格」。</b>几何寻路的节点就是一个格子，
    /// 而朝向感知寻路的节点是「格子 × 朝向」，一个格子可能贡献 4 个状态。
    /// 曾经两者都直接打印 <c>VisitedCount</c>，结果同一张 30×30 地图上
    /// 出现「扩展 524」与「扩展 996」并列，看上去像“时间算法慢一倍”，
    /// 实际只是问的问题不一样。
    /// </para>
    /// <para>
    /// 统一口径用的是 <see cref="PathfindingResult.ExpandedCellEquivalents"/>，
    /// 它是搜索时<b>实测</b>的“展开过多少个不同格子”（同一格多个朝向只计一次），
    /// 不是把状态数除以 4 折算出来的。
    /// 折算公式看似合理，实际会给出“走了 58 格、扩展只有 24 格”这种物理上不可能的数字——
    /// 因为它假定每格都展开全部 4 个朝向，而 A* 靠启发函数直冲目标，
    /// 大量格子只展开 1~2 个朝向。
    /// </para>
    /// </summary>
    /// <param name="finder">产生该结果的算法，用于显示名称。</param>
    /// <param name="goal">寻路目标格。</param>
    /// <param name="result">寻路结果。</param>
    private static string FormatSearchSummary(IPathfinder finder, GridPoint goal, PathfindingResult result)
    {
        if (!result.Found)
        {
            return $"{finder.Name} · 目标({goal.Column},{goal.Row}) · 不可达";
        }

        // 两种代价口径分开显示。按格数寻路报不了秒数（那需要转弯信息），
        // 硬报一个“用距离除速度”的估算会与实际执行差好几倍，属于捏造数据。
        var costText = result.CostSeconds is { } seconds
            ? $"预计 {seconds:F1} s · 走 {result.Cost:F0} 格 · 转 {result.TurnCount} 次"
            : $"代价 {result.Cost:F0} 格";

        // 扩展数统一报「格」。几何版实测格数恒等于状态数，两种算法直接读同一个属性即可。
        // 括号里保留原始状态数，便于核对朝向维度确实带来了更多状态，
        // 而不是把状态数当成格数报给用户。
        var expandText = result.StatesPerCell <= 1
            ? $"扩展 {result.ExpandedCellEquivalents} 格"
            : $"扩展 {result.ExpandedCellEquivalents} 格（{result.VisitedCount} 状态）";

        return $"{finder.Name} · 目标({goal.Column},{goal.Row})"
            + $" · {costText}"
            + $" · {expandText}"
            + $" · {result.ElapsedMilliseconds:F1} ms";
    }

    /// <summary>
    /// 用户切换算法时触发：先套用新算法，再重算当前路径。
    /// <para>
    /// 「立即重算」是让两种算法可分辨的关键。如果只换掉机器人内部的算法对象而不重算，
    /// 屏幕上仍是上一次算法算出的旧路径，看的人会以为两者结果一样。
    /// 重算后路径会从机器人当前位置重新规划，配合不同配色就能直接看出差异。
    /// </para>
    /// </summary>
    private void OnAlgorithmChanged()
    {
        ApplyPathfinder();

        // 只在选中车已有目的地时重算；否则没什么可算的。
        if (_goalCell is { } goal)
        {
            NavigateTo(goal);
        }
    }

    /// <summary>课题目要求的主场景入口：让机器人从左下角自动寻路到右上角，途中绕开货架。</summary>
    private void NavigateToTopRight() => NavigateTo(new GridPoint(_grid.Columns - 1, 0));

    /// <summary>
    /// 让当前选中的机器人用当前选中的算法寻路到指定目标格，并把结果打到状态栏。
    /// <para>
    /// 状态栏里的「代价」与「扩展节点」是两个算法最直接的差异指标：
    /// 代价（最短路径长度）应当<b>完全相同</b>，而扩展节点数应当 A* 明显更少。
    /// 这两条加起来就回答了「两个算法区别在哪」。
    /// </para>
    /// </summary>
    /// <param name="goal">目标格。</param>
    private void NavigateTo(GridPoint goal)
    {
        var robot = _selectedRobot;
        _goalCell = goal;
        _gridView.SetGoal(goal);

        // 路径配色随算法变化，这样截图或演示时能一眼看出当前用的是哪个算法。
        _gridView.SetRouteAlgorithm(robot.Pathfinder.Name);

        var result = robot.NavigateTo(goal);

        // 与「点击设目的地」共用同一个格式化方法，保证两条入口的文案结构完全一致。
        _pathLabel.ForeColor = result.Found ? UiTheme.AccentYellow : UiTheme.Alert;
        _pathLabel.Text = FormatSearchSummary(robot.Pathfinder, goal, result);

        RefreshRobot();
        _gridView.Focus();
    }

    /// <summary>
    /// 显式恢复选中机器人挂起的导航任务，或将闲置/已到达小车一键重新接入调度集群。
    /// </summary>
    private void ResumeOrJoinDispatchSelectedRobot()
    {
        var robot = _selectedRobot;
        if (robot.HasSuspendedNavigation)
        {
            ResumeSelectedNavigation();
            return;
        }

        // 一键将闲置、已到达或脱离漫游的小车重新激活接入 WES 调度池
        EnsureMultiMode();
        if (_traffic is not null)
        {
            _traffic.RoamEnabled = true;
            var agent = _traffic.Agents.FirstOrDefault(a => a.Robot.Id == robot.Id);
            if (agent is not null)
            {
                agent.RoamEnabled = true;
                agent.Goal = null;
                agent.WaitSteps = 0;
                agent.YieldCooldownSteps = 0;
                agent.WaitRetreatOpponentId = 0;
            }
        }

        _goalCell = null;
        _gridView.SetGoal(null);
        _pathLabel.ForeColor = UiTheme.Success;
        _pathLabel.Text = $"R{robot.Id:00} 已重新接入调度集群（随时响应 WES 派单）";

        _gridView.Focus();
        RefreshRobot();
    }

    /// <summary>
    /// 显式恢复选中机器人挂起的导航任务（唯一恢复入口：手动结束不会自动续航）。
    /// <para>
    /// 车仍在滑行时 <see cref="IRobot.ResumeNavigation"/> 只登记请求、返回不可达，
    /// 等停稳才真正切自动——所以这里要把「已受理、停稳后恢复」与「没有可恢复任务」
    /// 两种情况分开提示，否则用户会以为按钮点了没反应。
    /// </para>
    /// </summary>
    private void ResumeSelectedNavigation()
    {
        var robot = _selectedRobot;
        var goal = robot.NavigationDestination;
        var pending = robot.HasSuspendedNavigation;
        var result = robot.ResumeNavigation();

        if (result.Found && goal is { } target)
        {
            _goalCell = target;
            _gridView.SetGoal(target);
            _pathLabel.ForeColor = UiTheme.AccentYellow;
            _pathLabel.Text = FormatSearchSummary(robot.Pathfinder, target, result);
        }
        else if (pending)
        {
            // 已受理但车还在动：任务保留，停稳后自动接上，不改变目标准星。
            _pathLabel.ForeColor = UiTheme.AccentYellow;
            _pathLabel.Text = "恢复导航已受理 · 停稳后自动接上";
        }
        else
        {
            _goalCell = null;
            _gridView.SetGoal(null);
            _pathLabel.ForeColor = UiTheme.Alert;
            _pathLabel.Text = "没有可恢复的导航任务";
        }

        _gridView.Focus();
        RefreshRobot();
    }

    /// <summary>把选中机器人放回左下角起点并清除目的地，便于反复演示。</summary>
    private void ResetRobot()
    {
        _selectedRobot.ResetTo(_homeCell, GridDirection.East);
        _goalCell = null;
        _gridView.SetGoal(null);
        _pathLabel.Text = string.Empty;
        _gridView.Focus();
        RefreshRobot();
    }

    /// <summary>
    /// UI 线程按 60FPS 抓取一次快照并交给视图重绘。
    /// <para>
    /// 关键点是 <c>var snapshot = _robot.Snapshot;</c> 只读<b>一次</b>。
    /// 之后的 <c>SetRobots</c> 和 <c>SetHighlightedRobot</c> 都用这同一个局部变量，
    /// 保证「画出来的位置」和「高亮的那台」来自同一时刻的同一份数据。
    /// 如果改用两次 <c>_robot.Snapshot</c>，两次之间仿真线程可能已经推进了一帧，
    /// 就会偶尔出现高亮跟图标对不上的瞬间闪烁。
    /// </para>
    /// </summary>
    private void RefreshRobot()
    {
        // 待出场车辆逐台投放：放在刷新之前，投放当帧就能把新车画出来。
        PumpSpawnQueue();

        var snapshots = CollectSnapshots();
        _gridView.SetRobots(snapshots);

        // 高亮 = 用户显式点选的小车：未点击前不默认高亮 R01，用户点击卡片或车辆后再显示高亮金色圈
        int? highlightId = _hasUserSelectedRobot ? _selectedRobot.Snapshot.Id : null;
        _gridView.SetHighlightedRobot(highlightId);

        // 准星目标：仅在用户手动点击地图设定目的地时高亮显示；自动发放任务和巡航时无需在地图上标出准星
        _gridView.SetGoal(_goalCell);

        // 卡片列表与画布同源同帧：都用这一份快照口径的机器人集合
        int selectedId = _hasUserSelectedRobot ? _selectedRobot.Id : 0;
        _cardList.Update(EnumerateRobots(), selectedId, new RobotCardContext(_simRunning, _simPaused));

        UpdateStatus();

        // gRPC 状态缓存：在 UI 线程顺带刷新，供后台 gRPC 线程无锁读取。
        // 放在 UDP 之前，两者读到的是同一帧状态。
        RefreshFleetTelemetryCache();

        // UDP 遥测：放在刷新末尾，确保读到的本帧状态与画面完全一致。
        // 内部按 200ms 节流，调用频率高（~62Hz）不会产生额外网络开销。
        _telemetryPublisher?.Tick();
    }

    /// <summary>
    /// 刷新状态栏文字。这里只做展示，不参与任何运动计算。
    /// <para>
    /// 用 <see cref="Robot.CurrentCell"/> 而不是自己拿 <c>XMeters / CellMeters</c> 现算，
    /// 是为了让「格」这个口径全程序只有一处定义：手动模式走底盘、自动模式按位置反推，
    /// 由 Robot 内部统一裁决，UI 不再重复实现一套取整逻辑。
    /// </para>
    /// <para>
    /// 「到达目标」的判定也在这里顺手完成 —— 它每秒被调用 60 次，
    /// 正好充当一个天然的轮询点，比另起一个定时器更省资源。
    /// </para>
    /// </summary>
    private void UpdateStatus()
    {
        var viewport = _gridView.Viewport;
        var selected = _selectedRobot;
        var snapshot = selected.Snapshot;
        var cell = selected.CurrentCell;

        _robotLabel.Text = $"缩放 {viewport.PixelsPerMeter:F1} px/m · 控制 R{selected.Id:00}"
            + (selected.HasSuspendedNavigation ? " · 导航已挂起（点「恢复导航」续跑）" : string.Empty);

        // 恢复按钮自适应状态：
        // 1. 若被键盘手动打断挂起：显示【恢复导航】（亮蓝），用于断点续跑；
        // 2. 若小车当前闲置待命或已到达：显示【接入调度】（翠绿），一键重新加入 WES 调度池；
        // 3. 若正在自动导航巡航中：按钮置灰不可用。
        var suspended = selected.HasSuspendedNavigation;
        var isIdleOrArrived = !selected.IsStopped && (selected.Arrived || selected.NavigationDestination is null);

        if (suspended)
        {
            _resumeButton.Enabled = true;
            _resumeButton.Text = "恢复导航";
            _resumeButton.ForeColor = UiTheme.AccentBlue;
        }
        else if (isIdleOrArrived)
        {
            _resumeButton.Enabled = true;
            _resumeButton.Text = "接入调度";
            _resumeButton.ForeColor = UiTheme.Success;
        }
        else
        {
            _resumeButton.Enabled = false;
            _resumeButton.Text = "调度运行中";
            _resumeButton.ForeColor = UiTheme.Muted;
        }

        // 多机状态：台数 + 最近仲裁事件 + 各车让行/限速原因摘要。
        if (_traffic is not null && _fleetRobots.Count > 0)
        {
            var waiting = 0;
            foreach (var agent in _traffic.Agents)
            {
                if (agent.LastReason is not null)
                {
                    waiting++;
                }
            }

            _fleetLabel.ForeColor = waiting > 0 ? UiTheme.AccentYellow : UiTheme.Success;
            _fleetLabel.Text = $"多机 {_fleetRobots.Count} 台 · 协调中 {waiting} 台"
                + (_traffic.LastArbitration is { } arb ? $" · {arb}" : string.Empty);
        }
        else
        {
            _fleetLabel.Text = string.Empty;
        }

        // 运行统计：全部派生自引擎/机器人/协调器真源，UI 不另存计数。
        UpdateStatistics();

        // 列表容量提示与「添加」按钮可用态同源刷新（满员时按钮置灰、提示就地说明原因）。
        UpdateFleetHint();

        // 到达目标：把状态栏寻路提示染绿，作为「任务完成」的轻量回执。
        // 只有手动指定目的地到达时才清空 _goalCell 准星，并将小车任务标记重置为待命状态，无缝融入 WES 自动派单
        if (_goalCell is not null && selected.Arrived && _simRunning && selected.Mode == RobotMode.Auto)
        {
            _pathLabel.ForeColor = UiTheme.Success;
            _goalCell = null; // 手动目的地到达后自动清除准星
            _gridView.SetGoal(null);

            if (_traffic?.Agents.FirstOrDefault(a => a.Robot.Id == selected.Id) is { } arrivedAgent)
            {
                arrivedAgent.Goal = null;
                arrivedAgent.RoamEnabled = true;
            }
        }

        // 同步右侧监控面板状态
        SyncSideStatus();
    }

    /// <summary>
    /// 将底部状态栏的寻路规划详细信息、交通协调事件以及车队统计实时同步到右侧监控面板。
    /// </summary>
    private void SyncSideStatus()
    {
        var pathText = string.IsNullOrWhiteSpace(_pathLabel.Text) ? "待命 · 点击地图空白格设定目标" : _pathLabel.Text;
        if (_sidePathStatus.Text != pathText)
        {
            _sidePathStatus.Text = pathText;
        }

        var pathColor = _pathLabel.ForeColor == UiTheme.AccentYellow ? Color.FromArgb(0xD9, 0x77, 0x06)
            : _pathLabel.ForeColor == UiTheme.Success ? Color.FromArgb(0x05, 0x96, 0x69)
            : _pathLabel.ForeColor == UiTheme.Alert ? Color.FromArgb(0xDC, 0x26, 0x26)
            : UiTheme.Text;

        if (_sidePathStatus.ForeColor != pathColor)
        {
            _sidePathStatus.ForeColor = pathColor;
        }

        var fleetText = string.IsNullOrWhiteSpace(_fleetLabel.Text) ? "单车模式 · 协调器未接入" : _fleetLabel.Text;
        if (_sideFleetStatus.Text != fleetText)
        {
            _sideFleetStatus.Text = fleetText;
        }

        var fleetColor = _fleetLabel.ForeColor == UiTheme.AccentYellow ? Color.FromArgb(0xD9, 0x77, 0x06)
            : _fleetLabel.ForeColor == UiTheme.Success ? Color.FromArgb(0x05, 0x96, 0x69)
            : UiTheme.Text;

        if (_sideFleetStatus.ForeColor != fleetColor)
        {
            _sideFleetStatus.ForeColor = fleetColor;
        }

        if (_sideStatStatus.Text != _statLabel.Text)
        {
            _sideStatStatus.Text = _statLabel.Text;
        }

        SyncProductionStatus();
    }

    /// <summary>
    /// 刷新右侧「产能」行：全队合计产能、周期与样本数。
    /// <para>
    /// <b>口径固定为全队合计。</b>产能 = 最近一段仿真时间内全队完成的周期数折算到每分钟，
    /// 分母是仿真时间而非墙钟——同一份代码在不同负载的机器上跑，墙钟产能会差好几倍，
    /// 而仿真产能可复现。人工诱导的显式任务不产生周期事件，因此天然不计入。
    /// </para>
    /// <para>
    /// <b>为什么样本不足时要显式说明而不是显示 0.0：</b>刚启动时 0.0 会被误读成
    /// 「系统产能为零」，而真实含义是「还没有足够样本来判断」。两者是完全不同的结论。
    /// </para>
    /// </summary>
    private static Panel CreateMonitorGroup(string tag, Color tagColor, Label primaryLabel, Label detailLabel)
    {
        var box = new Panel
        {
            Dock = DockStyle.Top,
            Height = 54,
            BackColor = Color.FromArgb(0xFB, 0xFC, 0xFD),
            Padding = new Padding(6, 4, 6, 3),
            Margin = new Padding(0, 0, 0, 4),
        };
        box.Paint += (_, e) =>
        {
            using var pen = new Pen(UiTheme.Line);
            e.Graphics.DrawRectangle(pen, 0, 0, box.Width - 1, box.Height - 1);
        };

        var row1 = new FlowLayoutPanel
        {
            Dock = DockStyle.Top,
            Height = 24,
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.Transparent,
            Margin = new Padding(0),
        };
        var badge = new Label
        {
            Text = tag,
            ForeColor = Color.White,
            BackColor = tagColor,
            Font = new Font("Microsoft YaHei UI", 9f, FontStyle.Bold),
            TextAlign = ContentAlignment.MiddleCenter,
            Size = new Size(42, 20),
            Margin = new Padding(0, 1, 8, 0),
        };
        primaryLabel.AutoSize = true;
        primaryLabel.Font = new Font("Microsoft YaHei UI", 11f, FontStyle.Bold);
        primaryLabel.ForeColor = UiTheme.Text;
        primaryLabel.Margin = new Padding(0, 0, 0, 0);
        row1.Controls.AddRange(new Control[] { badge, primaryLabel });

        detailLabel.Dock = DockStyle.Top;
        detailLabel.Height = 22;
        detailLabel.Font = new Font("Microsoft YaHei UI", 9.5f);
        detailLabel.ForeColor = UiTheme.Muted;
        detailLabel.Margin = new Padding(0, 1, 0, 0);
        detailLabel.TextAlign = ContentAlignment.MiddleLeft;

        box.Controls.Add(detailLabel);
        box.Controls.Add(row1);
        return box;
    }

    private void SyncProductionStatus()
    {
        if (_traffic is null)
        {
            _prodThroughputValue.Text = "单车模式 · 未接入调度统计";
            _prodThroughputValue.ForeColor = UiTheme.Muted;
            _prodThroughputDetail.Text = "启动多机车队后开始统计全队产能与指标";
            _prodRobotStatusValue.Text = "单机独立运行";
            _prodRobotTimeDetail.Text = "--";
            _prodCycleQuantiles.Text = "--";
            _prodCycleDetail.Text = "--";
            _prodTrafficWait.Text = "--";
            _prodTrafficDetail.Text = "--";
            return;
        }

        // 口径判定：业务单据与仿真动线双口径并存。
        // 1. 若业务有产出而仿真无产出 -> 以业务为主
        // 2. 若仿真有产出而业务无产出 -> 以仿真为主
        // 3. 若两者均有产出（混合运行） -> 汇总兼顾两方件数，绝不互相遮蔽
        // 4. 若两者均无产出 -> 默认看仿真，标签标明就绪，绝不虚假显示"(业务)"
        var business = _traffic.Production.Snapshot(ProductionCycleSource.Business);
        var simulated = _traffic.Production.Snapshot(ProductionCycleSource.Simulated);

        ProductionSnapshot snapshot;
        string sourceLabel;

        if (business.TotalCompleted > 0 && simulated.TotalCompleted == 0)
        {
            snapshot = business;
            sourceLabel = "业务工单";
        }
        else if (simulated.TotalCompleted > 0 && business.TotalCompleted == 0)
        {
            snapshot = simulated;
            sourceLabel = "仿真动线";
        }
        else if (business.TotalCompleted > 0 && simulated.TotalCompleted > 0)
        {
            snapshot = business.TotalCompleted >= simulated.TotalCompleted ? business : simulated;
            sourceLabel = $"业务{business.TotalCompleted}·仿真{simulated.TotalCompleted}";
        }
        else
        {
            snapshot = simulated;
            sourceLabel = _wesWorkflowSource is { PendingCount: > 0 } || _traffic.RoamEnabled ? "等待完成" : "就绪待命";
        }

        // 1. 核心产能
        if (snapshot.IsSampling)
        {
            _prodThroughputValue.Text = $"采样中 (已运行 {snapshot.ElapsedSimSeconds:F0}s / 60s)";
            _prodThroughputValue.ForeColor = UiTheme.AccentYellow;
        }
        else
        {
            _prodThroughputValue.Text = $"{snapshot.TasksPerMinute:F1} 件/分";
            _prodThroughputValue.ForeColor = snapshot.TasksPerMinute > 0 ? UiTheme.Success : UiTheme.Muted;
        }

        _prodThroughputDetail.Text = $"累计: {snapshot.CumulativeTasksPerMinute:F1}件/分 · 单机: {snapshot.TasksPerMinutePerRobot:F1}件/分/台 · 60s内: {snapshot.CompletedInShortWindow}件 ({sourceLabel})";

        // 2. 机器人运行情况
        _prodRobotStatusValue.Text = $"投入 {snapshot.ActiveRobotCount} / 注册 {snapshot.RegisteredRobotCount} 台";
        _prodRobotStatusValue.ForeColor = snapshot.ActiveRobotCount > 0 ? UiTheme.Text : UiTheme.Muted;
        _prodRobotTimeDetail.Text = $"60s投入: {snapshot.WindowRobotSeconds:F0}台·秒 · 累计投入: {snapshot.TotalRobotSeconds:F0}台·秒";

        // 3. 任务周期
        if (!snapshot.HasEnoughWindowSamples)
        {
            _prodCycleQuantiles.Text = $"样本不足 ({snapshot.WindowSampleCount}/{ProductionSnapshot.MinimumSamplesForConclusion})";
            _prodCycleQuantiles.ForeColor = UiTheme.Muted;
        }
        else
        {
            _prodCycleQuantiles.Text = $"P50: {snapshot.WindowP50CycleSeconds:F1}s · P90: {snapshot.WindowP90CycleSeconds:F1}s";
            _prodCycleQuantiles.ForeColor = UiTheme.AccentOrange;
        }

        _prodCycleDetail.Text = $"60s均值: {(snapshot.WindowSampleCount > 0 ? $"{snapshot.WindowAverageCycleSeconds:F1}s" : "--")} · 累计完成: {snapshot.TotalCompleted}件 (均值 {snapshot.AverageCycleSeconds:F1}s)";

        // 4. 交通调度统计
        _prodTrafficWait.Text = $"等待累计: {snapshot.TrafficStoppedSeconds:F1}s · 冲突停顿: {snapshot.TrafficConflictWaitCount}次";
        _prodTrafficWait.ForeColor = snapshot.TrafficConflictWaitCount > 0 ? UiTheme.Text : UiTheme.Muted;

        var arbText = snapshot.ArbitrationCount > 0 ? $"仲裁 {snapshot.ArbitrationCount}次 · " : "";
        var waitText = $"等待 {_traffic.WaitingCount}台";
        _prodTrafficDetail.Text = $"{arbText}{waitText} · {(string.IsNullOrWhiteSpace(_pathLabel.Text) ? "寻路就绪" : _pathLabel.Text)}";
    }

    /// <summary>
    /// 刷新运行统计标签：运行 / 停止 / 等待 / 任务完成数。
    /// <para>
    /// <b>四项全部从真源派生</b>，UI 不维护第二个计数器：运行数来自引擎是否在推进 +
    /// 各车单机停止标志；等待数来自协调器此刻被限速/让行的车数；任务完成数累加各车
    /// 的 <see cref="IRobot.CompletedTaskCount"/> 与被删车的归档值。
    /// </para>
    /// </summary>
    private void UpdateStatistics()
    {
        var all = EnumerateRobots();
        var total = all.Count;
        var engineRunning = _engine.IsRunning;
        var stopped = engineRunning ? all.Count(r => r.IsStopped) : total;
        var running = engineRunning ? total - stopped : 0;
        var waiting = _traffic?.WaitingCount ?? 0;
        var completed = _retiredCompletedTasks + all.Sum(r => r.CompletedTaskCount);

        _statLabel.ForeColor = waiting > 0 ? UiTheme.AccentYellow : UiTheme.Muted;
        _statLabel.Text = $"运行 {running} · 停止 {stopped} · 等待 {waiting} · 完成 {completed}";
    }

    protected override void OnFormClosing(FormClosingEventArgs e)
    {
        _renderTimer.Stop();
        ReleaseTelemetryPublisher();
        _engine.Dispose();
        foreach (var robot in _fleetRobots)
        {
            robot.Dispose();
        }

        _robot.Dispose();
        base.OnFormClosing(e);
    }

    // ── 地图持久化：菜单构建与文件操作 ────────────────────────────────

    private MenuStrip BuildMenuStrip()
    {
        _menuStrip.BackColor = UiTheme.HeaderBackground;
        _menuStrip.ForeColor = Color.White;
        _menuStrip.Font = new Font("Microsoft YaHei UI", 10f);
        _menuStrip.Padding = new Padding(0, 2, 0, 2);
        _menuStrip.Renderer = new ToolStripProfessionalRenderer(new HeaderColorTable());

        _mapMenu.Text = "📁 地图(&M)";
        _mapMenu.ForeColor = Color.White;
        _mapMenu.DropDown.BackColor = Color.FromArgb(0x22, 0x27, 0x32);
        _mapMenu.DropDown.ForeColor = Color.White;

        _diagMenu.Text = "📊 诊断(&D)";
        _diagMenu.ForeColor = Color.White;
        _diagMenu.DropDown.BackColor = Color.FromArgb(0x22, 0x27, 0x32);
        _diagMenu.DropDown.ForeColor = Color.White;

        var openItem = new ToolStripMenuItem("打开地图(&O)...", null, (_, _) => PromptLoadMap(), Keys.Control | Keys.O);
        var saveItem = new ToolStripMenuItem("保存地图(&S)", null, (_, _) => SaveCurrentMap(), Keys.Control | Keys.S);
        var saveAsItem = new ToolStripMenuItem("地图另存为(&A)...", null, (_, _) => PromptSaveMapAs());
        var resetDefaultItem = new ToolStripMenuItem("重置为演示地图(&R)", null, (_, _) => ResetToDemoMap());

        openItem.ForeColor = Color.White;
        saveItem.ForeColor = Color.White;
        saveAsItem.ForeColor = Color.White;
        resetDefaultItem.ForeColor = Color.White;

        _mapMenu.DropDownItems.Clear();
        _mapMenu.DropDownItems.AddRange(new ToolStripItem[]
        {
            openItem,
            saveItem,
            saveAsItem,
            new ToolStripSeparator(),
            resetDefaultItem,
        });

        // 诊断与运行日志菜单
        var exportLogItem = new ToolStripMenuItem("导出最新运行日志(&E)...", null, (_, _) => PromptExportLog(), Keys.Control | Keys.E);
        var clearLogItem = new ToolStripMenuItem("清空日志缓冲区(&C)", null, (_, _) => ClearLogBuffer());
        exportLogItem.ForeColor = Color.White;
        clearLogItem.ForeColor = Color.White;

        _diagMenu.DropDownItems.Clear();
        _diagMenu.DropDownItems.AddRange(new ToolStripItem[]
        {
            exportLogItem,
            clearLogItem,
        });

        _menuStrip.Items.Clear();
        _menuStrip.Items.Add(_mapMenu);
        _menuStrip.Items.Add(_diagMenu);
        return _menuStrip;
    }

    private sealed class HeaderColorTable : ProfessionalColorTable
    {
        public override Color MenuStripGradientBegin => UiTheme.HeaderBackground;
        public override Color MenuStripGradientEnd => UiTheme.HeaderBackground;
        public override Color ToolStripDropDownBackground => Color.FromArgb(0x22, 0x27, 0x32);
        public override Color ImageMarginGradientBegin => Color.FromArgb(0x22, 0x27, 0x32);
        public override Color ImageMarginGradientMiddle => Color.FromArgb(0x22, 0x27, 0x32);
        public override Color ImageMarginGradientEnd => Color.FromArgb(0x22, 0x27, 0x32);
        public override Color MenuBorder => Color.FromArgb(0x35, 0x3C, 0x4B);
        public override Color MenuItemBorder => Color.FromArgb(0x40, 0x48, 0x59);
        public override Color MenuItemSelected => Color.FromArgb(0x2E, 0x36, 0x45);
        public override Color MenuItemSelectedGradientBegin => Color.FromArgb(0x2E, 0x36, 0x45);
        public override Color MenuItemSelectedGradientEnd => Color.FromArgb(0x2E, 0x36, 0x45);
        public override Color MenuItemPressedGradientBegin => Color.FromArgb(0x28, 0x2E, 0x3B);
        public override Color MenuItemPressedGradientEnd => Color.FromArgb(0x28, 0x2E, 0x3B);
        public override Color SeparatorDark => Color.FromArgb(0x35, 0x3C, 0x4B);
        public override Color SeparatorLight => Color.FromArgb(0x35, 0x3C, 0x4B);
    }

    private void PromptExportLog()
    {
        var count = _engine.Recorder.Count;
        if (count == 0)
        {
            MessageBox.Show(
                this,
                "当前日志缓冲区为空，尚未记录到仿真运行帧。",
                "提示",
                MessageBoxButtons.OK,
                MessageBoxIcon.Information);
            return;
        }

        using var dialog = new SaveFileDialog
        {
            Title = "导出 RCS 最新运行日志",
            Filter = "RCS 运行日志 (*.rcslog.json)|*.rcslog.json|JSON 文件 (*.json)|*.json",
            DefaultExt = "rcslog.json",
            FileName = $"rcs-run-{DateTime.Now:yyyyMMdd-HHmmss}.rcslog.json",
        };

        if (dialog.ShowDialog(this) == DialogResult.OK)
        {
            try
            {
                _engine.Recorder.SaveToFile(
                    dialog.FileName,
                    _grid,
                    _map,
                    _engine.StepSeconds,
                    $"UI手动导出：{_fleetRobots.Count} 台车，最近 {count} 帧");

                MessageBox.Show(
                    this,
                    $"成功导出最近 {count} 帧运行状态到：\n{dialog.FileName}",
                    "导出成功",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Information);
            }
            catch (Exception ex)
            {
                MessageBox.Show(
                    this,
                    $"导出运行日志失败：\n{ex.Message}",
                    "错误",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Error);
            }
        }
    }

    private void ClearLogBuffer()
    {
        _engine.Recorder.Clear();
        MessageBox.Show(
            this,
            "运行日志缓冲区已清空。",
            "提示",
            MessageBoxButtons.OK,
            MessageBoxIcon.Information);
    }

    private void PromptLoadMap()
    {
        using var dialog = new OpenFileDialog
        {
            Title = "打开 RCS 地图",
            Filter = MapFile.DialogFilter,
            DefaultExt = MapFile.DefaultExtension,
            CheckFileExists = true,
        };

        if (dialog.ShowDialog(this) == DialogResult.OK)
        {
            LoadMapFromFile(dialog.FileName);
        }
    }

    private void SaveCurrentMap()
    {
        if (string.IsNullOrEmpty(_mapFilePath))
        {
            PromptSaveMapAs();
            return;
        }

        DoSaveMap(_mapFilePath);
    }

    private void PromptSaveMapAs()
    {
        using var dialog = new SaveFileDialog
        {
            Title = "保存 RCS 地图",
            Filter = MapFile.DialogFilter,
            DefaultExt = MapFile.DefaultExtension,
            FileName = string.IsNullOrWhiteSpace(_mapName) ? "新地图" : _mapName,
            OverwritePrompt = true,
        };

        if (dialog.ShowDialog(this) == DialogResult.OK)
        {
            DoSaveMap(dialog.FileName);
        }
    }

    private void DoSaveMap(string path)
    {
        try
        {
            var doc = MapDocument.From(_mapName, _grid, _map);
            MapFile.Save(path, doc);
            _mapFilePath = path;
            _mapName = doc.Name;

            UpdateMapLabel();
            _pathLabel.ForeColor = UiTheme.Success;
            _pathLabel.Text = $"地图已保存：{Path.GetFileName(path)}";
        }
        catch (Exception ex) when (ex is MapLoadException or IOException)
        {
            MessageBox.Show(
                this,
                $"保存地图失败：{ex.Message}",
                "保存地图",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
    }

    /// <summary>
    /// 获取系统默认地图（优先读取 maps/shelf-warehouse.json，找不到文件时通过内存代码精准构造）。
    /// </summary>
    private static (MapDocument Document, string? FilePath) ResolveDefaultMap()
    {
        string[] candidatePaths =
        {
            "maps/shelf-warehouse.json",
            Path.Combine(AppContext.BaseDirectory, "maps/shelf-warehouse.json"),
            Path.Combine(AppContext.BaseDirectory, "../../../maps/shelf-warehouse.json"),
            Path.Combine(AppContext.BaseDirectory, "../../../../maps/shelf-warehouse.json"),
            Path.Combine(AppContext.BaseDirectory, "../../../../../maps/shelf-warehouse.json"),
        };

        foreach (var path in candidatePaths)
        {
            if (File.Exists(path))
            {
                try
                {
                    var fullPath = Path.GetFullPath(path);
                    var doc = MapFile.Load(fullPath);
                    return (doc, fullPath);
                }
                catch
                {
                    // 忽略单个路径异常，尝试下一个
                }
            }
        }

        return (CreateDefaultShelfWarehouseMap(), "shelf-warehouse.json");
    }

    /// <summary>
    /// 构造默认的「短货架 + 左侧单格工作台仓」地图（36×24，每格 0.55m）。
    /// <para>
    /// <b>布局要点：</b>
    /// <list type="bullet">
    ///   <item>工作台只在列 0 靠墙占一格（见 <see cref="WarehouseLayout"/>），列 1~5 留作宽敞的工位进出与排队缓冲广场；</item>
    ///   <item>货架是规则的 4 列 × 5 行矩阵：每个货架块宽 4 列、高 2 行，块间纵向通道 3 列、横向通道 2 行；
    ///         货架从列 6 开始（扩宽站前空地防死锁），到列 33 结束（列 34~35 留 2 列右边道）；</item>
    ///   <item>货架严格收敛在 Row 3 ~ Row 20 之内，与顶部（Row 0）和底部（Row 23）休息区泊位之间
    ///         各留出两整行空场，货架与休息区不可能贴合；</item>
    ///   <item>因此 Row 1~2 / Row 21~22 始终全宽贯通，泊位里的车可以垂直直出直入。</item>
    /// </list>
    /// </para>
    /// </summary>
    private static MapDocument CreateDefaultShelfWarehouseMap()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = new GridObstacleMap(36, 24);

        // 1. 左侧工作台不作为物理障碍物（机器人可驶入，仅半透明着色标识）

        // 2. 四组等宽货架列块（各 4 列），块间留 3 列纵向主通道，右侧留 2 列边道；
        //    列 1~5 留作宽阔的工作台出入与排队缓冲广场。
        int[][] colBlocks = new int[][]
        {
            new int[] { 6, 9 },
            new int[] { 13, 16 },
            new int[] { 20, 23 },
            new int[] { 27, 30 }
        };

        // 3. 五组等宽短货架行对（各 2 行），行间留 2 行横向通道，上下各留 2 行边道。
        //    货架下行止于 Row 20，Row 21~22 完整空出，把底部休息区（Row 23 泊位）与货架彻底断开；
        //    顶部同理用 Row 1~2 把 Row 0 泊位隔开，两处都不会与货架相连。
        int[][] shelfPairs = new int[][]
        {
            new int[] { 3, 4 },
            new int[] { 7, 8 },
            new int[] { 11, 12 },
            new int[] { 15, 16 },
            new int[] { 19, 20 }
        };

        foreach (var cb in colBlocks)
        {
            foreach (var sp in shelfPairs)
            {
                map.FillRect(cb[0], sp[0], cb[1], sp[1]);
            }
        }

        return MapDocument.From("短货架与左侧单格工作台仓", grid, map);
    }

    private void ResetToDemoMap()
    {
        var (doc, path) = ResolveDefaultMap();
        ApplyLoadedMap(doc, filePath: path);
        _pathLabel.ForeColor = UiTheme.AccentBlue;
        _pathLabel.Text = "已重置为默认仓储地图";
    }

    private void LoadMapFromFile(string path)
    {
        MapDocument document;
        try
        {
            // 先校验、后应用：任何格式/数据非法都会在这里抛 MapLoadException，
            // 此时当前运行现场毫发无损（要求 4）。
            document = MapFile.Load(path);
        }
        catch (MapLoadException ex)
        {
            MessageBox.Show(
                this,
                ex.Message,
                "载入地图失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }
        catch (Exception ex)
        {
            MessageBox.Show(
                this,
                $"无法读取文件：{ex.Message}",
                "载入地图失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
            return;
        }

        ApplyLoadedMap(document, path);
    }

    /// <summary>
    /// 将通过校验的地图文档装载进当前仿真系统。
    /// <para>
    /// <b>运行状态保护（要求 5）：</b>载入前记录仿真运行状态，载入完成后原样恢复，
    /// 不会无条件启动。
    /// </para>
    /// <para>
    /// <b>原子性（要求 4）：</b>解析与出生点寻找先完成，确认可生成机器人后再卸载旧现场，
    /// 避免「卸载了旧现场却在半路抛异常导致系统崩溃」。
    /// </para>
    /// </summary>
    private void ApplyLoadedMap(MapDocument document, string? filePath)
    {
        var newGrid = document.ToGrid();
        var newMap = document.ToObstacleMap();
        var newSpec = RobotPhysicalSpec.ForGrid(newGrid);

        // 寻找新地图上的起步格（优先左下角；若左下角是障碍或无原地旋转净空，找最近的合法格）。
        var newHome = FindSuitableHomeCell(newGrid, newMap, newSpec);
        if (newHome is null)
        {
            MessageBox.Show(
                this,
                "该地图中没有可供机器人安全起步并完成原地旋转的可用栅格，无法载入。",
                "载入地图失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Warning);
            return;
        }

        // 记录当前仿真运行状态
        var wasRunning = _simRunning;
        var wasPaused = _simPaused;

        // 停止仿真引擎并卸载车队
        _engine.Stop();
        ReleaseTelemetryPublisher();
        TeardownFleet(keepRobotOne: false);
        _engine.Unregister(_robot.Id);
        _robot.Dispose();

        // 切换地图数据核心（确保显示、障碍检测、路径规划用同一份）
        _grid = newGrid;
        _map = newMap;
        _homeCell = newHome.Value;
        _mapName = document.Name;
        _mapFilePath = filePath;

        // 重建基线机器人 R01
        _robot = new Robot(1, _grid, _homeCell, GridDirection.East);
        _robot.SetObstacleMap(_map);
        _selectedRobot = _robot;
        ApplySpeed();
        ApplyAcceleration();

        // 刷新寻路规划器
        ApplyPathfinder();

        // 视图层同步新地图与车体
        _gridView.Viewport.SetGrid(_grid);
        _gridView.SetObstacleMap(_map);
        _gridView.SetRobotSpec(_robot.PhysicalSpec);
        _gridView.SetGoal(null);
        _goalCell = null;
        _gridView.ResetView();

        // 重新注册到引擎
        _engine.Register(_robot);

        // 状态恢复：保持载入前的运行/暂停状态
        if (wasRunning)
        {
            _engine.Start();
            _simRunning = true;
            _simPaused = false;
        }
        else if (wasPaused)
        {
            _engine.Start();
            _engine.Pause();
            _simRunning = false;
            _simPaused = true;
        }
        else
        {
            _simRunning = false;
            _simPaused = false;
        }

        UpdateRunButtons();
        UpdateMapLabel();
        _pathLabel.ForeColor = UiTheme.Success;
        _pathLabel.Text = $"已载入地图：{_mapName} ({_grid.Columns}×{_grid.Rows})";
        RefreshRobot();
        _gridView.Focus();
    }

    private static GridPoint? FindSuitableHomeCell(GridDefinition grid, GridObstacleMap map, RobotPhysicalSpec spec)
    {
        var policy = new ClearancePolicy(map, grid, spec);

        // 首选第 1 个工作台的正中心
        if (WarehouseLayout.Workstations.Length > 0)
        {
            var wsCenter = WarehouseLayout.Workstations[0].CenterCell;
            if (policy.CanRotateInPlace(wsCenter) && !map.IsBlocked(wsCenter))
            {
                return wsCenter;
            }
        }

        // 优先左下角
        var preferred = new GridPoint(0, grid.Rows - 1);
        if (policy.CanRotateInPlace(preferred) && !map.IsBlocked(preferred))
        {
            return preferred;
        }

        // 否则从 (0, Rows-1) 开始寻找距离最近的合法格
        GridPoint? best = null;
        var bestDist = double.MaxValue;

        for (var row = grid.Rows - 1; row >= 0; row--)
        {
            for (var col = 0; col < grid.Columns; col++)
            {
                var pt = new GridPoint(col, row);
                if (policy.CanRotateInPlace(pt))
                {
                    var d = (col * col) + ((grid.Rows - 1 - row) * (grid.Rows - 1 - row));
                    if (d < bestDist)
                    {
                        bestDist = d;
                        best = pt;
                    }
                }
            }
        }

        return best;
    }

    /// <summary>轮询分派指针，确保车队中每台小车被公平分配任务（Round-Robin）</summary>
    private int _dispatchRoundRobinIndex = 0;

    /// <summary>
    /// 当前装载的网格定义（只读），供 WES 等外部模块推导合法作业格。
    /// <para>
    /// <b>为什么必须对外暴露：</b>地图可被用户载入替换，任何外部模块自己复制一份
    /// 几何常量都迟早与真实地图漂移——WES 曾因此把目标派进货架内部，
    /// 导致车辆寻路永久失败、单据悬在 active 里无法回收。
    /// </para>
    /// </summary>
    public GridDefinition CurrentGrid => _grid;

    /// <summary>当前装载的障碍图（只读），供 WES 等外部模块校验目标格可作业性。</summary>
    public GridObstacleMap CurrentObstacleMap => _map;

    /// <summary>
    /// 确保 UDP 遥测发布器已按当前协调器创建；已有则复用。
    /// <para>
    /// <b>为什么以协调器是否存在为准：</b>单车模式没有 <see cref="TrafficCoordinator"/>，
    /// 也就没有「全队状态」这个概念。此时创建发布器会读到空集合，
    /// 白白占用一个套接字与每 200ms 的一次唤醒。
    /// </para>
    /// </summary>
    private void EnsureTelemetryPublisher()
    {
        if (_traffic is null)
        {
            return;
        }

        if (_telemetryPublisher is not null)
        {
            return;
        }

        // 委托内部每次都读 _traffic 当前值，因此协调器重建后仍指向新实例，
        // 不需要在重建时重新注册发布器。
        _telemetryPublisher = new FleetTelemetryPublisher(
            () => _traffic?.Agents ?? (IReadOnlyList<TrafficAgent>)Array.Empty<TrafficAgent>(),
            () => _traffic?.SimSeconds ?? 0d);
    }

    /// <summary>
    /// 释放 UDP 遥测发布器（换图、关闭窗口时调用）。
    /// <para>释放后 <see cref="RefreshRobot"/> 里的 Tick 变为空操作，不会抛异常。</para>
    /// </summary>
    private void ReleaseTelemetryPublisher()
    {
        _telemetryPublisher?.Dispose();
        _telemetryPublisher = null;
    }

    /// <summary>当前 UDP 遥测是否启用。</summary>
    [System.ComponentModel.DesignerSerializationVisibility(System.ComponentModel.DesignerSerializationVisibility.Hidden)]
    public bool TelemetryEnabled
    {
        get => _telemetryPublisher?.Enabled ?? false;
        set => _telemetryPublisher?.SetEnabled(value);
    }

    /// <summary>
    /// 供 gRPC 服务端读取的遥测快照缓存。
    /// <para>
    /// <b>为什么用缓存而不是现场读：</b>gRPC 调用发生在 Kestrel 的线程池线程上，
    /// 而仿真状态只能在 UI 线程安全读取。若在 gRPC 回调里 <c>Invoke</c> 回 UI 线程，
    /// 一旦 UI 线程此刻不泵消息（例如正在等某个同步结果），双方就互相等待——
    /// 这是实测到的真实死锁，不是理论风险。
    /// </para>
    /// <para>
    /// 因此改为：<see cref="RefreshRobot"/> 每帧在 UI 线程顺带刷新本缓存，
    /// gRPC 线程只做无锁读（整体替换引用，读到的永远是某一帧的完整快照）。
    /// 代价是数据最多落后一帧（约 16ms），完全可接受。
    /// </para>
    /// </summary>
    /// <summary>
    /// gRPC 状态缓存容器。
    /// <para>
    /// <b>为什么包一层引用类型：</b><see cref="Rcs.Net.Telemetry.FleetTelemetrySnapshot"/>
    /// 是 <c>record struct</c>，无法用 <see cref="Volatile"/> 原子读写，也不能直接
    /// <c>Interlocked.Exchange</c>。包成不可变引用对象后，引用赋值本身是原子的，
    /// 读取方拿到的永远是一个完整版本，不会读到「半新半旧」。
    /// </para>
    /// </summary>
    private sealed record FleetCacheBox(
        Rcs.Net.Telemetry.FleetTelemetrySnapshot Snapshot,
        string?[] TaskIds);

    private FleetCacheBox? _fleetCache;

    /// <summary>
    /// 刷新 gRPC 用的状态缓存。<b>只在 UI 线程调用</b>。
    /// </summary>
    private void RefreshFleetTelemetryCache()
    {
        var agents = _traffic?.Agents;
        if (agents is null || agents.Count == 0)
        {
            Volatile.Write(ref _fleetCache, new FleetCacheBox(
                new Rcs.Net.Telemetry.FleetTelemetrySnapshot(
                    Array.Empty<Rcs.Net.Telemetry.RobotTelemetry>(),
                    (long)Math.Round((_traffic?.SimSeconds ?? 0d) * 1000d)),
                Array.Empty<string?>()));
            return;
        }

        var ids = new string?[agents.Count];
        for (var i = 0; i < agents.Count; i++)
        {
            ids[i] = agents[i].CurrentTask?.ExternalTaskId;
        }

        Volatile.Write(ref _fleetCache, new FleetCacheBox(
            Rcs.Net.Telemetry.FleetStateProjector.Project(agents, _traffic?.SimSeconds ?? 0d),
            ids));
    }

    /// <summary>
    /// 取当前全队遥测快照（供 gRPC 服务端使用）。
    /// <para>
    /// <b>无跨线程等待：</b>直接返回缓存快照，不 <c>Invoke</c> 到 UI 线程。
    /// 缓存由 UI 线程每帧刷新（见 <see cref="RefreshFleetTelemetryCache"/>），
    /// 因此这里在任意线程调用都是安全的，且不会被 UI 线程阻塞。
    /// </para>
    /// </summary>
    public Rcs.Net.Telemetry.FleetTelemetrySnapshot CaptureFleetTelemetry()
        => Volatile.Read(ref _fleetCache)?.Snapshot
           ?? new Rcs.Net.Telemetry.FleetTelemetrySnapshot(
               Array.Empty<Rcs.Net.Telemetry.RobotTelemetry>(), 0);

    /// <summary>
    /// 取每台车当前的外部单据号（与 <see cref="CaptureFleetTelemetry"/> 同序）。
    /// </summary>
    public IReadOnlyList<string?> CaptureFleetTaskIds()
        => Volatile.Read(ref _fleetCache)?.TaskIds ?? Array.Empty<string?>();

    /// <summary>
    /// 反查某张外部工单当前由哪台车执行（未分配时返回 null）。
    /// <para>
    /// <b>为什么需要它：</b>WES 看板要回答的是「这单谁在搬」，而不是「这单送去哪个工位」。
    /// 归属由协调器在派题时决定，只有 RCS 侧掌握，因此必须由这里对外提供，
    /// 而不是让 WES 靠观察车辆运动去猜。
    /// </para>
    /// </summary>
    public string? FindAssignedRobot(string taskId)
    {
        if (_wesWorkflowSource is null || !_wesWorkflowSource.TryGetTask(taskId, out var record) || record is null)
        {
            return null;
        }

        return record.AssignedRobotId is { } id ? $"AGV-{id:D2}" : null;
    }

    /// <summary>
    /// 供外部系统（如 WES HTTP 接入）派发导航任务。
    /// <para>
    /// <b>接入原生五阶段工作流：</b>
    /// 将 WES 任务入队到 <see cref="WesWorkflowTaskSource"/>。
    /// 协调器自动在小车到达时驱动：
    /// Phase 1 货架取货 → Phase 2 返程入口 → Phase 3 贴墙进站 → Phase 4 工位中心放货闭环。
    /// 绝不在途强行打断小车，目标不漂移。
    /// </para>
    /// </summary>
    public bool EnqueueWesTask(
        string taskId,
        GridPoint goal,
        int workstationId = 0,
        TaskKind kind = TaskKind.ShelfPick,
        int priority = 1,
        string? callbackUrl = null,
        Action<HttpTaskCompletedArgs>? onArrived = null)
    {
        if (InvokeRequired)
        {
            var res = false;
            Invoke(() => res = EnqueueWesTask(taskId, goal, workstationId, kind, priority, callbackUrl, onArrived));
            return res;
        }

        // 确保工作流任务源已挂载
        if (_wesWorkflowSource is null)
        {
            _wesWorkflowSource = new WesWorkflowTaskSource(_grid, _map) { RoamAllowed = false };
            if (_traffic is not null)
            {
                _traffic.TaskSource = _wesWorkflowSource;
                _traffic.RoamEnabled = true; // 开启协调器自驱动
            }
        }

        if (onArrived is not null)
        {
            void OnCompleted(HttpTaskCompletedArgs args)
            {
                if (args.Task.TaskId == taskId)
                {
                    _wesWorkflowSource.TaskCompleted -= OnCompleted;
                    onArrived.Invoke(args);
                }
            }
            _wesWorkflowSource.TaskCompleted += OnCompleted;
        }

        var success = _wesWorkflowSource.EnqueueTask(taskId, goal, workstationId, kind, priority, callbackUrl);
        if (!success && onArrived is not null)
        {
            // 入队直接失败（如目标不可达/非货架作业格）：立即向发起方报告 Failed，绝不在队列外静默悬挂
            onArrived.Invoke(new HttpTaskCompletedArgs
            {
                Task = new HttpTaskRecord
                {
                    TaskId = taskId,
                    TargetCell = goal,
                    WorkstationId = workstationId,
                    Kind = kind,
                    Priority = priority,
                    CallbackUrl = callbackUrl,
                    CompletedAtUtc = DateTime.UtcNow
                },
                RobotId = 0,
                DurationMs = 0,
                DurationSimSeconds = 0,
                CompletedAtSimSeconds = 0,
                IsSuccess = false,
                ErrorMessage = $"目标格 ({goal.Column},{goal.Row}) 入队即被拒：不可作业或目标非法"
            });
        }

        return success;
    }

    /// <summary>
    /// 当小车执行完毕且无新任务时，自动指引到就近空闲的休息泊位（单进深并排泊位，绝不堵车）
    /// </summary>
    public void SendRobotToParkingIfIdle(IRobot robot)
    {
        if (robot.IsStopped || !robot.Arrived)
        {
            return;
        }

        // 如果该车已经在休息泊位上了，无需重复指引
        if (ParkingLayout.IsParkingSlot(robot.CurrentCell))
        {
            return;
        }

        // 收集全场其他小车当前所在格与目标格（已占用的泊位）
        var claimed = new HashSet<GridPoint>();
        foreach (var r in EnumerateRobots())
        {
            if (r.Id != robot.Id)
            {
                claimed.Add(r.CurrentCell);
                if (r.NavigationDestination is { } dest)
                {
                    claimed.Add(dest);
                }
            }
        }

        if (_traffic is not null)
        {
            foreach (var a in _traffic.Agents)
            {
                if (a.Robot.Id != robot.Id && a.Goal is { } g)
                {
                    claimed.Add(g);
                }
            }
        }

        // 为该小车分配合适的单进深独立泊位
        var slot = ParkingLayout.PickAvailableSlot(robot.CurrentCell, claimed);
        if (slot is { } parkingGoal)
        {
            robot.NavigateTo(parkingGoal);
            if (_traffic is { } traffic && traffic.Agents.FirstOrDefault(a => a.Robot.Id == robot.Id) is { } agent)
            {
                agent.Goal = parkingGoal;
                agent.WaitSteps = 0;
            }
        }
    }

    /// <summary>
    /// 派发外部系统（如 WES）推送的单次业务任务。
    /// </summary>
    public void DispatchExternalTask(GridPoint goal, Action<int> onCompleted)
    {
        var startSim = _traffic?.SimSeconds ?? 0d;
        var taskId = Guid.NewGuid().ToString("N");
        EnqueueWesTask(
            taskId,
            goal,
            workstationId: 0,
            kind: TaskKind.ShelfPick,
            priority: 1,
            callbackUrl: null,
            onArrived: args =>
            {
                ReportExternalTaskCompleted(args.RobotId, startSim);
                onCompleted(args.RobotId);
            });
    }

    /// <summary>
    /// 记录一次外部业务任务完成（业务口径产能）。
    /// <para>
    /// 与协调器的仿真口径埋点分开：这里只在外部系统派发时调用，
    /// 且口径标为 <see cref="ProductionCycleSource.Business"/>。
    /// </para>
    /// </summary>
    private void ReportExternalTaskCompleted(int robotId, double startedAtSimSeconds)
    {
        if (_traffic is null)
        {
            return;
        }

        var nowSim = _traffic.SimSeconds;
        var duration = Math.Max(0d, nowSim - startedAtSimSeconds);

        _traffic.Production.OnCycleCompleted(new ProductionEvent(
            SimSeconds: nowSim,
            WallSeconds: nowSim,
            RobotId: robotId,
            Source: ProductionCycleSource.Business,
            Kind: Rcs.Core.Tasks.TaskKind.Roam,
            DurationSeconds: duration));
    }
}










