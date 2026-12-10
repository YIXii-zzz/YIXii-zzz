using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.UI.Controls;

/// <summary>
/// 卡片刷新所需的仿真工况。只携带「整个系统只有一处」的两个开关，
/// 不在卡片里另存一份仿真状态——UI 的状态源必须唯一。
/// </summary>
/// <param name="SimRunning">仿真是否在推进。</param>
/// <param name="SimPaused">是否处于暂停（区别于停止）。</param>
public readonly record struct RobotCardContext(bool SimRunning, bool SimPaused);

/// <summary>
/// 单台机器人的状态卡片：编号 + 运行状态 + 位置 / 目标 / 速度 / 朝向 / 控制模式。
/// <para>
/// <b>数据全部现场读自 <see cref="IRobot"/>，卡片不缓存业务状态。</b>
/// 它只缓存「上一次画出来的字符串」，用来跳过值没变的重绘——
/// 60 FPS 下 8 张卡片每帧全量重绘是纯浪费，而缓存字符串不会引入第二份真相，
/// 因为下一帧就会用机器人的最新值覆盖它。
/// </para>
/// <para>
/// 选中态只影响描边与底色：卡片不参与任何控制决策，
/// 控制对象始终由 <c>MainForm._selectedRobot</c> 持有。
/// </para>
/// </summary>
public sealed class RobotCard : Control
{
    /// <summary>
    /// 卡片高度（像素）：标题行 + 位置 + 目标 + 速度/朝向 + 模式/完成数 + 单机启停/删除按钮行。
    /// <para>
    /// 实测布局：标题基 4，下列每行 +19（24 / 43 / 62 / 81），第 5 行底部落在 96；
    /// 操作按钮放在 y=100，按钮高 26 → 底 126；再留 14px 下边距 → 140。
    /// </para>
    /// <para>
    /// <b>为什么按钮保留上下各 8px 内边距：</b>按「文字高 + 2」算出的按钮在像素上确实
    /// 放得下，但 GDI 基线偏移会让文字顶部与边框几乎贴住，视觉上像被裁。
    /// 紧凑化只能在留足最小视觉余量的前提下压缩，不能压到最后一像素。
    /// </para>
    /// <para>
    /// <b>高度是硬约束：</b>车队列表是 Percent(100) 行，卡片越矮同屏显示的车越多，
    /// 但卡片本身不能自适应——它承载 6 行定高文本，压过头就会把最后一行裁成半个字。
    /// </para>
    /// </summary>
    public const int CardHeight = 170;

    private IRobot? _robot;
    private readonly Button _toggleButton;
    private readonly Button _deleteButton;

    // 以下字段只是「上次绘制快照」，用于判等跳过重绘，不承担业务语义。
    private string _idText = string.Empty;
    private string _statusText = string.Empty;
    private Color _statusColor = UiTheme.Muted;
    private string _positionText = string.Empty;
    private string _targetText = string.Empty;
    private string _speedText = string.Empty;
    private string _headingText = string.Empty;
    private string _modeText = string.Empty;
    private string _completedText = string.Empty;
    private bool _isUnitStopped;
    private bool _selected;

    /// <summary>用户点击卡片上的「启动 / 停止」按钮。</summary>
    public event EventHandler<IRobot>? StartStopRequested;

    /// <summary>用户点击卡片上的「删除」按钮。</summary>
    public event EventHandler<IRobot>? DeleteRequested;

    public RobotCard()
    {
        SetStyle(
            ControlStyles.OptimizedDoubleBuffer
            | ControlStyles.AllPaintingInWmPaint
            | ControlStyles.UserPaint
            | ControlStyles.ResizeRedraw,
            true);
        BackColor = UiTheme.Sunken;
        Margin = new Padding(0, 0, 0, 4);
        Cursor = Cursors.Hand;

        _toggleButton = CreateCardButton(StopButtonText, UiTheme.Alert);
        _toggleButton.Click += (_, _) =>
        {
            if (_robot is { } r)
            {
                StartStopRequested?.Invoke(this, r);
            }
        };

        _deleteButton = CreateCardButton(DeleteButtonText, UiTheme.Muted);
        _deleteButton.Click += (_, _) =>
        {
            if (_robot is { } r)
            {
                DeleteRequested?.Invoke(this, r);
            }
        };

        Controls.Add(_toggleButton);
        Controls.Add(_deleteButton);

        // 【顺序】Height 必须在按钮创建之后设置：SetBounds 会同步触发 OnSizeChanged，
        // 而布局函数要读按钮引用——先设高度会撞上空引用（探针立刻炸出这个错误）。
        Height = CardHeight;
        LayoutButtons();
    }

    /// <summary>
    /// 卡片按钮的字形选择：<b>只用实测有字形的字符</b>。
    /// <para>
    /// 曾经用「⏹ 停止 / ▶ 启动 / ✕ 删除」，三个前缀（U+23F9 / U+25B6 / U+2715）
    /// 在 Microsoft YaHei UI 里 <b>都没有字形</b>（GDI GetGlyphIndices 返回 0xFFFF），
    /// 实际渲染成三个空心方块。实测后改为「■ 停止 / ▲ 启动 / × 删除」：
    /// U+25A0 / U+25B2 / U+00D7 在该字体下有字形。
    /// </para>
    /// <para>
    /// 换字符时必须先用 <c>GetGlyphIndices</c> 确认新字符有字形，不要凭“看起来像”就换。
    /// </para>
    /// </summary>
    private const string StopButtonText = "■ 停止";

    private const string StartButtonText = "▲ 启动";

    private const string DeleteButtonText = "× 删除";

    private static Button CreateCardButton(string text, Color foreColor)
    {
        var btn = new Button
        {
            Text = text,
            FlatStyle = FlatStyle.Flat,
            BackColor = Color.FromArgb(0xF2, 0xF4, 0xF7),
            ForeColor = foreColor,
            Font = new Font("Microsoft YaHei UI", 9.5f, FontStyle.Bold),
            Cursor = Cursors.Hand,
            TabStop = false,
        };
        btn.FlatAppearance.BorderColor = UiTheme.ButtonBorder;
        btn.FlatAppearance.BorderSize = 1;
        btn.FlatAppearance.MouseOverBackColor = Color.FromArgb(0xE5, 0xE9, 0xF2);

        // 尺寸 = 文字实测 + 最小视觉内边距（左右各 16、上下各 8）。
        var textSize = TextRenderer.MeasureText(text, btn.Font);
        btn.Size = new Size(textSize.Width + 34, Math.Max(30, textSize.Height + 10));
        return btn;
    }

    protected override void OnSizeChanged(EventArgs e)
    {
        base.OnSizeChanged(e);
        LayoutButtons();
    }

    private void LayoutButtons()
    {
        // 构造期 SetBounds 可能在按钮字段赋值前回调到这里（基类 Height 的默认设置），
        // 此时直接跳过：真正的布局由构造函数末尾显式调用一次。
        if (_toggleButton is null || _deleteButton is null)
        {
            return;
        }

        const int buttonY = 126;
        _toggleButton.Bounds = new Rectangle(
            12, buttonY, Math.Max(_toggleButton.Width, 110), _toggleButton.Height);
        _deleteButton.Bounds = new Rectangle(
            Math.Max(126, Width - 12 - _deleteButton.Width), buttonY,
            Math.Max(_deleteButton.Width, 96), _deleteButton.Height);
    }

    /// <summary>本卡片对应的机器人；首次刷新前为 null。</summary>
    public IRobot? Robot => _robot;

    /// <summary>是否为当前键盘控制对象。</summary>
    public bool IsSelected => _selected;

    /// <summary>
    /// 用机器人最新状态刷新卡片。仅 UI 线程调用。
    /// 值全部变化时返回 true（已触发重绘），调用方可据此做滚动跟随。
    /// </summary>
    public bool Update(IRobot robot, bool selected, RobotCardContext context)
    {
        _robot = robot;

        var snapshot = robot.Snapshot;
        var cell = robot.CurrentCell;
        var goal = robot.NavigationDestination;
        var suspended = robot.HasSuspendedNavigation;

        var (status, statusColor) = DescribeStatus(robot, context, suspended);
        var mode = robot.Mode == RobotMode.Manual ? "键盘控制" : "自动导航";
        if (suspended)
        {
            mode += "（任务挂起）";
        }

        var headingDegrees = snapshot.HeadingRadians * 180d / Math.PI;
        var idText = $"R{robot.Id:00}";
        var positionText = $"({cell.Column}, {cell.Row})  {snapshot.XMeters:F2}, {snapshot.YMeters:F2} m";
        var targetText = goal is { } g ? $"({g.Column}, {g.Row})" : "—";
        var speedText = $"{snapshot.SpeedMetersPerSecond:F2} m/s";
        var headingText = $"{robot.Heading.DisplayName()} {headingDegrees:F0}°";
        var completedText = $"完成 {robot.CompletedTaskCount}";
        var unitStopped = robot.IsStopped;

        var changed = idText != _idText
            || status != _statusText
            || statusColor != _statusColor
            || positionText != _positionText
            || targetText != _targetText
            || speedText != _speedText
            || headingText != _headingText
            || mode != _modeText
            || completedText != _completedText
            || unitStopped != _isUnitStopped
            || selected != _selected;

        if (!changed)
        {
            return false;
        }

        _idText = idText;
        _statusText = status;
        _statusColor = statusColor;
        _positionText = positionText;
        _targetText = targetText;
        _speedText = speedText;
        _headingText = headingText;
        _modeText = mode;
        _completedText = completedText;
        _isUnitStopped = unitStopped;
        _selected = selected;

        if (unitStopped)
        {
            _toggleButton.Text = StartButtonText;
            _toggleButton.ForeColor = UiTheme.Success;
        }
        else
        {
            _toggleButton.Text = StopButtonText;
            _toggleButton.ForeColor = UiTheme.Alert;
        }

        // 文字长度不同（「■ 停止」vs「▲ 启动」）需要重新量宽度，否则切换后会被裁。
        // 内边距与 CreateCardButton 保持一致（左右各 16）。
        var neededWidth = TextRenderer.MeasureText(_toggleButton.Text, _toggleButton.Font).Width + 32;
        if (_toggleButton.Width < neededWidth)
        {
            _toggleButton.Width = neededWidth;
        }

        LayoutButtons();

        Invalidate();
        return true;
    }

    /// <summary>
    /// 运行状态优先级：全局仿真开关 &gt; 单机停止 &gt; 原地转向 &gt; 手动/挂起 &gt; 到达 &gt; 导航/行驶 &gt; 待命。
    /// 顺序不可随意调换——「暂停」必须压过「行驶中」，否则停下时卡片仍显示在跑。
    /// </summary>
    private static (string Text, Color Color) DescribeStatus(
        IRobot robot,
        RobotCardContext context,
        bool suspended)
    {
        if (!context.SimRunning)
        {
            return context.SimPaused
                ? ("已暂停", UiTheme.AccentYellow)
                : ("已停止", UiTheme.Alert);
        }

        if (robot.IsStopped)
        {
            return ("单机已停止", UiTheme.Alert);
        }

        if (robot.IsRotating)
        {
            return ("原地转向", UiTheme.AccentYellow);
        }

        if (robot.Mode == RobotMode.Manual)
        {
            return suspended
                ? ("手动 · 任务挂起", UiTheme.AccentBlue)
                : ("键盘控制中", UiTheme.AccentBlue);
        }

        if (suspended)
        {
            return ("任务挂起", UiTheme.AccentBlue);
        }

        if (robot.NavigationDestination is not null)
        {
            return robot.Arrived
                ? ("已到达", UiTheme.Success)
                : ("自动导航", UiTheme.AccentYellow);
        }

        return robot.Snapshot.IsMoving
            ? ("行驶中", UiTheme.AccentYellow)
            : ("待命", UiTheme.Muted);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        g.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;

        // 文本必须整行绘制：否则高度不够时 GDI+ 会把最后一行裁成半个字。
        g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

        var bounds = new Rectangle(0, 0, Width - 1, Height - 1);

        // 底色：白底面板风格，选中时轻微高亮
        using (var fill = new SolidBrush(_selected ? Color.FromArgb(0xFF, 0xFA, 0xF5) : Color.FromArgb(0xFF, 0xFF, 0xFF)))
        {
            g.FillRectangle(fill, bounds);
        }

        // 左侧状态色条：卡片列表滚动时靠它快速定位异常车。
        using (var bar = new SolidBrush(_statusColor))
        {
            g.FillRectangle(bar, bounds.X, bounds.Y, 4, bounds.Height);
        }

        // 描边：选中为品牌橙 2px，未选中为精致浅灰线。
        using (var border = new Pen(_selected ? UiTheme.AccentOrange : UiTheme.Line, _selected ? 2f : 1f))
        {
            g.DrawRectangle(border, bounds);
        }

        using var idFont = new Font("Microsoft YaHei UI", 12f, FontStyle.Bold);
        using var statusFont = new Font("Microsoft YaHei UI", 10f, FontStyle.Bold);
        using var captionFont = new Font("Microsoft YaHei UI", 9.5f);
        using var valueFont = new Font("Consolas", 10f);
        using var idBrush = new SolidBrush(_selected ? UiTheme.AccentOrange : UiTheme.Text);
        using var statusBrush = new SolidBrush(_statusColor);
        using var captionBrush = new SolidBrush(UiTheme.Muted);
        using var valueBrush = new SolidBrush(UiTheme.Text);

        g.DrawString(_idText, idFont, idBrush, 12, 4);

        // 状态文本右对齐到卡片内边距。
        var statusSize = g.MeasureString(_statusText, statusFont);
        g.DrawString(_statusText, statusFont, statusBrush, Width - 12 - statusSize.Width, 6);

        DrawRow(g, "位置", _positionText, 29, captionFont, valueFont, captionBrush, valueBrush);
        DrawRow(g, "目标", _targetText, 52, captionFont, valueFont, captionBrush, valueBrush);

        // 「速度 | 朝向」并排：一行放下两个短字段，卡片才不至于过长。
        g.DrawString("速度", captionFont, captionBrush, 12, 77);
        g.DrawString(_speedText, valueFont, valueBrush, 50, 75);

        var headingSize = g.MeasureString(_headingText, valueFont);
        g.DrawString(_headingText, valueFont, valueBrush, Width - 12 - headingSize.Width, 75);
        var headingCaptionSize = g.MeasureString("朝向", captionFont);
        g.DrawString("朝向", captionFont, captionBrush, Width - 18 - headingCaptionSize.Width - headingSize.Width, 77);

        DrawRow(g, "模式", _modeText, 100, captionFont, valueFont, captionBrush, valueBrush);

        var completedSize = g.MeasureString(_completedText, valueFont);
        using var completedBrush = new SolidBrush(UiTheme.Success);
        g.DrawString(_completedText, valueFont, completedBrush, Width - 12 - completedSize.Width, 100);
    }

    /// <summary>画一行「字段名 + 值」，字段名固定宽度保证多卡片纵向对齐。</summary>
    private void DrawRow(
        Graphics g,
        string caption,
        string value,
        int y,
        Font captionFont,
        Font valueFont,
        Brush captionBrush,
        Brush valueBrush)
    {
        g.DrawString(caption, captionFont, captionBrush, 12, y + 1);
        g.DrawString(value, valueFont, valueBrush, 52, y);
    }
}

/// <summary>
/// 可垂直滚动的机器人卡片列表。内部用一个 <see cref="FlowLayoutPanel"/>
/// 承载卡片：它自带滚动、自动布局与子控件顺序管理，不需要手写定位逻辑。
/// <para>
/// <b>与地图的联动是双向的，但只有一个真相源：</b>
/// 选中对象始终是 <c>MainForm._selectedRobot</c>。列表只做两件事——
/// 把当前选中编号画成高亮，以及在用户点击卡片时把编号<b>上报</b>出去。
/// 卡片自己绝不保存「我是不是选中的」以外的任何决策状态。
/// </para>
/// </summary>
public sealed class RobotCardList : Panel
{
    private readonly FlowLayoutPanel _flow;
    private readonly Dictionary<int, RobotCard> _cards = new();

    /// <summary>用户点击某张卡片时上报该机器人（选中切换由 MainForm 决定）。</summary>
    public event EventHandler<IRobot>? RobotSelected;

    /// <summary>用户点击某张卡片的「启动 / 停止」按钮。</summary>
    public event EventHandler<IRobot>? RobotStartStopRequested;

    /// <summary>用户点击某张卡片的「删除」按钮。</summary>
    public event EventHandler<IRobot>? RobotDeleteRequested;

    public RobotCardList()
    {
        BackColor = UiTheme.Panel;

        _flow = new FlowLayoutPanel
        {
            Dock = DockStyle.Fill,
            FlowDirection = FlowDirection.TopDown,
            WrapContents = false,
            AutoScroll = true,
            BackColor = UiTheme.Panel,
            Padding = new Padding(0),
        };
        _flow.SizeChanged += (_, _) => ResizeCards();
        Controls.Add(_flow);
    }

    /// <summary>卡片数量（含未显示的），供探针核对「每台车都有卡片」。</summary>
    public int CardCount => _cards.Count;

    /// <summary>取编号对应的卡片（无则 null），供探针读取选中态。</summary>
    public RobotCard? CardOf(int robotId) => _cards.TryGetValue(robotId, out var card) ? card : null;

    /// <summary>
    /// 用最新机器人列表刷新全部卡片：按编号复用卡片实例，删除已不存在的，
    /// 顺序与传入列表一致。仅 UI 线程调用。
    /// </summary>
    public void Update(IEnumerable<IRobot> robots, int selectedId, RobotCardContext context)
    {
        var list = robots as IReadOnlyList<IRobot> ?? robots.ToList();

        // 先移除已经不存在于车队的卡片（换车队/减少台数/单台删除时）。
        foreach (var id in _cards.Keys.Where(id => list.All(r => r.Id != id)).ToArray())
        {
            var stale = _cards[id];
            stale.Click -= OnCardClick;
            stale.StartStopRequested -= OnCardStartStopRequested;
            stale.DeleteRequested -= OnCardDeleteRequested;
            _flow.Controls.Remove(stale);
            stale.Dispose();
            _cards.Remove(id);
        }

        for (var i = 0; i < list.Count; i++)
        {
            var robot = list[i];
            if (!_cards.TryGetValue(robot.Id, out var card))
            {
                card = new RobotCard();
                card.Click += OnCardClick;
                card.StartStopRequested += OnCardStartStopRequested;
                card.DeleteRequested += OnCardDeleteRequested;
                _cards[robot.Id] = card;
                _flow.Controls.Add(card);
            }

            card.Update(robot, robot.Id == selectedId, context);

            // 保持卡片顺序与车队顺序一致（SetChildIndex 对 FlowLayoutPanel 同样生效）。
            if (_flow.Controls.GetChildIndex(card) != i)
            {
                _flow.Controls.SetChildIndex(card, i);
            }
        }

        ResizeCards();
    }

    /// <summary>把编号对应的卡片滚进可视区（选中切换时调用，避免选中项藏在视口外）。</summary>
    public void ScrollTo(int robotId)
    {
        if (_cards.TryGetValue(robotId, out var card))
        {
            _flow.ScrollControlIntoView(card);
        }
    }

    private void OnCardClick(object? sender, EventArgs e)
    {
        if (sender is RobotCard { Robot: { } robot })
        {
            RobotSelected?.Invoke(this, robot);
        }
    }

    private void OnCardStartStopRequested(object? sender, IRobot robot)
        => RobotStartStopRequested?.Invoke(this, robot);

    private void OnCardDeleteRequested(object? sender, IRobot robot)
        => RobotDeleteRequested?.Invoke(this, robot);

    /// <summary>卡片宽度跟随列表宽度铺满（滚动条出现时 ClientSize 已扣除其占位）。</summary>
    private void ResizeCards()
    {
        var width = _flow.ClientSize.Width - 6;
        if (width <= 0)
        {
            return;
        }

        foreach (var card in _cards.Values)
        {
            if (card.Width != width)
            {
                card.Width = width;
            }
        }
    }
}




