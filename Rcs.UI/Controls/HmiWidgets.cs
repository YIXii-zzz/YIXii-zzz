namespace Rcs.UI.Controls;

// ═══════════════════════════════════════════════════════════════════
// HmiWidgets.cs —— 工业 HMI 壳层的配色与自绘小控件
// ═══════════════════════════════════════════════════════════════════
// 合并自 UiTheme.cs / SectionPanel.cs / StatusBadge.cs / TelemetryRow.cs：
// 四个类型共同构成右侧「机器人管理台」的视觉单元，职责相近、互相引用，
// 放一个文件便于整体阅读与换肤。类型名保持不变，调用方零改动。
//   · UiTheme      —— 壳层配色（与画布 Rendering.Palette 取同一组值）；
//   · SectionPanel —— 带分组标题的面板（右侧栏基本单元）；
//   · StatusBadge  —— 状态指示灯（圆点 + 文本）；
//   · TelemetryRow —— 遥测行（字段名 + 等宽右对齐数值）。
// ═══════════════════════════════════════════════════════════════════

/// <summary>
/// WinForms 壳层的工业 HMI 配色。与渲染层 <c>Rendering.Palette</c> 分工：
/// 那边管画布内的 Skia 颜色（受像素级断言约束），这边管窗体控件。
/// 两处的背景/面板/强调色刻意取同一组值，保证壳与画布无缝衔接。
/// </summary>
internal static class UiTheme
{
    // ── 顶部 Header 深黑科技配色（参考图顶部导航条） ────────────────
    /// <summary>顶部导航 Header 底色（深黑科技色）。</summary>
    public static readonly Color HeaderBackground = Color.FromArgb(0x1E, 0x22, 0x2A);

    /// <summary>顶部导航分隔线与底边线。</summary>
    public static readonly Color HeaderLine = Color.FromArgb(0x2E, 0x34, 0x40);

    /// <summary>顶部标题白字。</summary>
    public static readonly Color HeaderTitle = Color.FromArgb(0xFF, 0xFF, 0xFF);

    /// <summary>顶部激活 Tab 底色（高辨识度活力橙）。</summary>
    public static readonly Color HeaderTabActive = Color.FromArgb(0xFF, 0x6B, 0x00);

    /// <summary>顶部激活 Tab 文字色（纯白）。</summary>
    public static readonly Color HeaderTabActiveText = Color.FromArgb(0xFF, 0xFF, 0xFF);

    /// <summary>顶部未激活 Tab 与次要信息文字色（浅冷灰）。</summary>
    public static readonly Color HeaderTabText = Color.FromArgb(0x9A, 0xA0, 0xAC);

    // ── 主体与面板明亮配色（参考图白色画布与浅灰面板） ────────────
    /// <summary>窗体底色（柔和浅灰白）。</summary>
    public static readonly Color Background = Color.FromArgb(0xF0, 0xF2, 0xF5);

    /// <summary>右侧属性面板/控制台底色（纯净白）。</summary>
    public static readonly Color Panel = Color.FromArgb(0xFF, 0xFF, 0xFF);

    /// <summary>输入框/卡片底色（清爽细腻浅灰底）。</summary>
    public static readonly Color Sunken = Color.FromArgb(0xF7, 0xF8, 0xFA);

    /// <summary>常规按钮底色（高对比纯白）。</summary>
    public static readonly Color Button = Color.FromArgb(0xFF, 0xFF, 0xFF);

    /// <summary>常规按钮边框色（清晰灰边框，绝非透明）。</summary>
    public static readonly Color ButtonBorder = Color.FromArgb(0xDC, 0xDF, 0xE6);

    /// <summary>分隔线/面板边框浅灰。</summary>
    public static readonly Color Line = Color.FromArgb(0xE4, 0xE7, 0xED);

    /// <summary>主文字（深黑灰，高对比度）。</summary>
    public static readonly Color Text = Color.FromArgb(0x1F, 0x23, 0x29);

    /// <summary>次级文字（字段名、单位、辅助说明）。</summary>
    public static readonly Color Muted = Color.FromArgb(0x60, 0x62, 0x66);

    // ── 品牌与功能强调色（高饱和、高对比度实色） ────────────────
    /// <summary>品牌橙色：主操作按钮（如导航、保存）、核心高亮。</summary>
    public static readonly Color AccentOrange = Color.FromArgb(0xFF, 0x6B, 0x00);

    /// <summary>工业黄：机器人标示、暂停提示、转向状态。</summary>
    public static readonly Color AccentYellow = Color.FromArgb(0xFA, 0xAD, 0x14);

    /// <summary>科技蓝：信息提示、单步、次级操作。</summary>
    public static readonly Color AccentBlue = Color.FromArgb(0x18, 0x90, 0xFF);

    /// <summary>告警红：停止按钮、寻路失败、异常状态。</summary>
    public static readonly Color Alert = Color.FromArgb(0xFF, 0x4D, 0x4F);

    /// <summary>完成绿：启动按钮、到达目标、就绪状态。</summary>
    public static readonly Color Success = Color.FromArgb(0x00, 0xB5, 0x78);
}

/// <summary>
/// 带分组标题的面板：工业 HMI 右侧栏的基本单元。
/// 顶部一条标题带（小号字 + 左侧橙色刻度块 + 底部细分隔线），下方是内容区。
/// 重写 DisplayRectangle 保证子控件无论如何 Dock 均在标题带下方，绝不遮挡标题文字。
/// </summary>
internal sealed class SectionPanel : Panel
{
    private const int HeaderHeight = 38;

    private string _title;

    public SectionPanel(string title)
    {
        _title = title;
        BackColor = UiTheme.Panel;
        Padding = new Padding(14, HeaderHeight + 8, 14, 10);
        SetStyle(ControlStyles.OptimizedDoubleBuffer | ControlStyles.AllPaintingInWmPaint | ControlStyles.ResizeRedraw, true);
    }

    /// <summary>重写内容显示矩形，强制子控件的布局原点在标题栏之后，彻底杜绝内容与标题重叠。</summary>
    public override Rectangle DisplayRectangle
    {
        get
        {
            var top = HeaderHeight + 8;
            return new Rectangle(14, top, Math.Max(0, Width - 28), Math.Max(0, Height - top - 8));
        }
    }

    /// <summary>更新标题并重绘标题带（如管理台标题跟随选中的机器人编号）。</summary>
    public void SetTitle(string title)
    {
        _title = title;
        Invalidate();
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);

        var g = e.Graphics;

        // 标题左侧的橙色刻度块：品牌组标识（参考图 RCS-Lite 橙色系）。
        using var accent = new SolidBrush(UiTheme.AccentOrange);
        g.FillRectangle(accent, 14, 10, 4, 18);

        using var titleBrush = new SolidBrush(UiTheme.Text);
        using var titleFont = new Font("Microsoft YaHei UI", 10.5f, FontStyle.Bold);
        g.DrawString(_title, titleFont, titleBrush, 26, 8);

        // 标题带底部细分隔线。
        using var line = new Pen(UiTheme.Line);
        g.DrawLine(line, 14, HeaderHeight - 1, Width - 15, HeaderHeight - 1);
    }
}

/// <summary>
/// 工业风状态指示灯面板：自绘一个小圆点 + 文本，代替原生 ToolStripStatusLabel
/// 只能变文字颜色的单调表达。运行状态一眼可读：绿=完成、黄=运动、蓝=待机、红=告警。
/// </summary>
internal sealed class StatusBadge : Control
{
    private Color _dotColor = UiTheme.Muted;
    private string _text = string.Empty;

    public StatusBadge()
    {
        SetStyle(
            ControlStyles.OptimizedDoubleBuffer
            | ControlStyles.AllPaintingInWmPaint
            | ControlStyles.UserPaint
            | ControlStyles.ResizeRedraw,
            true);
        BackColor = UiTheme.Panel;
        ForeColor = UiTheme.Text;
        Height = 28;
    }

    /// <summary>更新灯色与文本。仅 UI 线程调用。</summary>
    public void Set(Color dotColor, string text)
    {
        if (_dotColor == dotColor && _text == text)
        {
            return;
        }

        _dotColor = dotColor;
        _text = text;
        Invalidate();
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        g.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;

        var cy = Height / 2f;
        using var dot = new SolidBrush(_dotColor);
        g.FillEllipse(dot, 4, cy - 5, 10, 10);

        using var brush = new SolidBrush(ForeColor);
        using var font = new Font("Microsoft YaHei UI", 10.5f);
        var textSize = g.MeasureString(_text, font);
        g.DrawString(_text, font, brush, 20, cy - (textSize.Height / 2f));
    }
}

/// <summary>
/// 遥测行：左侧字段名（次级色）、右侧数值（等宽字体、右对齐）。
/// 工业 HMI 的「机器人管理台」表格式读数的最小单元。
/// 数值用 Consolas：等宽数字每帧刷新时宽度不抖动，扫读也更整齐。
/// </summary>
internal sealed class TelemetryRow : Control
{
    private readonly string _caption;
    private string _value = "—";
    private Color _valueColor = UiTheme.Text;

    public TelemetryRow(string caption)
    {
        _caption = caption;
        SetStyle(
            ControlStyles.OptimizedDoubleBuffer
            | ControlStyles.AllPaintingInWmPaint
            | ControlStyles.UserPaint
            | ControlStyles.ResizeRedraw,
            true);
        BackColor = UiTheme.Panel;
        Height = 30;
    }

    /// <summary>更新数值与颜色。值没变就不重绘，省掉 60FPS 下的无效刷新。</summary>
    public void Set(string value, Color? color = null)
    {
        var target = color ?? UiTheme.Text;
        if (_value == value && _valueColor == target)
        {
            return;
        }

        _value = value;
        _valueColor = target;
        Invalidate();
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        var cy = Height / 2f;

        using var captionBrush = new SolidBrush(UiTheme.Muted);
        using var captionFont = new Font("Microsoft YaHei UI", 10.5f);
        var captionSize = g.MeasureString(_caption, captionFont);
        g.DrawString(_caption, captionFont, captionBrush, 0, cy - (captionSize.Height / 2f));

        using var valueBrush = new SolidBrush(_valueColor);
        using var valueFont = new Font("Consolas", 11.5f);
        var valueSize = g.MeasureString(_value, valueFont);
        g.DrawString(_value, valueFont, valueBrush, Width - valueSize.Width, cy - (valueSize.Height / 2f));

        // 底部虚分隔线：表格感，但比实线轻。
        using var line = new Pen(UiTheme.Line) { DashStyle = System.Drawing.Drawing2D.DashStyle.Dot };
        g.DrawLine(line, 0, Height - 1, Width, Height - 1);
    }
}
