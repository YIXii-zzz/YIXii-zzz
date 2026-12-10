using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.UI.Input;
using Rcs.UI.Rendering;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · View（WinForms 壳层控件）
// ═══════════════════════════════════════════════════════════════════
// 窗体上的可见控件与交互翻译，不含业务规则：
//   · GridViewControl.cs（本文件）—— 地图画布：缩放/平移/点击/键盘事件翻译，
//     只消费不可变快照，不持有 Robot；
//   · HmiWidgets.cs      —— 工业 HMI 配色 + 自绘小控件（分组面板/状态灯/遥测行）；
//   · PathfinderChoice.cs —— 算法下拉项包装（工厂 + 中文名，参数随界面刷新）；
//   · DestinationPickedEventArgs.cs —— 点击选格事件数据。
// 主窗体 MainForm.cs 是组合根：装配控件、转发事件、读快照刷新遥测。
// 依赖方向：View → Rendering + Rcs.Core；键位映射在 RCS/Input/DriveKeyMap.cs。
// ═══════════════════════════════════════════════════════════════════

namespace Rcs.UI.Controls;

/// <summary>
/// 栅格视图控件：滚轮以光标为锚点缩放、左键拖拽平移、双击复位。
/// <para>
/// 职责边界很窄：它只负责「把快照画出来」和「把鼠标/键盘事件翻译成上层能用的语义」。
/// 它<b>不知道</b>仿真是怎么跑的，也不持有 <c>Robot</c> 实例，
/// 只接受不可变的 <see cref="RobotSnapshot"/> 列表，因此测试时可以直接喂假数据。
/// </para>
/// <para>
/// 双缓冲由 <see cref="ControlStyles"/> 控制，绘制全部走 <see cref="OnPaint"/>。
/// </para>
/// </summary>
public sealed class GridViewControl : Control
{
    /// <summary>
    /// 每一格滚轮的缩放倍率。取 1.15 而不是 2 是为了让缩放「平滑」：
    /// 2 倍会让用户从全图到单格只需要几次滚动，很难停在想要的级别。
    /// </summary>
    private const double WheelZoomStep = 1.15d;

    /// <summary>
    /// 场景渲染管线。控件只通过它画图，<b>不知道</b>具体有哪些图层、
    /// 也不知道底层是 SkiaSharp 还是别的什么引擎。
    /// 这是「绘图引擎与业务逻辑分离」在 UI 层的落点：
    /// 想换成 Direct2D 或换成离屏导出，只需换一个管线实现，控件代码不动。
    /// </summary>
    private readonly SceneRenderer _scene;

    /// <summary>
    /// SkiaSharp 的离屏画布载体，每帧绘制都画在它上面，再整张贴到屏幕。
    /// 复用同一张位图可避免每帧分配，尺寸变化时才重建。
    /// </summary>
    private Bitmap? _backBuffer;

    /// <summary>是否正在拖拽平移。为 true 时鼠标移动才会改变视图原点。</summary>
    private bool _panning;

    /// <summary>
    /// 左键按下时的屏幕位置。用于区分「拖拽平移」与「单击设目的地」：
    /// 起手点与松手点距离小于阈值就当作点击，否则当作拖拽。
    /// </summary>
    private Point _pressPosition;

    /// <summary>上一次鼠标位置。平移算的是「增量」，所以每帧都要更新它。</summary>
    private Point _panAnchor;

    /// <summary>
    /// 认定为「单击」而非「拖拽」的最大像素位移。
    /// <para>
    /// 手不可能完全静止，按住时总会抖动一两像素；取 4px 既能滤掉这种抖动，
    /// 又不会误伤那些想微调位置的人 —— 他们拖的距离通常远大于 4px。
    /// </para>
    /// </summary>
    private const int ClickTolerancePixels = 4;

    /// <summary>
    /// 首次铺满标记。控件在设计器里创建时尺寸是 0，此时调 FitTo 会算出无意义的值，
    /// 所以要等 <see cref="OnSizeChanged"/> 拿到真实尺寸后再做一次 FitTo；
    /// 做完就把标记翻掉，否则用户手动缩放的结果会被窗口变化不断重置。
    /// </summary>
    private bool _initialFitPending = true;

    /// <summary>待绘制的机器人快照。只读引用，不持有锁。</summary>
    private IReadOnlyList<RobotSnapshot> _robots = Array.Empty<RobotSnapshot>();

    /// <summary>
    /// 当前高亮的机器人编号。保存在控件侧而不是渲染器侧，
    /// 因为拉取数据时应以控件为单位保持完整状态，渲染器每帧重新组装。
    /// </summary>
    private int? _highlightedRobotId;

    /// <summary>当前障碍地图，null 表示不画障碍层。</summary>
    private GridObstacleMap? _obstacleMap;

    /// <summary>当前寻路目标格，null 表示未指定目的地。</summary>
    private GridPoint? _goalCell;

    private RobotPhysicalSpec? _robotSpec;

    private bool _showClearance;

    /// <summary>是否绘制剩余路径虚线；默认关闭，工具栏可开。</summary>
    private bool _showRoute = false;

    /// <summary>当前寻路算法名，用于给路径选择区分度高的配色。</summary>
    private string? _algorithmName;

    /// <summary>
    /// 构造控件。
    /// <para>
    /// <c>AllPaintingInWmPaint</c> + <c>UserPaint</c> + <c>OptimizedDoubleBuffer</c> 三件套
    /// 是自绘控件避免闪烁的标准配置：它把绘制全部收拢到 OnPaint，
    /// 并在内存里先合成完毕再一次性上屏。
    /// </para>
    /// </summary>
    public GridViewControl(GridDefinition grid)
    {
        Viewport = new GridViewport(grid);

        // 组合根：具体图层在此装配。控件只管拿这个管线去画。
        _scene = new SceneRenderer();

        SetStyle(
            ControlStyles.AllPaintingInWmPaint
            | ControlStyles.OptimizedDoubleBuffer
            | ControlStyles.UserPaint
            | ControlStyles.ResizeRedraw,
            true);

        BackColor = Color.FromArgb(0x10, 0x15, 0x1C);
        TabStop = true;
    }

    /// <summary>
    /// 世界坐标（米）与屏幕像素之间的双向换算器。
    /// 所有绘制都先用它换算，因此缩放/平移天然对所有图层一致。
    /// </summary>
    public GridViewport Viewport { get; }

    /// <summary>视图状态（缩放或平移）变化时触发，供外部同步状态栏。</summary>
    public event EventHandler? ViewChanged;

    /// <summary>更新机器人快照并重绘。由重绘定时器在 UI 线程调用。</summary>
    public void SetRobots(IReadOnlyList<RobotSnapshot> robots)
    {
        _robots = robots ?? Array.Empty<RobotSnapshot>();
        Invalidate();
    }

    /// <summary>
    /// 设置高亮的机器人（当前被键盘控制的那台）。
    /// <para>
    /// 这里不再需要判断是否“真的变了”：高亮值只是存到字段里，
    /// 下一帧组装 <see cref="SceneContext"/> 时自然带上，不会额外触发重绘。
    /// </para>
    /// </summary>
    public void SetHighlightedRobot(int? robotId) => _highlightedRobotId = robotId;

    /// <summary>设置障碍地图并重绘。传 null 关闭障碍层。</summary>
    public void SetObstacleMap(GridObstacleMap? map)
    {
        _obstacleMap = map;
        Invalidate();
    }

    /// <summary>设置寻路目标格并重绘。传 null 清除目的地标记。</summary>
    public void SetGoal(GridPoint? goal)
    {
        _goalCell = goal;
        Invalidate();
    }

    /// <summary>
    /// 设置车体物理参数。渲染层靠它把「米」换成「像素」，从而画出与实车一致的比例。
    /// <para>
    /// 必须传真实的车体规格：画面上看到的车身边界，就是碰撞判定认定的边界。
    /// 两处尺寸不一致会造成「看着没碰到却判定撞了」这种无法解释的现象。
    /// </para>
    /// </summary>
    public void SetRobotSpec(RobotPhysicalSpec? spec)
    {
        _robotSpec = spec;
        Invalidate();
    }

    /// <summary>
    /// 是否绘制安全包络圈（外接圆 + 安全边距）。
    /// <para>
    /// 打开后能直接看到「车体旋转时扫过的区域」——它比车身本身大得多，
    /// 这正是原地转弯需要额外净空的原因，比讲理论直观。
    /// </para>
    /// </summary>
    public void SetClearanceVisible(bool visible)
    {
        _showClearance = visible;
        Invalidate();
    }

    /// <summary>是否绘制剩余路径虚线。关闭后只画车体与目标，地图更干净。</summary>
    public void SetRouteVisible(bool visible)
    {
        _showRoute = visible;
        Invalidate();
    }

    /// <summary>
    /// 设置当前寻路算法名，用于给路径换个颜色。
    /// <para>
    /// 两种算法算出的路径<b>长度相同</b>，但具体走法常常不同；
    /// 用不同颜色画出来后，切换下拉框时能直接看到线条变了，不用只靠数字对比。
    /// </para>
    /// </summary>
    public void SetRouteAlgorithm(string? algorithmName)
    {
        _algorithmName = algorithmName;
        Invalidate();
    }

    /// <summary>键盘方向键按下。原始事件，去重由上层状态机负责。</summary>
    public event EventHandler<Keys>? DriveKeyDown;

    /// <summary>键盘方向键抬起。</summary>
    public event EventHandler<Keys>? DriveKeyUp;

    /// <summary>
    /// 让方向键走 KeyDown 而不是被 WinForms 当作焦点导航。
    /// 不重写这里，方向键会被父容器吃掉，OnKeyDown 根本不会触发。
    /// </summary>
    /// <summary>
    /// 键盘事件处理：必须重写 <see cref="IsInputKey"/>，否则方向键会被 WinForms
    /// 当成「焦点导航」提前吃掉，<see cref="OnKeyDown"/> 根本不会触发。
    /// 这是 WinForms 下用方向键控制最容易踩的坑。
    /// </summary>
    protected override bool IsInputKey(Keys keyData)
    {
        return DriveKeyMap.IsDriveKey(keyData) || base.IsInputKey(keyData);
    }

    /// <summary>
    /// 方向键按下。
    /// <para>
    /// <c>Handled</c> 与 <c>SuppressKeyPress</c> 同时置位：前者阻止冒泡，
    /// 后者阻止 WinForms 再生成一个 <c>KeyPress</c>（否则会听到系统提示音）。
    /// </para>
    /// </summary>
    protected override void OnKeyDown(KeyEventArgs e)
    {
        base.OnKeyDown(e);

        if (DriveKeyMap.IsDriveKey(e.KeyCode))
        {
            // 阻止方向键继续冒泡导致滚动或焦点跳转。
            e.Handled = true;
            e.SuppressKeyPress = true;
            DriveKeyDown?.Invoke(this, e.KeyCode);
        }
    }

    /// <summary>方向键抬起。上层据此结算「这次按住了多久」。</summary>
    protected override void OnKeyUp(KeyEventArgs e)
    {
        base.OnKeyUp(e);

        if (DriveKeyMap.IsDriveKey(e.KeyCode))
        {
            e.Handled = true;
            e.SuppressKeyPress = true;
            DriveKeyUp?.Invoke(this, e.KeyCode);
        }
    }

    /// <summary>
    /// 失焦时通知上层清空按键状态。
    /// <para>
    /// 这是个真实存在的手感 bug：按住上键的同时 Alt+Tab 切走，
    /// Windows 不会补发 KeyUp（因为那个键在窗口重新获得焦点前已经“松”了），
    /// 机器人的输入状态机就会永远以为上键还按着，回来时发现它已经跑到了地图边界。
    /// </para>
    /// </summary>
    public event EventHandler? DriveFocusLost;

    /// <summary>失去焦点：通知上层重置输入。</summary>
    protected override void OnLostFocus(EventArgs e)
    {
        base.OnLostFocus(e);
        DriveFocusLost?.Invoke(this, EventArgs.Empty);
    }

    /// <summary>
    /// 获得焦点时重绘。焦点的有无会影响是否需要提示“点击此处以键盘控制”，
    /// 目前虽未画提示，但保留重绘可以保证以后加提示时不用再改事件链。
    /// </summary>
    protected override void OnGotFocus(EventArgs e)
    {
        base.OnGotFocus(e);
        Invalidate();
    }

    /// <summary>
    /// 绘制流程（SkiaSharp 版）：
    /// <list type="number">
    ///   <item>SkiaSharp 先把整幅画面画进一张离屏位图；</item>
    ///   <item>再用 GDI+ 把这张位图一次性贴到屏幕上。</item>
    /// </list>
    /// <para>
    /// 之所以还要经过 GDI+ 这一步：WinForms 的 <see cref="Control.OnPaint"/> 只提供
    /// <see cref="Graphics"/>，而官方 <c>SkiaSharp.Views.WindowsForms</c> 包只发布
    /// 面向 .NET Framework 的资产，在 net10.0-windows 上会报 NU1701。
    /// 所以这里就用位图作为两个绘图世界的交接面。
    /// </para>
    /// <para>
    /// 离屏位图按需创建并复用：窗口尺寸不变时不再重新分配，
    /// 避免每帧 new 一张位图造成 GC 抖动（这正是「动画实现原理」里要避免的掉帧来源）。
    /// </para>
    /// </summary>
    protected override void OnPaint(PaintEventArgs e)
    {
        // 尺寸为 0 时无事可做，直接返回（例如最小化）。
        if (ClientSize.Width <= 0 || ClientSize.Height <= 0)
        {
            return;
        }

        EnsureBackBuffer(ClientSize.Width, ClientSize.Height);

        // 每一帧组装一次不可变上下文，再交给管线。
        // 注意这里是「把数据推给引擎」，而不是「让引擎来拿数据」，
        // 因此渲染层对业务层/UI 层零依赖，可以单独测试、单独替换。
        var context = new SceneContext(
            Viewport,
            _robots,
            _highlightedRobotId,
            _obstacleMap,
            _goalCell,
            _algorithmName,
            _robotSpec,
            _showClearance,
            _showRoute);

        // 用 SkiaSharp 一次性画完整帧，结果留在 _backBuffer 的像素里。
        SkiaBitmapSurface.DrawOn(_backBuffer!, canvas => _scene.Draw(canvas, context));

        // 交给 GDI+ 贴屏。这里不做任何缩放，保持 1:1 以保证清晰。
        e.Graphics.DrawImageUnscaled(_backBuffer!, 0, 0);
    }

    /// <summary>
    /// 确保离屏位图存在且尺寸匹配。
    /// 位图格式固定为 <see cref="System.Drawing.Imaging.PixelFormat.Format32bppPArgb"/>，
    /// 因为它与 SkiaSharp 的 Bgra8888 + Premul 逐字节对应，可以直接共享内存、零转换。
    /// </summary>
    private void EnsureBackBuffer(int width, int height)
    {
        if (_backBuffer is not null && _backBuffer.Width == width && _backBuffer.Height == height)
        {
            return;
        }

        _backBuffer?.Dispose();
        _backBuffer = new Bitmap(width, height, System.Drawing.Imaging.PixelFormat.Format32bppPArgb);
    }

    /// <summary>
    /// 尺寸变化。首次拿到有效尺寸时铺满显示，之后用户缩放的结果不再被重置。
    /// <para>
    /// 【必须等句柄创建】Dock 布局在控件加入 Controls 时就触发 OnSizeChanged，
    /// 那时右侧管理台还没参与布局，拿到的是「未扣右侧栏」的偏大尺寸——
    /// 初始铺满按它计算会偏大约 20%，而标记已翻掉不再重算。
    /// 症状是启动缩放 44.1 px/m、点「重置视图」变 36.5：按钮本身没坏，
    /// 是初始值错了，重置反而显得「画面突然变小」。
    /// 句柄创建发生在窗体布局完成之后，此时 ClientSize 才是最终值。
    /// </para>
    /// </summary>
    protected override void OnSizeChanged(EventArgs e)
    {
        base.OnSizeChanged(e);
        TryInitialFit();
    }

    /// <inheritdoc/>
    protected override void OnHandleCreated(EventArgs e)
    {
        base.OnHandleCreated(e);
        TryInitialFit();
    }

    private void TryInitialFit()
    {
        if (_initialFitPending && IsHandleCreated && ClientSize.Width > 0 && ClientSize.Height > 0)
        {
            _initialFitPending = false;
            ResetView();
        }
    }

    /// <summary>
    /// 左键按下开始平移，同时抢焦点 —— 用户点一下地图就能用键盘控制，
    /// 不用先点一下窗口标题栏，这对演示很重要。
    /// <para>
    /// 这里先记下起手坐标，等鼠标抬起时再判断这次究竟是拖拽还是单击。
    /// 既要支持拖拽平移、又要支持单击设目的地，就只能靠位移量区分。
    /// </para>
    /// </summary>
    protected override void OnMouseDown(MouseEventArgs e)
    {
        base.OnMouseDown(e);
        Focus();

        if (e.Button == MouseButtons.Left)
        {
            _panning = true;
            _panAnchor = e.Location;
            _pressPosition = e.Location;
            Cursor = Cursors.SizeAll;
        }
    }

    /// <summary>
    /// 拖拽平移。算的是「本次与上次的位移增量」而非绝对位置，
    /// 这样即使拖得很快也不会因为丢帧而跟手偏差累积。
    /// </summary>
    protected override void OnMouseMove(MouseEventArgs e)
    {
        base.OnMouseMove(e);

        if (!_panning)
        {
            return;
        }

        Viewport.Pan(e.X - _panAnchor.X, e.Y - _panAnchor.Y);
        _panAnchor = e.Location;
        Invalidate();
        ViewChanged?.Invoke(this, EventArgs.Empty);
    }

    /// <summary>
    /// 左键抬起：结束平移。若整个过程几乎没移动，就当作一次「设置目的地」的单击。
    /// <para>
    /// 为什么在抬起时判定而不是在按下时？因为按下时还无法知道用户接下来会不会拖。
    /// 只有等到松手才能看到总位移，从而区分两种意图。
    /// </para>
    /// </summary>
    protected override void OnMouseUp(MouseEventArgs e)
    {
        base.OnMouseUp(e);

        if (e.Button != MouseButtons.Left)
        {
            return;
        }

        _panning = false;
        Cursor = Cursors.Default;

        var moved = Math.Abs(e.X - _pressPosition.X) + Math.Abs(e.Y - _pressPosition.Y);
        if (moved <= ClickTolerancePixels)
        {
            // 把「点到了哪一格」也一并算好传出去，UI 不用再碰坐标换算。
            var cell = Viewport.ScreenToCell(new PointF(e.X, e.Y));
            DestinationPicked?.Invoke(this, new DestinationPickedEventArgs(cell, e.Location));
        }
    }

    /// <summary>
    /// 用户单击地图选定了某个格子（可能是目的地，也可能非法）。
    /// <para>
    /// 控件只负责「屏幕坐标 → 格子」这一步，至于这一格能不能去、该怎么走，
    /// 全部交给上层（<see cref="Core.Navigation.DestinationPlanner"/>）。
    /// 控件因此不需要引用任何寻路类型。
    /// </para>
    /// </summary>
    public event EventHandler<DestinationPickedEventArgs>? DestinationPicked;

    /// <summary>
    /// 滚轮缩放，<b>以光标位置为锚点</b>：光标下的那个世界坐标点在缩放前后保持不动。
    /// 这是地图类控件的标准手感；若以画布中心缩放，用户想放大右上角就会很难受。
    /// <para>
    /// 具体数学在 <see cref="GridViewport.ZoomAt"/> 里，本方法只负责把事件翻译成参数。
    /// </para>
    /// </summary>
    protected override void OnMouseWheel(MouseEventArgs e)
    {
        base.OnMouseWheel(e);

        var factor = e.Delta > 0 ? WheelZoomStep : 1d / WheelZoomStep;
        Viewport.ZoomAt(new PointF(e.X, e.Y), factor);
        Invalidate();
        ViewChanged?.Invoke(this, EventArgs.Empty);
    }

    /// <summary>双击左键恢复初始视图（铺满居中）。</summary>
    protected override void OnMouseDoubleClick(MouseEventArgs e)
    {
        base.OnMouseDoubleClick(e);

        if (e.Button == MouseButtons.Left)
        {
            ResetView();
        }
    }

    /// <summary>缩放并居中，恢复初始视图。</summary>
    public void ResetView()
    {
        if (ClientSize.Width <= 0 || ClientSize.Height <= 0)
        {
            return;
        }

        Viewport.FitTo(ClientSize.Width, ClientSize.Height, marginPixels: 20f);
        Invalidate();
        ViewChanged?.Invoke(this, EventArgs.Empty);
    }

    /// <summary>
    /// 释放资源。管线会连带释放其内部各图层持有的 SkiaSharp 原生资源
    /// （画笔、字体都是非托管句柄，不释放会泄漏非托管内存）。
    /// </summary>
    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            _scene.Dispose();
            _backBuffer?.Dispose();
            _backBuffer = null;
        }

        base.Dispose(disposing);
    }
}
