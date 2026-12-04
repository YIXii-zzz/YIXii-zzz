using Rcs.Core.Grid;

namespace Rcs.Core.Robots;

/// <summary>
/// 机器人的物理参数：车体尺寸、安全边距、旋转能力。**全项目唯一的尺寸真源。**
/// <para>
/// <b>为什么必须集中到一处？</b>物理化之后，「机器人多大」这个数字会同时被三方使用：
/// 寻路要算安全距离、运动学要算转弯耗时、渲染要画车身和包络圈。
/// 如果三处各写一份常量，改一个尺寸就得靠记忆去找另外两处，
/// 而且必然出现「寻路以为车宽 0.13、渲染画成 0.26」这种静默不一致——
/// 表现出来就是机器人视觉上蹭到了货架，但测试全绿。
/// </para>
/// <para>
/// <b>坐标系约定</b>（与本项目其余部分一致）：单位米，X 向右、Y 向下，
/// 角度 0 表示朝东、π/2 表示朝南。车体是一个<b>有朝向的矩形</b>：
/// 长度沿车头方向，宽度垂直车头方向。
/// </para>
/// <para>
/// <b>关于「仿真尺寸 ≠ 实机尺寸」这件事，必须诚实说明：</b>
/// 实机车体是 486×380 mm。这个尺寸直接放进 0.55 m 的格子里有一个几何死结——
/// 车体绕自身中心旋转时扫过的是<b>外接圆</b>，半径 √(0.243² + 0.190²) = 0.3085 m，
/// 而格心到相邻格边界只有半格 0.275 m。0.3085 &gt; 0.275 意味着
/// <b>只要正交四邻里有一个货架或墙体，实车就转不过身</b>；
/// 而整圈边界格全是这种情况，机器人连起点 (0,29) 都转不了，永远走不出角落。
/// </para>
/// <para>
/// 因此本类对车体做<b>等比缩放</b>，缩放系数由几何约束反解得出
/// （见 <see cref="ScaleToFitRotation"/>），使 <c>外接圆半径 + 安全边距 ≤ 半格</c> 成立。
/// 缩放后：
/// </para>
/// <list type="bullet">
///   <item>车体 0.3356 × 0.2624 m（真实的 69.05%），<b>长宽比原样保留</b>，
///         渲染出的外形与实车完全一致；</item>
///   <item>外接圆 0.213 m + 边距 0.06 m = 0.273 m ≤ 半格 0.275 m，留 2 mm 余量抗浮点抖动；</item>
///   <item>纵向净空 0.322 m、侧向净空 0.084 m，都远大于 0.06 m 边距。</item>
/// </list>
/// <para>
/// 也就是说：<b>这只是长度单位的换算，不是对物理规律的妥协。</b>
/// 缩放的唯一后果是空间尺度与原车不同，而运动学行为
/// （加速—匀速—减速、停车—旋转—再加速）完全保真。
/// </para>
/// </summary>
public sealed record RobotPhysicalSpec
{
    /// <summary>
    /// 实机车体长度（米），沿车头方向。来源：实车图纸 486 mm。
    /// <para>不参与仿真计算，只作为缩放基准与 UI 展示，避免「仿真数字」与「实机数字」混淆。</para>
    /// </summary>
    public const double RealBodyLengthMeters = 0.486;

    /// <summary>实机车体宽度（米）。来源：实车图纸 380 mm。</summary>
    public const double RealBodyWidthMeters = 0.380;

    /// <summary>默认安全边距（米）。</summary>
    public const double DefaultSafetyMarginMeters = 0.06;

    /// <summary>
    /// 缩放余量（米）：让「外接圆 + 边距」比半格略小一点，
    /// 避免恰好相等时浮点误差把合法姿态判成越界。
    /// </summary>
    private const double RotationFitSlackMeters = 0.002;

    /// <summary>
    /// 缩放系数：仿真车体 / 实机车体。默认由 <see cref="ScaleToFitRotation"/> 反解得到。
    /// </summary>
    public double Scale { get; init; } = 1d;

    /// <summary>安全边距（米）：车身外轮廓到障碍物（货架）、到墙体之间必须保留的最小空隙。</summary>
    public double SafetyMarginMeters { get; init; } = DefaultSafetyMarginMeters;

    /// <summary>
    /// 原地旋转的最大角速度（弧度/秒）。默认 90 °/s = π/2 rad/s。
    /// <para>
    /// 演进：90 → 270（交互提速）→ 120（转向慢一点）→ 90（对齐文档：仓储 AGV 实机常见取值）。
    /// 实车靠左右轮差速原地打转，90 °/s 是实机额定能力，仿真不再做时间尺度压缩。
    /// </para>
    /// <para>
    /// 与角加速度 α 的关系：α 取 240 °/s² ≈ 2.67ω，加速到满速需 ω/α = 0.375 s。
    /// 临界角 θ* = ω²/α = 33.75°，90° 转弯走「加速—匀速—减速」梯形曲线，
    /// 能真正跑满 ω，参数不会“定得高却用不上”。
    /// </para>
    /// </summary>
    public double MaxAngularSpeedRadPerSecond { get; init; } = 2d * Math.PI / 4d;

    /// <summary>
    /// 原地旋转的角加速度（弧度/秒²）。默认 240 °/s² = 4π/3 rad/s²。
    /// <para>
    /// 电机从静止到额定轮速不可能瞬时完成，所以旋转同样是「加速—匀速—减速」三段。
    /// 加速到满速需 ω/α = 0.375 s，与线速度 v/a = 1 s 同节奏，
    /// 避免“直线已走远、转向还在磨”的割裂感。
    /// </para>
    /// </summary>
    public double AngularAccelerationRadPerSecondSquared { get; init; } = 4d * Math.PI / 3d;

    /// <summary>仿真车体长度（米），沿车头方向。</summary>
    public double BodyLengthMeters => RealBodyLengthMeters * Scale;

    /// <summary>仿真车体宽度（米），垂直车头方向。</summary>
    public double BodyWidthMeters => RealBodyWidthMeters * Scale;

    /// <summary>沿车头方向的半长。</summary>
    public double HalfLengthMeters => BodyLengthMeters / 2d;

    /// <summary>垂直车头方向的半宽。</summary>
    public double HalfWidthMeters => BodyWidthMeters / 2d;

    /// <summary>
    /// <b>外接圆半径</b>：车体绕自身中心旋转时扫过的最大半径（矩形对角线的一半）。
    /// <para>
    /// 注意它比半长还大：转弯时车头前方扫出去的是<b>斜角</b>，不是正前方。
    /// 这一点极易算错——如果按半长判安全距离，车角就会撞到货架。
    /// </para>
    /// </summary>
    public double CircumscribedRadiusMeters
        => Math.Sqrt((HalfLengthMeters * HalfLengthMeters) + (HalfWidthMeters * HalfWidthMeters));

    /// <summary>原地旋转需要的最小净空半径（外接圆半径 + 安全边距）。</summary>
    public double RotationClearanceMeters => CircumscribedRadiusMeters + SafetyMarginMeters;

    /// <summary>
    /// 沿格心直行时，车身侧面到「相邻格里的障碍物」之间的净空（已扣掉安全边距）。
    /// <para>
    /// 推导：直行时车头与走廊平行，横向伸出量就是 <see cref="HalfWidthMeters"/>；
    /// 相邻正交格的障碍物近边距格心正好半格，所以净空 = 半格 − 半宽 − 边距。
    /// 默认参数下 = 0.275 − 0.131 − 0.060 = <b>0.084 m</b> &gt; 0。
    /// </para>
    /// </summary>
    public double LateralClearanceWhenTravelling(GridDefinition grid)
        => (grid.CellMeters / 2d) - HalfWidthMeters - SafetyMarginMeters;

    /// <summary>
    /// 沿车头方向直行时，车头到「正前方格里的障碍物」之间的净空（已扣掉安全边距）。
    /// <para>
    /// 车停在格心、正前方格的近边距格心一个格宽，所以净空 = 格宽 − 半长 − 边距。
    /// 默认参数下 = 0.55 − 0.168 − 0.06 = <b>0.322 m</b> &gt; 0。
    /// </para>
    /// <para>
    /// 注意这里用的是「格宽」而不是「半格」：真正的障碍物在隔壁整格里，
    /// 本格边界只是网格线，不是墙。改造过程中曾误用半格当作纵向约束，
    /// 结果算出 0.032 m 的假缺口并据此错误地判定直行不安全。
    /// </para>
    /// </summary>
    public double LongitudinalClearanceWhenTravelling(GridDefinition grid)
        => grid.CellMeters - HalfLengthMeters - SafetyMarginMeters;

    /// <summary>
    /// 在给定格距下，机器人沿格心直行是否放得下（横向与纵向净空都 &gt; 0）。
    /// <para>
    /// 这个断言写在代码里而不是文档里：如果哪天有人把格距改小、或者把车体改大，
    /// 这里会立刻暴露矛盾，而不是等到仿真里出现「车穿模」才发现。
    /// </para>
    /// </summary>
    public bool FitsInHalfCorridor(GridDefinition grid)
        => LateralClearanceWhenTravelling(grid) > 0d && LongitudinalClearanceWhenTravelling(grid) > 0d;

    /// <summary>
    /// 在给定格距下，机器人能否在「正交四邻全是障碍」的紧身格心完成原地旋转。
    /// <para>
    /// 判定：四邻格障碍物的近边距格心 = 半格。默认参数下半格 0.275 m ≥ 旋转净空 0.273 m，成立。
    /// <b>整个缩放系数就是为了让这一条成立而选出来的。</b>
    /// </para>
    /// </summary>
    public bool CanRotateInTightCell(GridDefinition grid)
        => (grid.CellMeters / 2d) >= RotationClearanceMeters;

    /// <summary>
    /// 完成指定角度的原地旋转所需的纯运动时间（秒），按「加速—匀速—减速」梯形曲线计算。
    /// <para>两种情况：</para>
    /// <list type="bullet">
    ///   <item><b>角度太小</b>（来不及加到角速度上限）：三角形曲线，t = 2√(θ/α)；</item>
    ///   <item><b>角度够大</b>：梯形曲线，t = θ/ω + ω/α
    ///         （加速与减速段内平均角速度只有 ω/2，各损失 ω/(2α)）。</item>
    /// </list>
    /// <para>
    /// 临界角 θ* = ω²/α。默认 ω = π/2、α = π，θ* = π/4 ≈ 45°。
    /// 因此 90° 转弯走梯形：t = (π/2)/(π/2) + (π/2)/π = 1.0 + 0.5 = <b>1.5 s</b>。
    /// </para>
    /// </summary>
    public double RotationTimeSeconds(double angleRadians)
    {
        var angle = Math.Abs(angleRadians);
        if (angle <= 0d)
        {
            return 0d;
        }

        var omega = MaxAngularSpeedRadPerSecond;
        var alpha = AngularAccelerationRadPerSecondSquared;
        if (omega <= 0d || alpha <= 0d)
        {
            // 未设旋转能力（角速度或角加速度为 0）时的退化处理：
            // 视为"不消耗时间"，让调用方仍能算出结果而不是拿到无穷大。
            return 0d;
        }

        var criticalAngle = (omega * omega) / alpha;
        if (angle <= criticalAngle)
        {
            return 2d * Math.Sqrt(angle / alpha);
        }

        return (angle / omega) + (omega / alpha);
    }

    /// <summary>
    /// 反解缩放系数：求出「能让原地旋转放得下」的最大等比缩放。
    /// <para>
    /// 约束 <c>外接圆半径 × k + 边距 ≤ 半格 − 余量</c>，即
    /// <c>k ≤ (半格 − 边距 − 余量) / 实车外接圆半径</c>。
    /// 取等号即得最长可用的车体，从而在满足约束的前提下尽可能贴近实车比例。
    /// </para>
    /// <para>
    /// <b>为什么用"最大"而不是随便取个小值？</b>因为缩放越大，机器人视觉上越接近实车，
    /// 安全边距占车身尺寸的比例也越合理。这条约束是唯一的硬限制，取满它最合理。
    /// </para>
    /// </summary>
    public static double ScaleToFitRotation(GridDefinition grid, double safetyMarginMeters)
    {
        ArgumentNullException.ThrowIfNull(grid);

        var realCircumscribed = Math.Sqrt(
            (RealBodyLengthMeters * RealBodyLengthMeters / 4d)
            + (RealBodyWidthMeters * RealBodyWidthMeters / 4d));

        var maxRadius = (grid.CellMeters / 2d) - safetyMarginMeters - RotationFitSlackMeters;

        if (maxRadius <= 0d || realCircumscribed <= 0d)
        {
            // 约束本身无解（格距太小或边距太大）。返回 1 表示"不缩放"，
            // 由 CanRotateInTightCell 在运行时暴露失败，而不是在这里抛异常打断整个应用。
            return 1d;
        }

        return maxRadius / realCircumscribed;
    }

    /// <summary>
    /// 默认参数：按 0.55 m 格距反解缩放系数，使原地旋转恰好可行。
    /// </summary>
    public static RobotPhysicalSpec Default { get; } = ForGrid(GridDefinition.Default);

    /// <summary>
    /// <b>原地旋转可行的最小格距（米）。</b>
    /// <para>
    /// 由 <see cref="ScaleToFitRotation"/> 的约束反解：<c>半格 &gt; 边距 + 余量</c>，
    /// 即 <c>格距 &gt; 2 × (边距 + 余量)</c>。低于此值时缩放系数无解，
    /// 车体会以「不缩放」的实车尺寸塞进更小的格子——<b>原地旋转永远不可行，
    /// 且不会抛任何异常</b>，表现为整车永久卡死。
    /// </para>
    /// <para>
    /// 公开它供地图文件校验使用：那里必须拒绝会让系统静默失效的格距，
    /// 而不是另写一份魔数（改边距时两处会失同步）。
    /// </para>
    /// </summary>
    public static double MinimumCellMeters => 2d * (DefaultSafetyMarginMeters + RotationFitSlackMeters);

    /// <summary>按指定格距构造默认参数。</summary>
    public static RobotPhysicalSpec ForGrid(GridDefinition grid)
    {
        ArgumentNullException.ThrowIfNull(grid);

        return new RobotPhysicalSpec
        {
            Scale = ScaleToFitRotation(grid, DefaultSafetyMarginMeters),
            SafetyMarginMeters = DefaultSafetyMarginMeters,
        };
    }
}
