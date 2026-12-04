// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Motion（运动安全）
// ═══════════════════════════════════════════════════════════════════
// 把「想怎么走」与「能不能走」彻底分开的安全执行链：
//   · MotionRequest.cs（本文件）—— 运动请求（来源 + 期望速度 + 方向），
//     键盘与自动巡航都只能提请求，不能直接决定动没动；
//   · SafetyController.cs —— 独立安全控制器：三层防线（限速/常规制动/紧急制动），
//     输出 SafetyDecision（允许速度/净空/停车距离/减速度）；
//   · FootprintCollisionDetector.cs —— 车身占地碰撞检测：机器人是有长宽朝向
//     的矩形而非点，格心空闲不代表车身安全。
// 依赖方向：Motion → Grid / Geometry / Pathfinding / Robots（车体参数）。
// ═══════════════════════════════════════════════════════════════════

namespace Rcs.Core.Motion;

/// <summary>
/// 运动指令的<b>来源</b>。两种来源提出请求的方式不同，但请求本身走同一条执行链路。
/// <para>
/// <b>为什么要显式区分来源？</b>因为「谁在开车」决定了出问题该查哪里。
/// 改造前键盘与自动巡航各自一套运动逻辑，出现「键盘穿障碍、自动绕障碍」这种
/// 互相矛盾的行为时，无法判断是安全判定错了还是某条路径漏了判定。
/// 现在两条路径都必须经过 <see cref="SafetyController"/>，
/// 来源只用于诊断与界面显示，<b>不参与任何放行决策</b>——
/// 安全控制器不会因为「这是用户按的」就放宽标准。
/// </para>
/// </summary>
public enum MotionSource
{
    /// <summary>键盘（或界面虚拟按键）提出的请求。</summary>
    Manual,

    /// <summary>寻路结果沿折线巡航提出的请求。</summary>
    Automatic,
}

/// <summary>
/// 一次运动请求：<b>希望以多快的速度、朝哪个方向走</b>。
/// <para>
/// <b>这是本次改造的核心抽象，它把「想怎么走」与「能不能走」彻底分开。</b>
/// 改造前键盘直接调用 <c>DriveTrain.TryStepForward()</c>，
/// 那等于「按键自己决定机器人动不动」——安全检查根本没有插入的位置。
/// 现在按键只能构造一个请求，请求要经过安全控制器裁剪后才变成实际速度。
/// </para>
/// <para>
/// <b>为什么请求里是「速度」而不是「走一格」？</b>因为真实机器人的油门是连续的。
/// 用格子做指令单位，就必然出现「长按也是一格一格」的手感：
/// 每格都要重新发起一次指令，格心成了天然的中断点。
/// 改成速度请求后，长按只是「持续把目标速度设为巡航速度」，
/// 位移由积分自然产生，格心不再是任何特殊位置。
/// </para>
/// <para>
/// <b>为什么用 record struct？</b>它每帧都会被构造（10 ms 一次，每秒 100 个），
/// 值类型不产生堆分配。且不可变——请求一旦提出就不能被执行层偷偷改写，
/// 裁剪结果放在 <see cref="SafetyDecision"/> 里，原始意图始终可追溯。
/// </para>
/// </summary>
/// <param name="Source">谁提出的请求。</param>
/// <param name="DesiredSpeedMetersPerSecond">
/// 期望速度（m/s），非负。<b>0 表示「请求停车」</b>，而不是「没有请求」——
/// 松开按键必须表达为「目标速度归零」，这样才能触发制动减速而不是瞬间静止。
/// </param>
/// <param name="HeadingRadians">期望行进方向（弧度）。直行期间与车头朝向一致。</param>
public readonly record struct MotionRequest(
    MotionSource Source,
    double DesiredSpeedMetersPerSecond,
    double HeadingRadians)
{
    /// <summary>
    /// 构造一个「停车」请求：目标速度 0，方向保持当前朝向。
    /// <para>
    /// 松开前进键时用的就是它。<b>注意这不是「立即停止」</b>——
    /// 执行层收到 0 之后仍按制动减速度逐步降速，直到真正停稳。
    /// </para>
    /// </summary>
    public static MotionRequest Stop(MotionSource source, double headingRadians)
        => new(source, 0d, headingRadians);

    /// <summary>是否请求了前进（目标速度为正）。</summary>
    public bool WantsMotion => DesiredSpeedMetersPerSecond > 0d;
}
