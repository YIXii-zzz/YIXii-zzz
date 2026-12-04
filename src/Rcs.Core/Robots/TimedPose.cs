namespace Rcs.Core.Robots;

/// <summary>
/// 预测轨迹上的一个采样点：位置、朝向、距当前弧长，以及<b>到达该点所需时间</b>。
/// <para>
/// <b>为什么不能只用 <see cref="IRobot.SampleFuturePoses"/>：</b>那里只有几何位置与弧长，
/// 弧长除以速度并不等于真实到达时间——车会加速、会为转弯减速、会在拐角停稳再原地旋转。
/// 没有真实时间就只能做「格子独占」：一格被占，谁都不许进，哪怕对方两秒后才到。
/// 时空预约的全部前提是「每个位姿都有可信的到达时刻」，所以必须有这个类型。
/// </para>
/// </summary>
/// <param name="XMeters">车体中心 X（米，地图坐标）。</param>
/// <param name="YMeters">车体中心 Y（米，地图坐标）。</param>
/// <param name="HeadingRadians">朝向（弧度）。</param>
/// <param name="DistanceAlong">相对当前位置的弧长（米）。</param>
/// <param name="TimeSeconds">相对当前时刻的到达时间（秒，从 0 起算）。</param>
public readonly record struct TimedPose(
    double XMeters,
    double YMeters,
    double HeadingRadians,
    double DistanceAlong,
    double TimeSeconds);
