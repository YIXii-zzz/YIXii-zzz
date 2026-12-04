namespace Rcs.Core.Robots;

/// <summary>
/// 一段「直行到必须停车处」的<b>解析速度曲线</b>：起始速度 → 加速 → 巡航 → 减速到 0。
/// <para>
/// <b>为什么用解析式而不是逐帧积分：</b>预测要在每步为每台车算一次未来轨迹。
/// 若照 <c>AdvanceAuto</c> 那样按 10 ms 逐帧积分，5 秒时域就是 500 次迭代乘以全队台数，
/// 冲突检查会被预测本身拖垮。加速度受限的运动在「两个停车点之间」的形状是确定的
/// 梯形/三角形，时间-弧长关系有闭式解，一次算完即可。
/// </para>
/// <para>
/// <b>与真实积分的差异：</b>真实控制每步离散、有反应延迟、会被交通限速临时压低。
/// 这里的曲线是「不受干扰时最快能达到」的理想曲线，所以预测到达时间只会偏早不会偏晚。
/// 预约表按它取时间窗时再叠加安全余量，方向是安全的（宁可多等，不会漏判冲突）。
/// </para>
/// </summary>
internal readonly struct MotionProfile
{
    private readonly double _acceleration;
    private readonly double _startSpeed;
    private readonly double _peakSpeed;
    private readonly double _accelDistance;
    private readonly double _accelTime;
    private readonly double _cruiseDistance;
    private readonly double _length;

    /// <summary>走完全段所需时间（秒），末速为 0。</summary>
    public double TotalTime { get; }

    private MotionProfile(
        double acceleration,
        double startSpeed,
        double peakSpeed,
        double accelDistance,
        double accelTime,
        double cruiseDistance,
        double length,
        double totalTime)
    {
        _acceleration = acceleration;
        _startSpeed = startSpeed;
        _peakSpeed = peakSpeed;
        _accelDistance = accelDistance;
        _accelTime = accelTime;
        _cruiseDistance = cruiseDistance;
        _length = length;
        TotalTime = totalTime;
    }

    /// <summary>
    /// 按「起始速度 <paramref name="startSpeed"/>、加速度上限 <paramref name="acceleration"/>、
    /// 巡航上限 <paramref name="maxSpeed"/>、段长 <paramref name="length"/>」构造曲线。
    /// 段末速度恒为 0——调用方传进来的段，末点就是下一个必须停车的地方。
    /// </summary>
    public static MotionProfile ForLeg(
        double length, double startSpeed, double maxSpeed, double acceleration)
    {
        var a = Math.Max(acceleration, 1e-4d);
        var vmax = Math.Max(maxSpeed, 0d);
        var v0 = Math.Clamp(startSpeed, 0d, vmax);

        if (length <= 1e-9d)
        {
            return new MotionProfile(a, v0, v0, 0d, 0d, 0d, 0d, 0d);
        }

        // 能加速到巡航速度：梯形 —— 加速段 + 匀速段 + 减速段。
        var accelDistance = Math.Max(0d, ((vmax * vmax) - (v0 * v0)) / (2d * a));
        var decelDistance = (vmax * vmax) / (2d * a);
        if (accelDistance + decelDistance <= length)
        {
            var ta = Math.Max(0d, (vmax - v0) / a);
            var cruiseDistance = length - accelDistance - decelDistance;
            var tc = vmax > 1e-9d ? cruiseDistance / vmax : 0d;
            var td = vmax > 1e-9d ? vmax / a : 0d;
            return new MotionProfile(a, v0, vmax, accelDistance, ta, cruiseDistance, length, ta + tc + td);
        }

        // 段太短到不了巡航速度：三角形。峰值由「加速距离 + 减速距离 = 段长」解出。
        var peak = Math.Min(vmax, Math.Sqrt(Math.Max(0d, (a * length) + ((v0 * v0) / 2d))));
        var xa = Math.Max(0d, ((peak * peak) - (v0 * v0)) / (2d * a));
        var xd = (peak * peak) / (2d * a);
        var ta2 = Math.Max(0d, (peak - v0) / a);
        var xc = Math.Max(0d, length - xa - xd);
        var tc2 = peak > 1e-9d ? xc / peak : 0d;
        var td2 = peak > 1e-9d ? peak / a : 0d;
        return new MotionProfile(a, v0, peak, xa, ta2, xc, length, ta2 + tc2 + td2);
    }

    /// <summary>
    /// 段内弧长 <paramref name="distance"/> 处的到达时间。
    /// 三段分开求解：加速段用 <c>√(v0²+2ax)</c> 反解，巡航段线性，减速段按剩余距离反解。
    /// </summary>
    public double TimeAt(double distance)
    {
        if (distance <= 0d)
        {
            return 0d;
        }

        if (distance <= _accelDistance)
        {
            var v = Math.Sqrt((_startSpeed * _startSpeed) + (2d * _acceleration * distance));
            return Math.Max(0d, (v - _startSpeed) / _acceleration);
        }

        if (distance <= _accelDistance + _cruiseDistance)
        {
            if (_peakSpeed <= 1e-9d)
            {
                return _accelTime;
            }

            return _accelTime + ((distance - _accelDistance) / _peakSpeed);
        }

        var remaining = Math.Max(0d, _length - distance);
        var speed = Math.Sqrt(2d * _acceleration * remaining);
        var decelTime = _peakSpeed > 1e-9d ? (_peakSpeed - speed) / _acceleration : 0d;
        var cruiseTime = _peakSpeed > 1e-9d ? _cruiseDistance / _peakSpeed : 0d;
        return _accelTime + cruiseTime + Math.Max(0d, decelTime);
    }
}
