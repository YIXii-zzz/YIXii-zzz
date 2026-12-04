namespace Rcs.Core.Robots;

// ═══════════════════════════════════════════════════════════════════
// Kinematics.cs —— 一维运动学纯函数（直线 + 旋转，两套同形数学）
// ═══════════════════════════════════════════════════════════════════
// 合并自 RobotKinematics.cs 与 RotationKinematics.cs：两者是同一套
// 「加速度受限 + 制动距离反解」积分的直线版与角度版，放一起便于对照阅读。
// 类型名保持不变（RobotKinematics / RotationKinematics），调用方零改动。
// ═══════════════════════════════════════════════════════════════════

/// <summary>
/// 一维运动学：给定当前速度与剩余距离，推进一个时间步。
/// 纯函数，不依赖线程与 UI，可被确定性验证。
/// </summary>
public static class RobotKinematics
{
    public readonly record struct StepResult(double Speed, double Traveled);

    /// <summary>
    /// 推进一个时间步。
    /// 速度受三重约束：加速度上限、maxSpeed、以及制动距离 v²/(2a) 推导出的可刹速度，
    /// 三者的最小值保证机器人在终点前开始减速并精确停在终点。
    /// </summary>
    /// <param name="brakeAtEnd">
    /// 是否在终点制动。循环往复模式下为 false，此时不考虑制动距离，
    /// 速度只受加速度与 maxSpeed 约束，改速度上限随时生效。
    /// </param>
    public static StepResult Step(
        double speed,                                                           // 小车当前的实时瞬时速度
        double remaining,                                                       // 步骤 4 算出来的当前真正制动目标距离
        double maxSpeed,                                                        // 巡航最高限速（1.5 m/s）
        double acceleration,                                                   // 物理加速度（1.5 m/s²）
        double dt,                                                             // 仿真时间步长（固定 0.01 秒，即 10ms）
        bool brakeAtEnd = true)                                                 // 到终点是否需要刹停稳
    {
        if (remaining <= 0 || dt <= 0)                                          // 剩余距离走满或时间步长无效
        {
            return new StepResult(0, 0);                                        // 速度清零，位移为 0
        }

        // 物理公式 v = sqrt(2as) 反解：如果要在 remaining 距离内刚好停住，此刻允许开的最大安全速度
        var target = brakeAtEnd
            ? Math.Min(maxSpeed, Math.Sqrt(2 * acceleration * remaining))       // 在“最高限速 1.5”与“安全刹车线”之间取较小者
            : maxSpeed;

        var delta = acceleration * dt;                                          // 算出一个时间步长（10ms）内小车能改变的速度量 a·dt
        var next = speed < target
            ? Math.Min(speed + delta, target)                                   // 加速段：速度稳步爬升，但不超过目标限速
            : Math.Max(speed - delta, target);                                  // 减速段：速度稳步减小，降至目标速度

        var traveled = next * dt;                                               // 计算这 10ms 内小车轮子滚动的距离 Δs = v·dt
        if (traveled >= remaining)                                              // 【防冲过界硬锁定】：如果位移正好到达或超过终点
        {
            return new StepResult(0, remaining);                                // 位移精准锁定在终点格心上，速度立即归零停稳
        }

        return new StepResult(next, traveled);                                  // 正常步进：返回算好的下一步速度，以及前移的位移
    }
}

/// <summary>
/// 一维<b>角度</b>运动学：给定当前角速度与剩余角度，推进一个时间步。
/// 纯函数，不依赖线程与 UI，可被确定性验证。
/// <para>
/// <b>为什么需要它？</b>改造前机器人拐弯是「瞬间完成」的——路径折线的方向一变，
/// 朝向立刻跟上。物理世界里没有任何机构能做到这件事：机器人靠左右轮差速原地打转，
/// 角速度受电机转速限制，角加速度受扭矩与转动惯量限制。
/// 现实中的 90° 转弯必须经历「减速停车 → 加速旋转 → 匀速旋转 → 减速旋转 → 停住 → 重新加速起步」。
/// 这个类负责中间那三步的数学部分。
/// </para>
/// <para>
/// <b>与 <see cref="RobotKinematics"/> 的关系：</b>两者是同一套数学的平移——
/// 把「距离」换成「角度」、「速度」换成「角速度」、「加速度」换成「角加速度」，
/// 连制动距离公式 √(2αθ) 的形状都一一对应。刻意保持结构一致，
/// 是为了让读者看一个就懂两个，而不是维护两套风格不同的积分代码。
/// </para>
/// </summary>
public static class RotationKinematics
{
    /// <summary>一个时间步的旋转结果。</summary>
    /// <param name="AngularSpeed">步末角速度（rad/s），带符号。</param>
    /// <param name="RotatedRadians">本步实际转过的角度（带符号，与输入同号）。</param>
    /// <param name="Done">是否已到达目标角度。</param>
    public readonly record struct StepResult(double AngularSpeed, double RotatedRadians, bool Done);

    /// <summary>
    /// 推进一个时间步。
    /// <para>
    /// 角速度受三重约束：角加速度上限、最大角速度、以及由「制动角 θ_brake = ω²/(2α)」
    /// 反解出的可刹角速度。三者取最小值，保证旋转在目标角度处精确停住而不冲过头。
    /// </para>
    /// </summary>
    /// <param name="angularSpeed">当前角速度（rad/s），带符号。</param>
    /// <param name="remainingRadians">剩余还需转过的角度（带符号；符号与运动方向一致）。</param>
    /// <param name="maxAngularSpeed">最大角速度（rad/s，正数）。</param>
    /// <param name="angularAcceleration">角加速度（rad/s²，正数）。</param>
    /// <param name="dt">时间步长（秒）。</param>
    public static StepResult Step(
        double angularSpeed,
        double remainingRadians,
        double maxAngularSpeed,
        double angularAcceleration,
        double dt)
    {
        if (dt <= 0d)
        {
            return new StepResult(angularSpeed, 0d, Math.Abs(remainingRadians) <= 0d);
        }

        // 已到或已越过目标：视为完成，角速度直接归零。
        if (remainingRadians == 0d)
        {
            return new StepResult(0d, 0d, true);
        }

        // 运动方向由「剩余角度」的符号决定：剩余为正则正向转，为负则反向转。
        // 这样调用方不必额外传方向，也不会出现「角速度与剩余角度反向」这种自相矛盾的输入。
        var direction = Math.Sign(remainingRadians);
        var distanceLeft = Math.Abs(remainingRadians);

        // 当前角速度折算到「朝目标方向」的分量。若与目标方向相反，
        // 说明正在朝错误方向运动（例如改道导致目标角度翻转），需要先制动再反向。
        var currentSpeed = angularSpeed * direction;

        if (currentSpeed < 0d)
        {
            // 朝反方向运动：先减速到 0。这一步产生的位移是【远离】目标的，
            // 因此按剩余距离计算时要用负号处理——这也是为什么这里单独分支，
            // 而不是硬套制动公式。
            var deltas = angularAcceleration * dt;
            var next = currentSpeed + deltas;
            var rotated = ((currentSpeed + next) / 2d) * dt;

            if (next >= 0d)
            {
                // 本步跨过了零点：先走完反向残余，再按正向继续。为简单起见
                // 本步只处理到零点为止，把正向部分留给下一步。
                var stopTime = -currentSpeed / angularAcceleration;
                return new StepResult(0d, direction * ((currentSpeed * stopTime) / 2d), false);
            }

            return new StepResult(next * direction, direction * rotated, false);
        }

        // 目标角速度：受最大角速度与制动约束双重限制。
        // 制动角公式 θ = ω²/(2α) 反解得 ω = √(2αθ)，与直线运动的 v = √(2as) 完全同形。
        var allowedSpeed = Math.Min(maxAngularSpeed, Math.Sqrt(2d * angularAcceleration * distanceLeft));

        var delta = angularAcceleration * dt;
        var nextSpeed = currentSpeed < allowedSpeed
            ? Math.Min(currentSpeed + delta, allowedSpeed)
            : Math.Max(currentSpeed - delta, allowedSpeed);

        var rotatedRadians = nextSpeed * dt;

        if (rotatedRadians >= distanceLeft)
        {
            // 最后一步直接落在目标角度上，避免浮点累积造成超调。
            return new StepResult(0d, direction * distanceLeft, true);
        }

        return new StepResult(nextSpeed * direction, direction * rotatedRadians, false);
    }
}
