using Rcs.Core.Grid;

namespace Rcs.Core.Robots;

/// <summary>
/// <b>运动段</b>：自动巡航路径上最小的一段「确定性距离指令」。
/// <para>
/// <b>为什么需要它：</b>改造前自动巡航依赖<b>每步发送期望速度</b>——交通协调器每 10 ms
/// 覆写一次限速，机器人每步重算一遍制动目标。于是出现「走走停停」：
/// 授权在两步之间翻转，车刚起步就被要求停下，下一步又重新加速。
/// 根因不是速度控制写得不对（<see cref="RobotKinematics"/> 的曲线是对的），
/// 而是<b>没有任何一段运动是「被授权后完整执行」的</b>。
/// </para>
/// <para>
/// <b>段的定义：</b>同一方向上的连续直行，长度不超过
/// <see cref="Robot.DefaultSegmentLengthMeters"/>。段只可能被切在<b>路径顶点</b>上
/// （即格心），因此段内经过的格永远是完整的整格，不会出现半格许可证。
/// </para>
/// <para>
/// <b>为什么按米而不是按格切：</b>按格切会把段长绑死在格距上（0.55 m），
/// 授权频率 = 每格一次，与车体尺度无关；而按米切可以用一个与地图无关的长度上限，
/// 在「一次授权太长会提前占住太多走廊」与「太短则授权过于频繁」之间取平衡。
/// 实测取值见 <c>artifacts/p6-segment-sweep.txt</c>。
/// </para>
/// <para>
/// <b>跨段连续通行：</b><see cref="EndsInTurn"/> 为 false 表示本段末<b>不需要转向</b>，
/// 只要下一段已获授权就<b>不减速、不停车</b>直接衔接（制动目标延伸到下一段末）。
/// 为 true 则必须在段末停稳、原地转向后才继续——这是「转弯必须先停车」的物理约束
/// （侧向净空推导假设车头与走廊平行）。
/// </para>
/// </summary>
/// <param name="Index">段序号，从 0 开始，同一条路径内唯一且单调。</param>
/// <param name="FirstVertex">起始顶点在路径折线中的下标（含）。</param>
/// <param name="LastVertex">结束顶点在路径折线中的下标（含）。</param>
/// <param name="StartMeters">段起点的累计弧长（米），与 <see cref="Robot.DistanceAlongMeters"/> 同一坐标系。</param>
/// <param name="EndMeters">段终点的累计弧长（米）。</param>
/// <param name="EndsInTurn">段末是否需要原地转向（true 则必须停稳再转）。</param>
/// <param name="FromCell">段起点所在格。</param>
/// <param name="ToCell">段终点所在格。</param>
/// <param name="Cells">段内经过的全部格（含起止，沿行进方向有序）。授权与预约以它为单位。</param>
public readonly record struct MotionSegment(
    int Index,
    int FirstVertex,
    int LastVertex,
    double StartMeters,
    double EndMeters,
    bool EndsInTurn,
    GridPoint FromCell,
    GridPoint ToCell,
    IReadOnlyList<GridPoint> Cells)
{
    /// <summary>段长（米）。始终大于 0——零长度段在路径去重阶段已被剔除。</summary>
    public double LengthMeters => EndMeters - StartMeters;

    /// <summary>该段是否覆盖指定弧长位置（含起点、不含终点，保证相邻段不重叠）。</summary>
    public bool ContainsMeters(double meters) => meters >= StartMeters && meters < EndMeters;
}
