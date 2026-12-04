using System.Drawing;
using Rcs.Core.Grid;

namespace Rcs.Core.Robots;

/// <summary>
/// 机器人状态快照。引用类型 + 不可变，仿真线程整体替换、UI 线程整体读取，
/// 天然无撕裂，不需要锁。
/// <para>
/// <b>这份快照同时给出两种坐标，这是物理化改造的核心需求：</b>
/// </para>
/// <list type="bullet">
///   <item><b>连续物理坐标</b>（<see cref="XMeters"/> / <see cref="YMeters"/> /
///         <see cref="HeadingRadians"/>）——机器人在现实世界中的位姿，单位米与弧度。
///         运动、渲染、碰撞判定都用它。</item>
///   <item><b>离散网格坐标</b>（<see cref="CellOf"/>）——由物理坐标派生，仅用于寻路与索引。
///         它表达"机器人此刻大致属于哪个格子"，精度只有半格。</item>
/// </list>
/// <para>
/// 把两者都暴露出来，是为了让"规划用格、行进用米"这件事在类型层面就可见。
/// 若只在内部换算、对外只给格，调用方就会误以为机器人是离散的；
/// 若对外只给米，调用方又得自己实现一遍取整，重新引入两套约定。
/// </para>
/// </summary>
/// <param name="Id">机器人编号，从 1 开始。</param>
/// <param name="XMeters">世界坐标 X（米）。</param>
/// <param name="YMeters">世界坐标 Y（米）。</param>
/// <param name="SpeedMetersPerSecond">当前速度（m/s）。原地旋转期间恒为 0。</param>
/// <param name="HeadingRadians">朝向弧度，0 为 +X 方向（正东）。</param>
/// <param name="IsMoving">是否仍有未完成的路段或未完成的旋转。</param>
/// <param name="RouteWorld">剩余路线，单位米；首点为当前位置。</param>
/// <param name="IsRotating">是否正在原地旋转（此时速度为 0、位置不变）。</param>
public sealed record RobotSnapshot(
    int Id,
    double XMeters,
    double YMeters,
    double SpeedMetersPerSecond,
    double HeadingRadians,
    bool IsMoving,
    PointF[] RouteWorld,
    bool IsRotating = false)
{
    /// <summary>
    /// 物理坐标所属的格子。
    /// <para>
    /// 这里刻意调用 <see cref="GridCellGeometry.CellAt"/> 而不是自己写取整：
    /// 全项目只允许有一个"米 → 格"的换算实现，否则迟早在两处约定之间产生偏差。
    /// </para>
    /// </summary>
    /// <param name="cellMeters">格边长（米）。</param>
    public GridPoint CellOf(double cellMeters)
        => GridCellGeometry.CellAt(XMeters, YMeters, cellMeters);
}
