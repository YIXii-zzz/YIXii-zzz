using System.Drawing;
using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 用真实相交位姿直接检验 <see cref="FootprintGeometry"/> 的两个判据口径：
/// <see cref="FootprintGeometry.IsClear"/> 与 <see cref="FootprintGeometry.Distance"/>。
/// <para>
/// <b>要解开的矛盾：</b>实测 overlap-diag 抓到 R08(5.373,9.075) × R09(5.706,9.075)
/// 时 <c>Distance</c> 返回 0（探针判为相交），但注入的守卫判据
/// （内部调 <c>IsClear</c>）在那 2171 步里<b>一次都没返回 false</b>。
/// 两者若不矛盾，就说明守卫看到的位姿不是我预期的那个。
/// </para>
/// </summary>
internal static class GuardProbeDiag
{
    public static void Run()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var spec = RobotPhysicalSpec.ForGrid(grid);

        Console.WriteLine("=== 直接用相交位姿检验判据口径 ===");
        Console.WriteLine($"车长={spec.BodyLengthMeters:F4} 车宽={spec.BodyWidthMeters:F4} "
            + $"边距={spec.SafetyMarginMeters:F3} 需净距={spec.SafetyMarginMeters * 2:F3}");
        Console.WriteLine();

        // 实测抓到的现场（两车都朝东，第二台静止在前）。
        var cases = new (double ax, double ay, double ah, double bx, double by, double bh, string note)[]
        {
            (5.373, 9.075, 0d, 5.706, 9.075, 0d, "实测现场：中心距 0.333m，同向"),
            (5.440, 9.075, 0d, 5.706, 9.075, 0d, "实测现场：更近，中心距 0.266m"),
            (5.500, 9.075, 0d, 5.706, 9.075, 0d, "极近：中心距 0.206m"),
            (5.706, 9.075, 0d, 5.706, 9.075, 0d, "完全重合：中心距 0"),
            (2.000, 9.075, 0d, 2.550, 9.075, 0d, "正常相邻：中心距 0.55m（一格）"),
            (2.000, 9.075, 0d, 3.000, 9.075, 0d, "隔一格：中心距 1.0m"),
        };

        foreach (var c in cases)
        {
            var pa = new PointF((float)c.ax, (float)c.ay);
            var pb = new PointF((float)c.bx, (float)c.by);

            var rawDistance = FootprintGeometry.Distance(
                pa, spec.HalfLengthMeters, spec.HalfWidthMeters, c.ah,
                pb, spec.HalfLengthMeters, spec.HalfWidthMeters, c.bh);

            var isClear = FootprintGeometry.IsClear(pa, spec, c.ah, pb, spec, c.bh);
            var isClearFast = FootprintGeometry.IsClearFast(pa, spec, c.ah, pb, spec, c.bh);

            var centerDistance = Math.Sqrt(
                Math.Pow(c.ax - c.bx, 2) + Math.Pow(c.ay - c.by, 2));

            Console.WriteLine($"{c.note}");
            Console.WriteLine($"  中心距={centerDistance:F4}m  裸距={rawDistance:F6}m");
            Console.WriteLine($"  IsClear={isClear}  IsClearFast={isClearFast}  "
                + $"期望={rawDistance > spec.SafetyMarginMeters * 2}");
        }

        // 正交相交（用户截图里的情形：一台横穿另一台的路径）。
        Console.WriteLine();
        Console.WriteLine("正交位姿：");
        var orth = new (double ax, double ay, double ah, double bx, double by, double bh)[]
        {
            (2.000, 9.075, 0d, 2.275, 9.350, Math.PI / 2),
            (2.275, 9.075, 0d, 2.275, 9.350, Math.PI / 2),
            (2.275, 9.075, Math.PI / 2, 2.275, 9.350, Math.PI / 2),
        };

        foreach (var c in orth)
        {
            var pa = new PointF((float)c.ax, (float)c.ay);
            var pb = new PointF((float)c.bx, (float)c.by);
            var rawDistance = FootprintGeometry.Distance(
                pa, spec.HalfLengthMeters, spec.HalfWidthMeters, c.ah,
                pb, spec.HalfLengthMeters, spec.HalfWidthMeters, c.bh);
            var isClear = FootprintGeometry.IsClear(pa, spec, c.ah, pb, spec, c.bh);

            Console.WriteLine($"  A({c.ax:F3},{c.ay:F3},{c.ah * 180 / Math.PI:F0}°) "
                + $"B({c.bx:F3},{c.by:F3},{c.bh * 180 / Math.PI:F0}°) "
                + $"裸距={rawDistance:F6} IsClear={isClear}");
        }
    }
}
