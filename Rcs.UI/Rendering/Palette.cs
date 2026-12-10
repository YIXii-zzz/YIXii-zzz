using SkiaSharp;

namespace Rcs.UI.Rendering;

/// <summary>
/// 全局配色表。
/// <para>
/// 把颜色集中在一处，好处是换主题时只改这里；也避免各处散落 <c>0x10, 0x15, 0x1C</c>
/// 这类魔法数字导致配色漂移。命名按「用途」而不是「颜色值」，
/// 例如 <see cref="CellLine"/> 而不是 <c>DarkGray</c>。
/// </para>
/// </summary>
internal static class Palette
{
    /// <summary>画布背景（深蓝黑）。</summary>
    public static readonly SKColor Background = new(0x10, 0x15, 0x1C);

    /// <summary>普通格线颜色，刻意压暗，避免喧宾夺主。</summary>
    public static readonly SKColor CellLine = new(0x2A, 0x35, 0x42);

    /// <summary>地图外边框，用亮蓝强调边界范围。</summary>
    public static readonly SKColor Border = new(0x4A, 0x9E, 0xFF);

    /// <summary>标尺数字颜色。</summary>
    public static readonly SKColor Label = new(0x7A, 0x8B, 0x9E);

    /// <summary>机器人机体填充（工业黄）。矩形底盘用这个色。</summary>
    public static readonly SKColor RobotBody = new(0xFF, 0xC5, 0x3D);

    /// <summary>外壳圆形罩的填充（半透明黄），让内部底盘透出来。</summary>
    public static readonly SKColor RobotShellFill = new(0x60, 0xFF, 0xC5, 0x3D);

    /// <summary>车头标记色（暖白），让"哪边是前面"一眼可见。</summary>
    public static readonly SKColor RobotNose = new(0xFF, 0xF8, 0xE8);

    /// <summary>底盘中央驱动舱（深琥珀），模拟内部电机与电池仓，压在黄色机体下形成层次。</summary>
    public static readonly SKColor RobotBay = new(0x6B, 0x4E, 0x0B);

    /// <summary>安全包络圈（虚线）颜色。</summary>
    public static readonly SKColor Clearance = new(0x60, 0xFF, 0xC8, 0x4A);

    /// <summary>原地旋转指示弧的颜色。</summary>
    public static readonly SKColor Rotating = new(0xFF, 0xC8, 0x4A);

    /// <summary>机器人描边（深琥珀），比黄色填充更暗以形成层次。</summary>
    public static readonly SKColor RobotEdge = new(0xA8, 0x7B, 0x14);

    /// <summary>机器人编号文字颜色，深色以便在黄色机体上可读。</summary>
    public static readonly SKColor RobotLabel = new(0x0A, 0x12, 0x1A);

    /// <summary>剩余路径虚线（默认色，未指定算法时使用）。</summary>
    public static readonly SKColor Route = new(0x4A, 0x9E, 0xFF);

    /// <summary>A* 算法的路径色（青绿），与机器人本体同系但更亮。</summary>
    public static readonly SKColor RouteAStar = new(0x2E, 0xE6, 0xB8);

    /// <summary>Dijkstra 算法的路径色（橙黄），与 A* 形成鲜明对比。</summary>
    public static readonly SKColor RouteDijkstra = new(0xFF, 0xB0, 0x3A);

    /// <summary>
    /// 时间最优 A* 的路径色（亮青）。
    /// <para>
    /// 与按格数的 A* 特意用不同色系，因为两者的区别正是本次改造的核心：
    /// 同一张地图、同一个起终点，按格数会拐几十次弯，按时间可能只拐一次。
    /// 若两条线同色，切换算法时看的人会以为“什么都没变”。
    /// </para>
    /// </summary>
    public static readonly SKColor RouteAStarTimed = new(0x6E, 0xF0, 0xFF);

    /// <summary>时间最优 Dijkstra 的路径色（紫霞），同样与几何版区分。</summary>
    public static readonly SKColor RouteDijkstraTimed = new(0xC9, 0x8C, 0xFF);

    /// <summary>机器人静止时的停驻标记线。</summary>
    public static readonly SKColor Track = new(0x2F, 0x6E, 0xB5);

    /// <summary>当前受控机器人的高亮圈（金色）。</summary>
    public static readonly SKColor Highlight = new(0xFF, 0xC8, 0x4A);

    /// <summary>通用障碍块填充（深灰）。</summary>
    public static readonly SKColor Obstacle = new(0x33, 0x3C, 0x48);

    /// <summary>通用障碍块描边。</summary>
    public static readonly SKColor ObstacleEdge = new(0x45, 0x50, 0x5E);

    /// <summary>最左侧工作台填充色（工位青蓝，调高透明度呈现可进入半透明区域，Alpha 0x60）。</summary>
    public static readonly SKColor Workstation = new(0x02, 0x88, 0xD1, 0x60);

    /// <summary>最左侧工作台外框描边（深海蓝，Alpha 0xB0）。</summary>
    public static readonly SKColor WorkstationEdge = new(0x01, 0x57, 0x9B, 0xB0);

    /// <summary>工作台内凹操作台面填充色（明亮天蓝，Alpha 0x80）。</summary>
    public static readonly SKColor WorkstationTop = new(0x29, 0xB6, 0xF6, 0x80);

    /// <summary>休息区/等待泊位底色（沉稳森林绿半透明）。</summary>
    public static readonly SKColor ParkingFill = new(0x1B, 0x5E, 0x20, 0x40);

    /// <summary>休息区/等待泊位边框色（祖母绿）。</summary>
    public static readonly SKColor ParkingEdge = new(0x2E, 0x7D, 0x32, 0x90);

    /// <summary>长条立体货架填充色（深蓝灰工业钢构色）。</summary>
    public static readonly SKColor Shelf = new(0x33, 0x41, 0x55);

    /// <summary>长条立体货架外框描边（深黑蓝）。</summary>
    public static readonly SKColor ShelfEdge = new(0x1E, 0x29, 0x3B);

    /// <summary>立体货架横梁与层板线（中冷灰）。</summary>
    public static readonly SKColor ShelfBeam = new(0x64, 0x74, 0x8B);

    /// <summary>立体货架安全警示标识色（亮琥珀黄，参考图条纹风格）。</summary>
    public static readonly SKColor ShelfStripe = new(0xF5, 0x9E, 0x0B);

    /// <summary>目的地准星主色（暖橙），与机器人的青色形成对比。</summary>
    public static readonly SKColor Goal = new(0xFF, 0x9E, 0x3D);

    /// <summary>目标格淡底，带透明度以免盖住格线。</summary>
    public static readonly SKColor GoalFill = new(0x50, 0xFF, 0x9E, 0x3D);

    /// <summary>
    /// 多机编号配色（按 Id 循环取色）：1 号保持工业黄（与单车一致），
    /// 其余依次青、橙、紫、绿、粉……让多台车一眼可分。
    /// </summary>
    public static readonly SKColor[] RobotSeries =
    {
        new(0xFF, 0xC5, 0x3D), // 1 工业黄（默认）
        new(0x2E, 0xE6, 0xB8), // 2 青绿
        new(0xFF, 0x8A, 0x3D), // 3 暖橙
        new(0xC9, 0x8C, 0xFF), // 4 紫霞
        new(0x6E, 0xF0, 0x6E), // 5 亮绿
        new(0xFF, 0x6E, 0xC8), // 6 粉
        new(0x6E, 0xF0, 0xFF), // 7 亮青
        new(0xF0, 0xE6, 0x6E), // 8 柠檬
    };

    /// <summary>按机器人编号取机体色（1 起，循环）。</summary>
    public static SKColor BodyColorFor(int robotId)
        => RobotSeries[((robotId - 1) % RobotSeries.Length + RobotSeries.Length) % RobotSeries.Length];
}
