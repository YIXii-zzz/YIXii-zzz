using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Navigation（导航决策）
// ═══════════════════════════════════════════════════════════════════
// 决策层：只回答「去哪、能不能去、路怎么走」，不参与速度积分。
//   · DestinationRequest.cs（本文件）—— 设目的地的结果数据（状态 + 路径 + 文案），
//     失败原因做成返回数据而非异常，UI 可给出精确提示；
//   · DestinationPlanner.cs —— 点击 → 格子 → 合法性检查 → 寻路 的完整流程，
//     纯逻辑、无窗口即可断言；
//   · ClearancePolicy.cs —— 通行能力判定（能否原地转向 / 能否前进一格），
//     寻路、运动学、渲染三方共用同一答案，避免互相矛盾。
// 依赖方向：Navigation → Grid / Geometry / Pathfinding / Robots。
// ═══════════════════════════════════════════════════════════════════

namespace Rcs.Core.Navigation;

/// <summary>目标格设置的结果状态。</summary>
public enum DestinationStatus
{
    /// <summary>目标合法，已开始导航。</summary>
    Accepted,

    /// <summary>点击位置在地图范围之外。</summary>
    OutsideMap,

    /// <summary>点击的格子被障碍物（货架/立柱）占据。</summary>
    Blocked,

    /// <summary>目标就是机器人当前所在的格，无需移动。</summary>
    AlreadyThere,

    /// <summary>目标合法但被障碍完全围死，算法判定不可达。</summary>
    Unreachable,
}

/// <summary>
/// 一次「设置目的地」的完整结果：是否可去、不可去的原因、以及规划出的路径。
/// <para>
/// <b>为什么要把失败原因也做成返回数据，而不是直接抛异常或返回 bool？</b>
/// 用户点击地图是个高频、可恢复的操作，点错位置属于正常用法而不是程序错误，
/// 用异常处理会既慢又难读。返回结构体让 UI 能针对每种情况给出精确提示
/// （"点到地图外了" vs "那里有货架" vs "那格被围死了"），
/// 而不是笼统地弹一句"无法到达"。
/// </para>
/// <para>
/// 它也是<b>业务层与 UI 层的契约</b>：UI 只负责把点击换算成格子并展示结果，
/// 合法性判断与寻路全部在 Core 层完成，因此这些规则可以不启动窗口就完整验证。
/// </para>
/// </summary>
/// <param name="Status">结果状态。</param>
/// <param name="Cell">被点击的目标格（即使非法也保留，便于 UI 高亮提示用户点在哪）。</param>
/// <param name="Search">寻路结果；仅在 <see cref="DestinationStatus.Accepted"/> 时有意义。</param>
/// <param name="Message">可直接展示给用户的中文说明。</param>
public sealed record DestinationRequest(
    DestinationStatus Status,
    GridPoint Cell,
    PathfindingResult? Search,
    string Message)
{
    /// <summary>是否已成功开始导航。</summary>
    public bool Accepted => Status == DestinationStatus.Accepted;

    /// <summary>规划出的路径；未成功时为 null。</summary>
    public PathfindingResult? Path => Search;

    /// <summary>构造一个"被拒绝"的结果，省去各处重复填 Search = null。</summary>
    public static DestinationRequest Reject(DestinationStatus status, GridPoint cell)
        => new(status, cell, null, DescribeFailure(status, cell));

    /// <summary>
    /// 把失败状态翻译成给用户看的一句话。
    /// <para>
    /// 单独抽出来是因为这些文案要保证一致：命令行断言、状态栏、将来的日志都会用到。
    /// </para>
    /// </summary>
    public static string DescribeFailure(DestinationStatus status, GridPoint cell) => status switch
    {
        DestinationStatus.OutsideMap => $"目标 ({cell.Column},{cell.Row}) 在地图之外",
        DestinationStatus.Blocked => $"目标 ({cell.Column},{cell.Row}) 是障碍物",
        DestinationStatus.AlreadyThere => $"已经在目标格 ({cell.Column},{cell.Row})",
        DestinationStatus.Unreachable => $"目标 ({cell.Column},{cell.Row}) 被完全围住，不可达",
        _ => $"目标 ({cell.Column},{cell.Row}) 可用",
    };
}
