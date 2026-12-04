namespace Rcs.Core.Traffic;

/// <summary>
/// 死锁检测事实报告（方案 §5.6）：
/// 明确记录检测到的死锁环参与机器人集合、阻塞资源及等待图依赖边。
/// </summary>
public sealed record DeadlockReport(
    bool HasDeadlock,
    IReadOnlyList<int> CycleMembers,
    IReadOnlyDictionary<int, HashSet<int>> WaitGraph,
    string? Description = null);

/// <summary>
/// 死锁恢复动作方案（方案 §5.6）：
/// 结构化表达打破死锁的让步候选者、恢复阶段与执行上下文。
/// </summary>
public sealed record DeadlockRecoveryPlan(
    int YielderRobotId,
    int OpponentOrCycleKey,
    int EscalationLevel,
    string ActionContext);

/// <summary>
/// 独立的死锁检测器：
/// 从外部状态构建等待图，检测强连通分量与死锁回路，输出结构化事实报告，与恢复动作完全解耦。
/// </summary>
public static class DeadlockDetector
{
    /// <summary>
    /// 基于给定的等待依赖关系图，检测 3 车及以上的死锁等待环。
    /// </summary>
    public static DeadlockReport DetectCycle(IReadOnlyDictionary<int, HashSet<int>> waitFor)
    {
        if (waitFor.Count == 0)
        {
            return new DeadlockReport(false, Array.Empty<int>(), waitFor);
        }

        List<int>? detectedCycle = null;
        var visitedState = new Dictionary<int, int>(); // 0: 未访问, 1: 递归栈中, 2: 已完成
        var currentStack = new List<int>();

        bool DfsFindCycle(int u)
        {
            visitedState[u] = 1;
            currentStack.Add(u);

            if (waitFor.TryGetValue(u, out var neighbors))
            {
                foreach (var v in neighbors)
                {
                    if (!visitedState.TryGetValue(v, out var state))
                    {
                        state = 0;
                    }

                    if (state == 1)
                    {
                        var cycleStartIdx = currentStack.IndexOf(v);
                        if (cycleStartIdx >= 0)
                        {
                            var cycle = currentStack.GetRange(cycleStartIdx, currentStack.Count - cycleStartIdx);

                            // 【两车环不在此处理】A→B→A 由 ArbitrateDeadlocks 的两两仲裁负责，
                            // 它带完整的段持有/路口等待判据与让行分级。若在环检测里也认两车环，
                            // 两条通路会同时触发让行升级，实测窄通道相向出现车体碰撞。
                            // 本检测器的职责专为「两两仲裁无论如何都凑不齐」的三车及以上环。
                            if (cycle.Count >= 3)
                            {
                                detectedCycle = cycle;
                                return true;
                            }
                        }
                    }
                    else if (state == 0)
                    {
                        if (DfsFindCycle(v))
                        {
                            return true;
                        }
                    }
                }
            }

            currentStack.RemoveAt(currentStack.Count - 1);
            visitedState[u] = 2;
            return false;
        }

        foreach (var node in waitFor.Keys)
        {
            if (!visitedState.ContainsKey(node))
            {
                if (DfsFindCycle(node))
                {
                    break;
                }
            }
        }

        if (detectedCycle is not null && detectedCycle.Count >= 3)
        {
            return new DeadlockReport(
                true,
                detectedCycle,
                waitFor,
                $"等待环: {string.Join("→", detectedCycle)}");
        }

        return new DeadlockReport(false, Array.Empty<int>(), waitFor);
    }
}
