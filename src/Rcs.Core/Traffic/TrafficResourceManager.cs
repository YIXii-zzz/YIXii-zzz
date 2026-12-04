using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>
/// 全局交通资源管理器：
/// 统一管理全图关键路口与通道资源，提供全局统一候选队列仲裁、
/// 提前预约授权、时空相容性并发检查与按需释放。
/// </summary>
public sealed class TrafficResourceManager : IReservationManager
{
    private readonly GridDefinition _grid;
    private readonly List<TrafficResource> _resources = new();
    private readonly Dictionary<GridPoint, TrafficResource> _cellToResource = new();
    private readonly Dictionary<int, HashSet<int>> _robotHeldResources = new();

    public IReadOnlyList<TrafficResource> Resources => _resources;
    public bool HasResources => _resources.Count > 0;

    public TrafficResourceManager(GridDefinition grid)
    {
        _grid = grid;
    }

    /// <summary>
    /// 从地图自动识别全部路口与通道资源。
    /// </summary>
    public void InitializeFromMap(GridObstacleMap map)
    {
        Clear();
        var detected = TrafficResourceDetector.DetectResources(map);
        foreach (var r in detected)
        {
            AddResource(r);
        }
    }

    /// <summary>
    /// 手动注册一个交通资源（路口/通道）。
    /// </summary>
    public void AddResource(TrafficResource resource)
    {
        _resources.Add(resource);
        foreach (var cell in resource.Cells)
        {
            _cellToResource[cell] = resource;
        }
    }

    /// <summary>根据格点快速查询所属的交通资源。</summary>
    public TrafficResource? FindByCell(GridPoint cell)
    {
        return _cellToResource.TryGetValue(cell, out var r) ? r : null;
    }

    /// <summary>某台机器人当前持有的所有交通资源编号集合。</summary>
    public IReadOnlyCollection<int> GetHeldResourceIds(int robotId)
    {
        return _robotHeldResources.TryGetValue(robotId, out var set)
            ? set
            : (IReadOnlyCollection<int>)Array.Empty<int>();
    }

    /// <summary>
    /// 原子化组合资源申请实现（方案 §4.3）：
    /// 遍历所有目标资源，全部满足条件才一次性全部授权，
    /// 任一资源受阻则原样回滚退出，杜绝部分持有造成的死锁环。
    /// </summary>
    public AtomicReservationResult TryAcquireAtomically(AtomicReservationRequest request)
    {
        ArgumentNullException.ThrowIfNull(request);

        if (request.TargetResources.Count == 0)
        {
            return new AtomicReservationResult(true);
        }

        // 1. 预检查阶段：按资源 ID 全序规范化遍历，避免不同车交错申请引发局部竞争
        var sortedTargets = request.TargetResources
            .OrderBy(r => r.Id)
            .ToList();

        var localRequests = new List<(TrafficResource Resource, ResourceRequest SingleReq)>();

        foreach (var res in sortedTargets)
        {
            // 提取该车在该具体资源内的局部轨迹单元格
            var localTrajectory = request.TrajectoryCells
                .Where(c => res.Cells.Contains(c))
                .ToList();

            var singleReq = new ResourceRequest(
                request.RobotId,
                request.RequestTimeSeconds,
                request.EstimatedArrivalSeconds,
                request.EstimatedTotalTransitSeconds,
                request.PriorityScore,
                request.TravelDirection,
                localTrajectory);

            // 如果该车已经持有此资源，继续检查下一个
            if (res.IsHeldBy(request.RobotId))
            {
                continue;
            }

            // 检查该资源是否能容纳此申请
            if (!res.CanAccommodate(singleReq))
            {
                // 任一资源不满足：立即宣告全盘失败，并报告直接阻塞源
                return new AtomicReservationResult(
                    false,
                    BlockingResourceId: res.Id,
                    FailureReason: $"资源 {res.Name} 无法容纳此申请");
            }

            localRequests.Add((res, singleReq));
        }

        // 2. 提交阶段：全部资源均核验通过，原子化一次性提交！
        if (!_robotHeldResources.TryGetValue(request.RobotId, out var heldSet))
        {
            heldSet = new HashSet<int>();
            _robotHeldResources[request.RobotId] = heldSet;
        }

        foreach (var (res, singleReq) in localRequests)
        {
            res.Grant(singleReq);
            heldSet.Add(res.Id);
        }

        return new AtomicReservationResult(true);
    }

    /// <summary>
    /// 释放机器人持有的某项资源。
    /// </summary>
    public bool TryRelease(int robotId, int resourceId)
    {
        var res = _resources.Find(r => r.Id == resourceId);
        if (res is null)
        {
            return false;
        }

        res.Release(robotId);
        if (_robotHeldResources.TryGetValue(robotId, out var heldSet))
        {
            heldSet.Remove(resourceId);
        }

        return true;
    }

    /// <summary>
    /// 全局统一仲裁：遍历所有交通资源，处理候选队列并签发通行授权。
    /// 确保高优先级先得、相容轨迹并行通过、循环竞争被天然全序打破。
    /// </summary>
    public void ArbitrateAll()
    {
        foreach (var resource in _resources)
        {
            if (resource.Queue.Count == 0)
            {
                continue;
            }

            // 遍历排队队列中的每个候选申请
            // 只要与当前持有者兼容（无冲突交集或同向走廊），就尽可能多地授权并行通行
            var candidates = resource.Queue.ToList();
            foreach (var req in candidates)
            {
                if (resource.CanAccommodate(req))
                {
                    resource.Grant(req);
                    if (!_robotHeldResources.TryGetValue(req.RobotId, out var heldSet))
                    {
                        heldSet = new HashSet<int>();
                        _robotHeldResources[req.RobotId] = heldSet;
                    }
                    heldSet.Add(resource.Id);
                }
            }
        }
    }

    /// <summary>
    /// 机器人离开检查与释放：完全驶离管辖区域后自动释放。
    /// 结合物理占用（PhysicalOccupancy）判定，车尾尚未完全脱离核心格前坚决不予释放。
    /// </summary>
    public void CheckAndRelease(TrafficAgent agent, PhysicalOccupancy? occupancy = null)
    {
        var robot = agent.Robot;
        if (!_robotHeldResources.TryGetValue(robot.Id, out var heldSet) || heldSet.Count == 0)
        {
            return;
        }

        var currentCell = robot.CurrentCell;
        var toRemove = new List<int>();

        // 若提供了物理占用事实源，提取该车当前车体矩形实际覆盖的全部网格
        var physicalCells = occupancy?.Of(robot.Id);

        foreach (var resId in heldSet)
        {
            var res = _resources.Find(r => r.Id == resId);
            if (res is null)
            {
                toRemove.Add(resId);
                continue;
            }

            // 1. 若当前中心格依然在资源内部，显然未离开
            if (res.Cells.Contains(currentCell))
            {
                continue;
            }

            // 2. 真实物理占用核验：若车身矩形（车尾/转弯扫掠）仍压在资源任意核心格上，绝对不能释放！
            if (physicalCells is { Count: > 0 } && physicalCells.Any(c => res.Cells.Contains(c)))
            {
                continue;
            }

            // 3. 前向位姿采样兜底：采样半车长位姿，若仍与资源相交则不释放
            var poses = robot.SampleFuturePoses(robot.PhysicalSpec.HalfLengthMeters);
            var stillInResource = false;
            foreach (var p in poses)
            {
                var cell = GridCellGeometry.CellAt(p.X, p.Y, _grid.CellMeters);
                if (res.Cells.Contains(cell))
                {
                    stillInResource = true;
                    break;
                }
            }

            if (!stillInResource)
            {
                res.Release(robot.Id);
                toRemove.Add(resId);
            }
        }

        foreach (var id in toRemove)
        {
            heldSet.Remove(id);
        }
    }

    /// <summary>
    /// 重置清空所有资源与持有关系。
    /// </summary>
    public void Clear()
    {
        foreach (var r in _resources)
        {
            r.Clear();
        }
        _resources.Clear();
        _cellToResource.Clear();
        _robotHeldResources.Clear();
    }
}
