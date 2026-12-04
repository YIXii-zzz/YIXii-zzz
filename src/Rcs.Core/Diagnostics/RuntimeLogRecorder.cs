using System.Text.Json;
using Rcs.Core.Grid;
using Rcs.Core.Persistence;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Diagnostics;

/// <summary>
/// 高保真运行状态黑匣子记录器：
/// 在内存中维护固定容量的滑动时间窗口（环形缓冲区），实时录制最近 N 帧（默认 3000 帧 = 30 秒）
/// 的所有机器人运动学、路径、导航阶段、交通仲裁与受阻原因。
/// 支持导出为结构化 JSON 诊断包，供问题回放、离线排查与回归复现测试。
/// </summary>
public sealed class RuntimeLogRecorder
{
    private readonly object _lock = new();
    private readonly SimulationFrameRecord[] _ringBuffer;
    private int _head;
    private int _count;
    private long _stepCounter;
    private bool _enabled = true;

    /// <summary>最大保留的帧数。默认 3000 步（在 10ms 步长下对应最近 30 秒）。</summary>
    public int Capacity { get; }

    /// <summary>当前环形缓冲区已存储的帧数。</summary>
    public int Count
    {
        get
        {
            lock (_lock)
            {
                return _count;
            }
        }
    }

    /// <summary>是否启用录制。开启时无缝追加，关闭时不产生额外分配与开销。</summary>
    public bool Enabled
    {
        get
        {
            lock (_lock)
            {
                return _enabled;
            }
        }
        set
        {
            lock (_lock)
            {
                _enabled = value;
            }
        }
    }

    public RuntimeLogRecorder(int capacity = 3000)
    {
        if (capacity <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(capacity), "容量必须大于 0。");
        }

        Capacity = capacity;
        _ringBuffer = new SimulationFrameRecord[capacity];
    }

    /// <summary>
    /// 在仿真单步完成后记录当前帧状态。
    /// </summary>
    public void RecordStep(
        IReadOnlyList<IRobot> robots,
        TrafficCoordinator? traffic,
        double stepSeconds)
    {
        lock (_lock)
        {
            if (!_enabled)
            {
                return;
            }

            _stepCounter++;
            var frame = new SimulationFrameRecord
            {
                StepIndex = _stepCounter,
                ElapsedSeconds = _stepCounter * stepSeconds,
                TimestampUtc = DateTime.UtcNow,
                LastArbitration = traffic?.LastArbitration,
            };

            for (var i = 0; i < robots.Count; i++)
            {
                var r = robots[i];
                var snap = r.Snapshot;
                var currentCell = r.CurrentCell;
                var goal = r.NavigationDestination;

                // 关联交通协调器中该智能体的等待与让行决策
                var reason = string.Empty;
                var waitSteps = 0;
                var yieldEsc = 0;
                var retreat = false;

                if (traffic is not null)
                {
                    for (var a = 0; a < traffic.Agents.Count; a++)
                    {
                        var agent = traffic.Agents[a];
                        if (agent.Robot.Id == r.Id)
                        {
                            reason = agent.LastReason;
                            waitSteps = agent.WaitSteps;
                            yieldEsc = agent.YieldEscalations;
                            retreat = agent.RetreatPending;
                            break;
                        }
                    }
                }

                frame.Robots.Add(new RobotFrameRecord
                {
                    Id = r.Id,
                    X = snap.XMeters,
                    Y = snap.YMeters,
                    Heading = snap.HeadingRadians,
                    Speed = snap.SpeedMetersPerSecond,
                    Mode = r.Mode,
                    Phase = r.Phase,
                    IsStopped = r.IsStopped,
                    Arrived = r.Arrived,
                    CellColumn = currentCell.Column,
                    CellRow = currentCell.Row,
                    GoalColumn = goal?.Column,
                    GoalRow = goal?.Row,
                    RemainingRouteMeters = r.RemainingRouteMeters,
                    TrafficReason = reason,
                    WaitSteps = waitSteps,
                    YieldEscalations = yieldEsc,
                    RetreatPending = retreat,
                });
            }

            _ringBuffer[_head] = frame;
            _head = (_head + 1) % Capacity;
            if (_count < Capacity)
            {
                _count++;
            }
        }
    }

    /// <summary>
    /// 获取当前缓冲区中存储的所有时间序列帧（按时间先后顺序排列）。
    /// </summary>
    public List<SimulationFrameRecord> GetFrames()
    {
        lock (_lock)
        {
            var result = new List<SimulationFrameRecord>(_count);
            if (_count == 0)
            {
                return result;
            }

            var start = (_head - _count + Capacity) % Capacity;
            for (var i = 0; i < _count; i++)
            {
                var idx = (start + i) % Capacity;
                result.Add(_ringBuffer[idx]);
            }

            return result;
        }
    }

    /// <summary>
    /// 获取最近的一帧状态（若无则返回 null）。
    /// </summary>
    public SimulationFrameRecord? GetLatestFrame()
    {
        lock (_lock)
        {
            if (_count == 0)
            {
                return null;
            }

            var lastIdx = (_head - 1 + Capacity) % Capacity;
            return _ringBuffer[lastIdx];
        }
    }

    /// <summary>
    /// 清空缓冲区记录。
    /// </summary>
    public void Clear()
    {
        lock (_lock)
        {
            _head = 0;
            _count = 0;
            _stepCounter = 0;
            Array.Clear(_ringBuffer, 0, _ringBuffer.Length);
        }
    }

    /// <summary>
    /// 导出最近记录的运行状态包为 <see cref="ExecutionLogDocument"/>。
    /// </summary>
    public ExecutionLogDocument ExportDocument(
        GridDefinition grid,
        GridObstacleMap? map,
        double stepSeconds,
        string description = "")
    {
        var frames = GetFrames();
        var doc = new ExecutionLogDocument
        {
            Description = description,
            Columns = grid.Columns,
            Rows = grid.Rows,
            CellMeters = grid.CellMeters,
            StepSeconds = stepSeconds,
            Frames = frames,
        };

        if (map is not null)
        {
            for (var r = 0; r < map.Rows; r++)
            {
                for (var c = 0; c < map.Columns; c++)
                {
                    var pt = new GridPoint(c, r);
                    if (map.IsBlocked(pt))
                    {
                        doc.Obstacles.Add(new MapCell { Column = c, Row = r });
                    }
                }
            }
        }

        return doc;
    }

    /// <summary>
    /// 将最近的运行日志序列化并保存到指定磁盘路径。
    /// </summary>
    public void SaveToFile(
        string filePath,
        GridDefinition grid,
        GridObstacleMap? map,
        double stepSeconds,
        string description = "")
    {
        var doc = ExportDocument(grid, map, stepSeconds, description);
        var dir = Path.GetDirectoryName(filePath);
        if (!string.IsNullOrEmpty(dir) && !Directory.Exists(dir))
        {
            Directory.CreateDirectory(dir);
        }

        var json = JsonSerializer.Serialize(doc, ExecutionLogDocument.SerializerOptions);
        File.WriteAllText(filePath, json);
    }

    /// <summary>
    /// 从文件加载运行日志文档。
    /// </summary>
    public static ExecutionLogDocument LoadFromFile(string filePath)
    {
        var json = File.ReadAllText(filePath);
        return JsonSerializer.Deserialize<ExecutionLogDocument>(json, ExecutionLogDocument.SerializerOptions)
            ?? throw new InvalidOperationException("无法反序列化运行日志。");
    }
}
