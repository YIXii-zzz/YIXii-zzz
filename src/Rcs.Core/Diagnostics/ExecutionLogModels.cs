using System.Text.Json;
using System.Text.Json.Serialization;
using Rcs.Core.Grid;
using Rcs.Core.Persistence;
using Rcs.Core.Robots;

namespace Rcs.Core.Diagnostics;

/// <summary>
/// 单台机器人在某一个仿真帧内的详细运行时状态快照。
/// </summary>
public sealed class RobotFrameRecord
{
    public int Id { get; set; }
    public double X { get; set; }
    public double Y { get; set; }
    public double Heading { get; set; }
    public double Speed { get; set; }
    public RobotMode Mode { get; set; }
    public CruisePhase Phase { get; set; }
    public bool IsStopped { get; set; }
    public bool Arrived { get; set; }
    public int CellColumn { get; set; }
    public int CellRow { get; set; }
    public int? GoalColumn { get; set; }
    public int? GoalRow { get; set; }
    public double RemainingRouteMeters { get; set; }
    public string? TrafficReason { get; set; }
    public int WaitSteps { get; set; }
    public int YieldEscalations { get; set; }
    public bool RetreatPending { get; set; }
}

/// <summary>
/// 仿真引擎推进单步（10ms）录制的全系统状态帧。
/// </summary>
public sealed class SimulationFrameRecord
{
    public long StepIndex { get; set; }
    public double ElapsedSeconds { get; set; }
    public DateTime TimestampUtc { get; set; }
    public string? LastArbitration { get; set; }
    public List<RobotFrameRecord> Robots { get; set; } = new();
}

/// <summary>
/// 导出的运行状态日志文档，包含场景地图元数据与最新的时间序列帧。
/// 可直接反序列化，供离线精准重放或单元测试复现环境使用。
/// </summary>
public sealed class ExecutionLogDocument
{
    public const int CurrentFormatVersion = 1;

    public int FormatVersion { get; set; } = CurrentFormatVersion;
    public DateTime ExportTimeUtc { get; set; } = DateTime.UtcNow;
    public string Description { get; set; } = string.Empty;
    public int Columns { get; set; }
    public int Rows { get; set; }
    public double CellMeters { get; set; }
    public double StepSeconds { get; set; }
    public List<MapCell> Obstacles { get; set; } = new();
    public List<SimulationFrameRecord> Frames { get; set; } = new();

    public static readonly JsonSerializerOptions SerializerOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        WriteIndented = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
    };
}
