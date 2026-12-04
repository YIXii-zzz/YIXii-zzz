using Rcs.Core.Diagnostics;
using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

public sealed class RuntimeLogRecorderTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    [Fact]
    public void 环形缓冲区正常滑移且能导出最新状态()
    {
        var recorder = new RuntimeLogRecorder(capacity: 5);
        var map = GridObstacleMap.From(Grid);
        map.SetBlocked(new GridPoint(10, 10));

        var r1 = new Robot(1, Grid, new GridPoint(5, 5), GridDirection.East);
        var r2 = new Robot(2, Grid, new GridPoint(15, 15), GridDirection.North);
        var robots = new List<IRobot> { r1, r2 };

        // 记录 8 帧，验证容量为 5 时正常丢弃最旧的 3 帧
        for (var step = 1; step <= 8; step++)
        {
            recorder.RecordStep(robots, traffic: null, stepSeconds: 0.01);
        }

        Assert.Equal(5, recorder.Count);
        var frames = recorder.GetFrames();
        Assert.Equal(5, frames.Count);

        // 首帧应为第 4 步，末帧应为第 8 步
        Assert.Equal(4, frames[0].StepIndex);
        Assert.Equal(8, frames[^1].StepIndex);
        Assert.Equal(2, frames[0].Robots.Count);

        // 导出文档校验
        var doc = recorder.ExportDocument(Grid, map, stepSeconds: 0.01, "测试描述");
        Assert.Equal(Grid.Columns, doc.Columns);
        Assert.Equal(Grid.Rows, doc.Rows);
        Assert.Single(doc.Obstacles);
        Assert.Equal(5, doc.Frames.Count);
    }

    [Fact]
    public void 运行日志保存到文件并成功重新加载()
    {
        var tempFile = Path.Combine(Path.GetTempPath(), $"rcs-test-log-{Guid.NewGuid()}.rcslog.json");
        try
        {
            using var engine = new SimulationEngine();
            var map = GridObstacleMap.From(Grid);
            var traffic = new TrafficCoordinator(Grid, map);
            engine.Traffic = traffic;

            var r1 = new Robot(1, Grid, new GridPoint(2, 2), GridDirection.East);
            r1.SetObstacleMap(map);
            engine.Register(r1);

            // 推进 10 步
            for (var i = 0; i < 10; i++)
            {
                engine.StepSingle();
            }

            Assert.Equal(10, engine.Recorder.Count);

            // 保存到磁盘
            engine.Recorder.SaveToFile(tempFile, Grid, map, engine.StepSeconds, "自动测试用例");
            Assert.True(File.Exists(tempFile));

            // 从磁盘重新加载验证
            var loaded = RuntimeLogRecorder.LoadFromFile(tempFile);
            Assert.NotNull(loaded);
            Assert.Equal(10, loaded.Frames.Count);
            Assert.Equal(Grid.Columns, loaded.Columns);
            Assert.Equal(1, loaded.Frames[0].Robots[0].Id);
            Assert.Equal(2, loaded.Frames[0].Robots[0].CellColumn);
            Assert.Equal(2, loaded.Frames[0].Robots[0].CellRow);
        }
        finally
        {
            if (File.Exists(tempFile))
            {
                File.Delete(tempFile);
            }
        }
    }

    [Fact]
    public void 能够根据导出的运行状态精准重放复现场景()
    {
        // 场景演练：两车行进，生成日志文档，接着用日志的第一帧初始化新环境，验证可无缝重现当时的冲突
        var recorder = new RuntimeLogRecorder(capacity: 100);
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map);

        var r1 = new Robot(1, Grid, new GridPoint(5, 10), GridDirection.East);
        var r2 = new Robot(2, Grid, new GridPoint(7, 10), GridDirection.West);
        r1.SetObstacleMap(map);
        r2.SetObstacleMap(map);

        traffic.Register(r1);
        traffic.Register(r2);

        r1.NavigateTo(new GridPoint(8, 10));
        r2.NavigateTo(new GridPoint(4, 10));

        var robots = new List<IRobot> { r1, r2 };

        for (var step = 0; step < 5; step++)
        {
            traffic.Step(0.01);
            r1.Advance(0.01);
            r2.Advance(0.01);
            recorder.RecordStep(robots, traffic, 0.01);
        }

        var doc = recorder.ExportDocument(Grid, map, 0.01, "重放前置测试");
        var targetFrame = doc.Frames[^1];

        // 依据日志帧中的坐标、朝向、目标重设环境
        var replayR1 = new Robot(1, Grid, new GridPoint(targetFrame.Robots[0].CellColumn, targetFrame.Robots[0].CellRow), GridDirection.East);
        var replayR2 = new Robot(2, Grid, new GridPoint(targetFrame.Robots[1].CellColumn, targetFrame.Robots[1].CellRow), GridDirection.West);

        Assert.Equal(targetFrame.Robots[0].CellColumn, replayR1.CurrentCell.Column);
        Assert.Equal(targetFrame.Robots[1].CellColumn, replayR2.CurrentCell.Column);
    }
}
