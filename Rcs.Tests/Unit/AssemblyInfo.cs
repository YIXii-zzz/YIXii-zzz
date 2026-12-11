using Xunit;

// 【为什么全局关闭测试并行】
//
// 本程序集里存在一批依赖「真实时间推进」的测试（SimulationControlTests、
// SpeedContinuityTests、TrafficCoordinationTests 等）：它们启动仿真线程、
// 用 Thread.Sleep 等待，然后做 9 位小数的浮点断言（例如
// Assert.Equal(xFrozen, robot.Snapshot.XMeters, 9)）。
//
// 一旦与其它测试类并行，CPU 争抢会让仿真线程在同样的墙钟时间内多推进几步，
// 断言随即失败。实测证据：同一份代码串行跑全量 → 这些用例全部通过；
// 并行跑 → SimulationControlTests 新增失败。这属于测试资源隔离问题，
// 与产品行为无关。
//
// 全量串行约 12 秒，代价可接受；换取的是「同样的代码永远得到同样的结论」，
// 这是回归测试最基本的要求。
[assembly: CollectionBehavior(DisableTestParallelization = true)]
