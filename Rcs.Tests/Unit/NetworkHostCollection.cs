using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// 需要启动真实网络宿主的测试共用的 xUnit 集合定义。
/// <para>
/// <b>为什么必须归入同一个集合：</b>同一集合内的测试类互不并行。这些类各自会起
/// Kestrel / TcpListener / UdpClient 宿主，与时间敏感测试并行时会造成 CPU 争抢，
/// 让 <c>SimulationControlTests</c> 等依赖真实时间推进的用例多跑几步，
/// 从而在 9 位小数精度的断言上失败（已实测：串行跑全量时它们全部通过）。
/// </para>
/// <para>
/// 归入独立集合是<b>隔离测试资源</b>，不是放宽断言——产品行为没有被修改。
/// </para>
/// </summary>
[CollectionDefinition(Name, DisableParallelization = true)]
public sealed class NetworkHostCollection
{
    /// <summary>集合名称。</summary>
    public const string Name = "NetworkHost";
}
