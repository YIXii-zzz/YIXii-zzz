namespace Rcs.Core.Production;

/// <summary>
/// 产能事件接收契约。
/// <para>
/// 刻意收窄成一个方法：产能统计只需要「又完成了一件活」这一事实，
/// 不需要知道是谁统计的、也不需要回调。收窄接口的直接好处是埋点方
/// （Traffic 协调器、HttpQueueTaskSource、测试替身）之间零耦合。
/// </para>
/// <para>
/// <b>实现必须是线程安全且极轻量的</b>：埋点发生在仿真主循环里，
/// 任何阻塞或分配都会直接拖慢调度。参见 <see cref="ProductionTracker"/>。
/// </para>
/// </summary>
public interface IProductionSink
{
    /// <summary>报告一次产出。实现不得抛异常（埋点方不做异常处理，以免污染调度）。</summary>
    void OnCycleCompleted(in ProductionEvent @event);
}
