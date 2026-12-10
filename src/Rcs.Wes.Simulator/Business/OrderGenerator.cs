using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;
using Rcs.Contracts.Requests;

namespace Rcs.Wes.Simulator.Business;

public class OrderGenerator
{
    private static int _seqCounter = 0;
    private readonly Random _random;

    public OrderGenerator(int? seed = null)
    {
        _random = seed.HasValue ? new Random(seed.Value) : new Random();
    }

    /// <summary>
    /// 生成单个搬运/拣选业务工单
    /// </summary>
    public WesOrder GenerateOrder(TaskType taskType = TaskType.ShelfPick, GridPointDto? target = null, int? workstationId = null)
    {
        int seq = Interlocked.Increment(ref _seqCounter);
        string orderId = $"WES-{DateTime.UtcNow:yyyyMMddHHmmss}-{seq:D4}";
        string sku = $"SKU-{_random.Next(1000, 9999)}";

        // 默认仓储有效栅格范围 (例如 36x24 地图中的货架区)
        GridPointDto cell = target ?? new GridPointDto(_random.Next(2, 34), _random.Next(2, 22));
        int ws = workstationId ?? _random.Next(1, 5);

        return new WesOrder
        {
            OrderId = orderId,
            Sku = sku,
            TaskType = taskType,
            TargetCell = cell,
            WorkstationId = ws,
            Priority = _random.Next(1, 10),
            Status = WesOrderStatus.Created
        };
    }

    /// <summary>
    /// 将业务工单转换为面向 RCS 的创建请求
    /// </summary>
    public CreateTaskRequest ToCreateTaskRequest(WesOrder order, string callbackUrl)
    {
        return new CreateTaskRequest
        {
            TaskId = order.OrderId,
            Priority = order.Priority,
            TaskType = order.TaskType,
            TargetCell = order.TargetCell,
            WorkstationId = order.WorkstationId,
            CallbackUrl = callbackUrl
        };
    }
}
