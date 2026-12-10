using System.Collections.Concurrent;

namespace Rcs.Wes.Simulator.Business;

public interface IOrderStore
{
    void Add(WesOrder order);
    bool TryGet(string orderId, out WesOrder? order);
    IEnumerable<WesOrder> GetAll();
    bool MarkDispatched(string orderId);
    bool MarkExecuting(string orderId, string robotId);
    bool MarkCompleted(string orderId, string? robotId, out WesOrder? completedOrder);
    bool MarkFailed(string orderId, string error);
    (int Total, int Completed, int Pending, int Failed) GetStatistics();
}

public class InMemoryOrderStore : IOrderStore
{
    private readonly ConcurrentDictionary<string, WesOrder> _orders = new();

    public void Add(WesOrder order) => _orders[order.OrderId] = order;

    public bool TryGet(string orderId, out WesOrder? order) => _orders.TryGetValue(orderId, out order);

    public IEnumerable<WesOrder> GetAll() => _orders.Values;

    public bool MarkDispatched(string orderId)
    {
        if (_orders.TryGetValue(orderId, out var order))
        {
            order.Status = WesOrderStatus.Dispatched;
            return true;
        }
        return false;
    }

    public bool MarkExecuting(string orderId, string robotId)
    {
        if (_orders.TryGetValue(orderId, out var order))
        {
            order.Status = WesOrderStatus.Executing;
            order.AssignedRobotId = robotId;
            return true;
        }
        return false;
    }

    public bool MarkCompleted(string orderId, string? robotId, out WesOrder? completedOrder)
    {
        if (_orders.TryGetValue(orderId, out var order))
        {
            order.Status = WesOrderStatus.Completed;
            order.CompletedAtUtc = DateTime.UtcNow;
            if (!string.IsNullOrEmpty(robotId))
            {
                order.AssignedRobotId = robotId;
            }
            completedOrder = order;
            return true;
        }
        completedOrder = null;
        return false;
    }

    public bool MarkFailed(string orderId, string error)
    {
        if (_orders.TryGetValue(orderId, out var order))
        {
            order.Status = WesOrderStatus.Failed;
            return true;
        }
        return false;
    }

    public (int Total, int Completed, int Pending, int Failed) GetStatistics()
    {
        var all = _orders.Values.ToList();
        int total = all.Count;
        int completed = all.Count(o => o.Status == WesOrderStatus.Completed);
        int failed = all.Count(o => o.Status == WesOrderStatus.Failed);
        int pending = total - completed - failed;
        return (total, completed, pending, failed);
    }
}
