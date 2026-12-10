using Rcs.Contracts.Requests;
using Rcs.Wes.Simulator.Business;
using Rcs.Wes.Simulator.Callbacks;
using Rcs.Wes.Simulator.Clients;

var builder = WebApplication.CreateBuilder(args);

// 注册 WES 业务存储与生成器
builder.Services.AddSingleton<IOrderStore, InMemoryOrderStore>();
builder.Services.AddSingleton<OrderGenerator>();

// 配置针对 RCS 的 HttpClient
string rcsBaseUrl = builder.Configuration["Rcs:BaseUrl"] ?? "http://localhost:5000";
builder.Services.AddHttpClient<IRcsDispatchClient, RcsDispatchClient>(client =>
{
    client.BaseAddress = new Uri(rcsBaseUrl);
    client.Timeout = TimeSpan.FromSeconds(5);
});

var app = builder.Build();

// 挂载 WES 报工回调 HTTP 服务端端点
app.MapWesCallbackEndpoints();

// 简单的健康检查与看板 API
app.MapGet("/api/wes/stats", (IOrderStore store) =>
{
    var stats = store.GetStatistics();
    return Results.Ok(new
    {
        TotalOrders = stats.Total,
        Completed = stats.Completed,
        Pending = stats.Pending,
        Failed = stats.Failed
    });
});

// 手工/测试触发生成并派发任务的 API
app.MapPost("/api/wes/dispatch-sample", async (
    OrderGenerator generator, 
    IOrderStore store, 
    IRcsDispatchClient client, 
    HttpContext context) =>
{
    var order = generator.GenerateOrder();
    store.Add(order);

    string callbackUrl = $"{context.Request.Scheme}://{context.Request.Host}/api/wes/callback/task-report";
    var request = generator.ToCreateTaskRequest(order, callbackUrl);

    var sendResult = await client.SendTaskAsync(request);
    if (sendResult.Code == 0)
    {
        store.MarkDispatched(order.OrderId);
    }
    else
    {
        store.MarkFailed(order.OrderId, sendResult.Message);
    }

    return Results.Ok(new { Order = order, SendResult = sendResult });
});

Console.WriteLine("==================================================");
Console.WriteLine("  仿真 WES 仓储执行系统已启动");
Console.WriteLine($"  - 回调服务监听: http://localhost:5100 (或配置端口)");
Console.WriteLine($"  - RCS 目标地址: {rcsBaseUrl}");
Console.WriteLine("==================================================");

app.Run();
