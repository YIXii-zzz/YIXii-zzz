using Rcs.Server.Endpoints;
using Rcs.Server.Services;

var builder = WebApplication.CreateBuilder(args);

// 注册仿真核心管理器为单例
builder.Services.AddSingleton<RcsSimulationManager>();

// 注册 Webhook 派发服务
builder.Services.AddHttpClient<TaskReportWebhookDispatcher>(client =>
{
    client.Timeout = TimeSpan.FromSeconds(5);
});
builder.Services.AddSingleton<TaskReportWebhookDispatcher>();

var app = builder.Build();

// 启动仿真管理器与 Webhook 监听
var simManager = app.Services.GetRequiredService<RcsSimulationManager>();
_ = app.Services.GetRequiredService<TaskReportWebhookDispatcher>(); // 激活单例监听
simManager.Start();

// 挂载 RESTful API 端点
app.MapRcsEndpoints();

app.MapGet("/", () => Results.Ok(new { System = "RCS HTTP Core Server", Status = "Running" }));

Console.WriteLine("==================================================");
Console.WriteLine("  简易 RCS 交通调度 HTTP 服务端已启动");
Console.WriteLine("  - 端口: 5000 (默认)");
Console.WriteLine("  - 仿真物理引擎: 自动推进中 (10ms 步长)");
Console.WriteLine("==================================================");

app.Run();
