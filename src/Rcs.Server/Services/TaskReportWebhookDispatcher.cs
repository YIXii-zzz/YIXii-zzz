using System.Net.Http.Json;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Enums;
using Rcs.Core.Tasks;

namespace Rcs.Server.Services;

/// <summary>
/// 监听 RCS 任务完成事件，并通过 HTTP Client 异步向 WES Webhook 报工
/// </summary>
public sealed class TaskReportWebhookDispatcher : IDisposable
{
    private readonly HttpClient _httpClient;
    private readonly RcsSimulationManager _manager;
    private readonly ILogger<TaskReportWebhookDispatcher> _logger;

    public TaskReportWebhookDispatcher(
        HttpClient httpClient,
        RcsSimulationManager manager,
        ILogger<TaskReportWebhookDispatcher> logger)
    {
        _httpClient = httpClient ?? throw new ArgumentNullException(nameof(httpClient));
        _manager = manager ?? throw new ArgumentNullException(nameof(manager));
        _logger = logger ?? throw new ArgumentNullException(nameof(logger));

        _manager.TaskSource.TaskCompleted += OnTaskCompleted;
    }

    private void OnTaskCompleted(HttpTaskCompletedArgs args)
    {
        if (string.IsNullOrWhiteSpace(args.Task.CallbackUrl))
        {
            _logger.LogInformation("任务 {TaskId} 已完成，但未配置 CallbackUrl，跳过 Webhook 报工", args.Task.TaskId);
            return;
        }

        // 异步后台派发，不阻塞仿真主循环线程
        _ = DispatchWebhookAsync(args.Task.CallbackUrl, args);
    }

    private async Task DispatchWebhookAsync(string callbackUrl, HttpTaskCompletedArgs args)
    {
        try
        {
            var report = new TaskCompletedReport
            {
                TaskId = args.Task.TaskId,
                Status = TaskExecutionStatus.Completed,
                RobotId = $"AGV-{args.RobotId:D2}",
                CompletedTimeUtc = DateTime.UtcNow,
                ExecutionDurationMs = args.DurationMs
            };

            _logger.LogInformation("向 WES 发送报工回调: {Url}, TaskId: {TaskId}, Robot: {RobotId}", 
                callbackUrl, report.TaskId, report.RobotId);

            var resp = await _httpClient.PostAsJsonAsync(callbackUrl, report);
            if (!resp.IsSuccessStatusCode)
            {
                _logger.LogWarning("WES 报工回调响应异常: {StatusCode}", resp.StatusCode);
            }
        }
        catch (Exception ex)
        {
            _logger.LogError(ex, "发送 WES 报工回调失败: {Url}", callbackUrl);
        }
    }

    public void Dispose()
    {
        _manager.TaskSource.TaskCompleted -= OnTaskCompleted;
    }
}
