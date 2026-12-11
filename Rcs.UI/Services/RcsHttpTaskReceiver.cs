using System.Net;
using System.Net.Http.Json;
using System.Text.Json;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Enums;
using Rcs.Contracts.Requests;

namespace Rcs.UI.Services;

/// <summary>
/// RCS 界面端轻量 HTTP 任务接收器与报工分发器 (监听 5000 端口)
/// </summary>
public sealed class RcsHttpTaskReceiver : IDisposable
{
    private readonly HttpListener _listener = new();
    private readonly HttpClient _httpClient = new() { Timeout = TimeSpan.FromSeconds(5) };
    private bool _running = false;

    public const string ListenPrefix = "http://127.0.0.1:5000/api/v1/tasks/";

    /// <summary>当收到外部 HTTP 任务时触发</summary>
    public event Action<CreateTaskRequest>? TaskReceived;

    /// <summary>
    /// 任务受理后回查「这张单落到了哪台车」。
    /// <para>
    /// <b>为什么由 RCS 侧提供回调而不是让 WES 自己推断：</b>派题发生在协调器内部，
    /// 只有 RCS 知道最终是哪台车接单。WES 若靠「哪台车在动」去猜，多车并发时必然猜错。
    /// </para>
    /// </summary>
    public Func<string, string?>? ResolveAssignedRobot { get; set; }

    public void Start()
    {
        try
        {
            _listener.Prefixes.Add(ListenPrefix);
            _listener.Start();
            _running = true;
            _listener.BeginGetContext(OnContextReceived, null);
        }
        catch (Exception ex)
        {
            System.Diagnostics.Debug.WriteLine($"[RCS Server] 5000 端口监听异常: {ex.Message}");
        }
    }

    private void OnContextReceived(IAsyncResult ar)
    {
        if (!_running) return;

        HttpListenerContext context;
        try
        {
            context = _listener.EndGetContext(ar);
            _listener.BeginGetContext(OnContextReceived, null);
        }
        catch
        {
            return;
        }

        try
        {
            if (context.Request.HttpMethod == "POST")
            {
                using var reader = new StreamReader(context.Request.InputStream, context.Request.ContentEncoding);
                string json = reader.ReadToEnd();
                var req = JsonSerializer.Deserialize<CreateTaskRequest>(json, new JsonSerializerOptions
                {
                    PropertyNameCaseInsensitive = true
                });

                if (req is not null)
                {
                    TaskReceived?.Invoke(req);
                }

                var robot = req is null ? null : ResolveAssignedRobot?.Invoke(req.TaskId);
                string body = robot is null
                    ? "{\"code\":0,\"message\":\"Task accepted by RCS UI\",\"assignedRobotId\":null}"
                    : $"{{\"code\":0,\"message\":\"Task accepted by RCS UI\",\"assignedRobotId\":\"{robot}\"}}";

                byte[] resp = System.Text.Encoding.UTF8.GetBytes(body);
                context.Response.StatusCode = 202;
                context.Response.ContentType = "application/json";
                context.Response.OutputStream.Write(resp);
            }
            else if (context.Request.HttpMethod == "GET")
            {
                // 响应 WES 对 /api/v1/tasks/{taskId} 的接单车辆状态查询
                var path = context.Request.Url?.AbsolutePath ?? string.Empty;
                string? taskId = null;
                const string prefix = "/api/v1/tasks/";
                if (path.StartsWith(prefix, StringComparison.OrdinalIgnoreCase))
                {
                    taskId = Uri.UnescapeDataString(path[prefix.Length..].Trim('/'));
                }

                var robot = !string.IsNullOrEmpty(taskId) ? ResolveAssignedRobot?.Invoke(taskId) : null;
                string body = robot is null
                    ? "{\"code\":0,\"message\":\"success\",\"data\":{\"assignedRobotId\":null}}"
                    : $"{{\"code\":0,\"message\":\"success\",\"data\":{{\"assignedRobotId\":\"{robot}\"}}}}";

                byte[] resp = System.Text.Encoding.UTF8.GetBytes(body);
                context.Response.StatusCode = 200;
                context.Response.ContentType = "application/json";
                context.Response.OutputStream.Write(resp);
            }
            else
            {
                context.Response.StatusCode = 405;
            }
        }
        catch (Exception ex)
        {
            System.Diagnostics.Debug.WriteLine($"[RCS Server] 处理请求失败: {ex.Message}");
            try { context.Response.StatusCode = 500; } catch { }
        }
        finally
        {
            try
            {
                context.Response.Close();
            }
            catch
            {
                // 客户端提前断开连接时忽略关闭异常
            }
        }
    }

    /// <summary>
    /// 当小车到达目标点或任务完结/失败时，异步向 WES 报工回调
    /// </summary>
    public async Task ReportTaskCompletedAsync(
        string? callbackUrl,
        string taskId,
        int robotId,
        long durationMs,
        TaskExecutionStatus status = TaskExecutionStatus.Completed,
        string? errorMessage = null)
    {
        if (string.IsNullOrWhiteSpace(callbackUrl)) return;

        try
        {
            var report = new TaskCompletedReport
            {
                TaskId = taskId,
                Status = status,
                RobotId = robotId > 0 ? $"AGV-{robotId:D2}" : "-",
                CompletedTimeUtc = DateTime.UtcNow,
                ExecutionDurationMs = durationMs,
                ErrorMessage = errorMessage
            };

            await _httpClient.PostAsJsonAsync(callbackUrl, report);
        }
        catch (Exception ex)
        {
            System.Diagnostics.Debug.WriteLine($"[RCS Server] 报工回调发送失败: {ex.Message}");
        }
    }

    public void Dispose()
    {
        _running = false;
        try { _listener.Stop(); } catch { }
        _httpClient.Dispose();
    }
}
