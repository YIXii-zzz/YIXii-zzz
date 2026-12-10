using System.Net.Http.Json;
using System.Text.Json;
using Rcs.Contracts.Requests;
using Rcs.Contracts.Responses;

namespace Rcs.Wes.Simulator.Clients;

/// <summary>
/// WES 面向 RCS 的 HTTP 客户端实现 (HttpClient 封装)
/// </summary>
public class RcsDispatchClient : IRcsDispatchClient
{
    private readonly HttpClient _httpClient;
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNameCaseInsensitive = true
    };

    public RcsDispatchClient(HttpClient httpClient)
    {
        _httpClient = httpClient ?? throw new ArgumentNullException(nameof(httpClient));
    }

    /// <summary>
    /// 向 RCS 下发搬运任务 (POST /api/v1/tasks)
    /// </summary>
    public async Task<ApiResponse<string>> SendTaskAsync(CreateTaskRequest request, CancellationToken ct = default)
    {
        try
        {
            var response = await _httpClient.PostAsJsonAsync("/api/v1/tasks", request, ct);
            if (!response.IsSuccessStatusCode)
            {
                string errText = await response.Content.ReadAsStringAsync(ct);
                return ApiResponse<string>.Failure((int)response.StatusCode, $"RCS 返回错误状态码: {response.StatusCode}, 详情: {errText}");
            }

            var result = await response.Content.ReadFromJsonAsync<ApiResponse<string>>(JsonOptions, ct);
            return result ?? ApiResponse<string>.Failure(-1, "反序列化 RCS 响应失败");
        }
        catch (HttpRequestException ex)
        {
            return ApiResponse<string>.Failure(-2, $"网络请求异常: {ex.Message}");
        }
        catch (TaskCanceledException)
        {
            return ApiResponse<string>.Failure(-3, "请求超时或被取消");
        }
        catch (Exception ex)
        {
            return ApiResponse<string>.Failure(-99, $"未知异常: {ex.Message}");
        }
    }

    /// <summary>
    /// 查询 RCS 任务执行状态 (GET /api/v1/tasks/{taskId})
    /// </summary>
    public async Task<ApiResponse<TaskStatusResponse>> GetTaskStatusAsync(string taskId, CancellationToken ct = default)
    {
        try
        {
            var response = await _httpClient.GetAsync($"/api/v1/tasks/{Uri.EscapeDataString(taskId)}", ct);
            if (!response.IsSuccessStatusCode)
            {
                return ApiResponse<TaskStatusResponse>.Failure((int)response.StatusCode, $"查询失败: {response.StatusCode}");
            }

            var result = await response.Content.ReadFromJsonAsync<ApiResponse<TaskStatusResponse>>(JsonOptions, ct);
            return result ?? ApiResponse<TaskStatusResponse>.Failure(-1, "反序列化任务状态失败");
        }
        catch (Exception ex)
        {
            return ApiResponse<TaskStatusResponse>.Failure(-99, $"查询异常: {ex.Message}");
        }
    }
}
