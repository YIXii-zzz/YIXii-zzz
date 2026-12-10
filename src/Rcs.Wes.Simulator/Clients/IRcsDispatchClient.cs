using Rcs.Contracts.Requests;
using Rcs.Contracts.Responses;

namespace Rcs.Wes.Simulator.Clients;

public interface IRcsDispatchClient
{
    Task<ApiResponse<string>> SendTaskAsync(CreateTaskRequest request, CancellationToken ct = default);
    Task<ApiResponse<TaskStatusResponse>> GetTaskStatusAsync(string taskId, CancellationToken ct = default);
}
