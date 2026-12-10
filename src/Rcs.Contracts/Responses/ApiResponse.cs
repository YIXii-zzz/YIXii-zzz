namespace Rcs.Contracts.Responses;

/// <summary>
/// 统一 RESTful API 响应格式
/// </summary>
public record ApiResponse<T>
{
    public int Code { get; init; } = 0;
    public string Message { get; init; } = "OK";
    public T? Data { get; init; }

    public static ApiResponse<T> Success(T data, string message = "OK") =>
        new() { Code = 0, Message = message, Data = data };

    public static ApiResponse<T> Failure(int code, string message) =>
        new() { Code = code, Message = message, Data = default };
}
