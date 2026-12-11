namespace Rcs.Net;

/// <summary>
/// 四通道端点配置：全仓库唯一的端口/地址常量来源。
/// <para>
/// <b>为什么必须集中在一处：</b>此前端口散落在多个宿主里硬编码（UI 的
/// <c>RcsHttpTaskReceiver</c> 写 5000、WES 面板写 5000/5100、Server 靠 Kestrel 默认值），
/// 导致「两个宿主同时启动必然抢占同一端口」且无从发现。集中后任何调整只改本文件，
/// 四个宿主同时生效。
/// </para>
/// <para>
/// <b>为什么 gRPC 必须是独立端口：</b>Kestrel 在<b>明文</b>模式下无法让 HTTP/1.1 与
/// HTTP/2 共存于同一端口——HTTP/2 依赖 ALPN 协商，而 ALPN 只在 TLS 握手期间存在。
/// 想让两者共用 5000 就必须启用 TLS 证书，对演示场景不值得。因此 gRPC 独享 5001
/// 并显式声明 <c>HttpProtocols.Http2</c>。
/// </para>
/// </summary>
public static class RcsEndpoints
{
    /// <summary>RCS REST 基址（任务下发 / 状态查询）。</summary>
    public const string RestBaseUrl = "http://127.0.0.1:5000";

    /// <summary>
    /// RCS REST 监听前缀。
    /// <para>注意末尾斜杠：<see cref="System.Net.HttpListener"/> 的 Prefix 必须带结尾 <c>/</c>。</para>
    /// </summary>
    public const string RestListenPrefix = RestBaseUrl + "/api/v1/tasks/";

    /// <summary>RCS gRPC 基址（明文 h2c）。</summary>
    public const string GrpcBaseUrl = "http://127.0.0.1:5001";

    /// <summary>RCS gRPC 监听端口。</summary>
    public const int GrpcPort = 5001;

    /// <summary>RCS TCP 任务流端口。</summary>
    public const int TcpTaskPort = 5002;

    /// <summary>RCS UDP 遥测广播端口。</summary>
    public const int UdpTelemetryPort = 5003;

    /// <summary>WES 报工回调基址。</summary>
    public const string WesCallbackBaseUrl = "http://127.0.0.1:5100";

    /// <summary>
    /// WES 报工回调监听前缀。
    /// <para>带结尾斜杠，与 <see cref="System.Net.HttpListener"/> 的要求一致。</para>
    /// </summary>
    public const string WesCallbackListenPrefix = WesCallbackBaseUrl + "/api/wes/callback/task-report/";
}
