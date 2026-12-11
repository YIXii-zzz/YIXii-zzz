using System.Net;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Server.Kestrel.Core;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;
using Rcs.Net;
using Rcs.Net.Grpc;

namespace Rcs.UI.Services;

/// <summary>
/// 在 WinForms 进程内托管 gRPC 服务端的后台宿主。
/// <para>
/// <b>为什么必须另起线程：</b><c>Application.Run()</c> 会独占主线程并阻塞在消息循环里，
/// 主线程上根本走不到 <c>app.Run()</c>。因此 Web 宿主必须在后台线程启动，
/// 主线程继续跑 WinForms 消息循环。两者互不干扰（已实测验证：
/// 主线程阻塞期间 Kestrel 仍能正常响应 HTTP/2 请求）。
/// </para>
/// <para>
/// <b>为什么 gRPC 占用独立端口 5001 而不是与 REST 共用 5000：</b>
/// Kestrel 在<b>明文</b>下无法让 HTTP/1.1 与 HTTP/2 共存——HTTP/2 依赖 ALPN 协商，
/// 而 ALPN 只在 TLS 握手期间存在。共用端口就必须上证书，对演示场景不值得。
/// </para>
/// <para>
/// <b>为什么这里不直接引 <c>WebApplication</c> 的完整能力：</b>本宿主只需要
/// 「监听一个 Http2 端口 + 挂一个 gRPC 服务」，不需要静态文件、中间件管道、
/// 配置系统。保持最小化可以降低与 WinForms 的耦合面。
/// </para>
/// </summary>
public sealed class RcsUiWebHost : IDisposable
{
    private readonly Func<Rcs.Net.Telemetry.FleetTelemetrySnapshot> _snapshotProvider;
    private readonly Func<IReadOnlyList<string?>>? _taskIdProvider;

    private Thread? _hostThread;
    private WebApplication? _app;
    private FleetStateServiceImpl? _service;
    private int _disposed;

    /// <summary>宿主是否已成功启动。</summary>
    public bool IsRunning { get; private set; }

    /// <summary>启动失败的原因（<see cref="IsRunning"/> 为 false 时有值）。</summary>
    public string? StartupError { get; private set; }

    /// <summary>实际监听的端口（启动成功后有效）。</summary>
    public int ListenPort { get; private set; }

    /// <summary>gRPC 服务实现（供诊断读取调用计数）。</summary>
    public FleetStateServiceImpl? Service => _service;

    public RcsUiWebHost(
        Func<Rcs.Net.Telemetry.FleetTelemetrySnapshot> snapshotProvider,
        Func<IReadOnlyList<string?>>? taskIdProvider = null)
    {
        _snapshotProvider = snapshotProvider ?? throw new ArgumentNullException(nameof(snapshotProvider));
        _taskIdProvider = taskIdProvider;
    }

    /// <summary>
    /// 启动后台宿主并等待就绪。
    /// </summary>
    /// <param name="port">监听端口，默认 <see cref="RcsEndpoints.GrpcPort"/>。</param>
    /// <param name="timeout">等待启动的最长时间。</param>
    /// <returns>成功启动返回 true。</returns>
    public bool Start(int port = RcsEndpoints.GrpcPort, TimeSpan? timeout = null)
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);

        if (_hostThread is not null)
        {
            return IsRunning;
        }

        var ready = new ManualResetEventSlim(false);
        var waitTimeout = timeout ?? TimeSpan.FromSeconds(15);

        _hostThread = new Thread(() => HostThreadMain(port, ready))
        {
            IsBackground = true,
            Name = "rcs-grpc-host",
        };
        _hostThread.Start();

        ready.Wait(waitTimeout);
        return IsRunning;
    }

    private void HostThreadMain(int port, ManualResetEventSlim ready)
    {
        try
        {
            var builder = WebApplication.CreateBuilder();

            builder.WebHost.ConfigureKestrel(options =>
            {
                // 显式声明 h2c：只有纯 HTTP/2 的端口才能承载 gRPC。
                options.Listen(IPAddress.Loopback, port, listen => listen.Protocols = HttpProtocols.Http2);
            });

            _service = new FleetStateServiceImpl(_snapshotProvider, _taskIdProvider);
            builder.Services.AddSingleton(_service);
            builder.Services.AddGrpc();

            var app = builder.Build();
            app.MapGrpcService<FleetStateServiceImpl>();

            // 先 StartAsync 再置就绪标志：否则会出现「标志已置但端口还没监听」的竞态。
            app.StartAsync().GetAwaiter().GetResult();

            _app = app;
            ListenPort = port;
            IsRunning = true;
            ready.Set();

            // 阻塞在后台线程直到进程退出或 Dispose。
            app.WaitForShutdown();
        }
        catch (Exception ex)
        {
            StartupError = $"{ex.GetType().Name}: {ex.Message}";
            IsRunning = false;
            ready.Set();
        }
    }

    /// <summary>
    /// 停止宿主。已启动时优雅关闭，未启动时静默返回。
    /// </summary>
    public void Stop()
    {
        var app = _app;
        if (app is null)
        {
            return;
        }

        try
        {
            app.StopAsync(TimeSpan.FromSeconds(3)).GetAwaiter().GetResult();
        }
        catch
        {
            // 关闭期异常不影响后续释放。
        }

        try
        {
            app.DisposeAsync().AsTask().GetAwaiter().GetResult();
        }
        catch
        {
        }

        _app = null;
        IsRunning = false;
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        Stop();

        // 后台线程是 IsBackground=true，进程退出时会自动结束；
        // 这里给一个短暂等待让 WaitForShutdown 有机会返回。
        _hostThread?.Join(TimeSpan.FromSeconds(2));
        _hostThread = null;
    }
}
