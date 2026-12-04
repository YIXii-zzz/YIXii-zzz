using System.Text.Json;
using Rcs.Core.Robots;

namespace Rcs.Core.Persistence;

/// <summary>
/// 地图文件读写与校验。
/// <para>
/// <b>设计原则：先校验、后构造。</b>所有合法性检查都在返回 <see cref="MapDocument"/> 之前完成，
/// 因此调用方拿到的一定是可安全装入系统的文档；任何非法输入都以
/// <see cref="MapLoadException"/> 抛出，<b>不会返回半成品</b>。
/// 这条原则是「载入失败不得破坏当前场景」的前提——失败时调用方还没开始动现场。
/// </para>
/// <para>
/// 文件读写只用 <see cref="File"/> 的同步 API：地图文件很小（演示图约 40 个障碍格），
/// 引入异步只会让 UI 回调变复杂而没有可感知收益。
/// </para>
/// </summary>
public static class MapFile
{
    /// <summary>
    /// 建议的扩展名（单点扩展名）。
    /// <para>
    /// 故意<b>不</b>用 <c>.rcsmap.json</c> 这种双扩展名：<see cref="Path.GetFileNameWithoutExtension(string)"/>
    /// 只剥掉最后一段，会把 <c>仓库.rcsmap.json</c> 变成 <c>仓库.rcsmap</c> 当成地图名。
    /// 单点扩展名让「文件名 ↔ 地图名」的换算没有歧义。
    /// </para>
    /// </summary>
    public const string DefaultExtension = ".rcsmap";

    /// <summary>文件对话框过滤器。内容仍是 JSON，因此保留一个 *.json 选项便于外部工具打开。</summary>
    public const string DialogFilter =
        "RCS 地图 (*.rcsmap)|*.rcsmap|JSON 文件 (*.json)|*.json|所有文件 (*.*)|*.*";

    /// <summary>
    /// 地图尺寸上限。
    /// <para>
    /// <b>为什么需要上限？</b>不是为了「限制功能」，而是防住两类真实故障：
    /// ① 文件里写了 <c>columns: 2000000</c>，<c>new bool[列×行]</c> 直接 OOM 崩进程；
    /// ② 列×行 超过 <see cref="int"/> 范围时乘法溢出成负数，<see cref="GridObstacleMap"/>
    /// 构造会抛一个对用户毫无意义的 <see cref="OverflowException"/>。
    /// </para>
    /// <para>
    /// 取值 512 的依据：障碍地图是<b>格级</b>结构，512×512 = 26 万格，
    /// 对应 0.55 m 格距下 281 m × 281 m 的场地，已远超仓储场景需要；
    /// 同时 26 万布尔仅 256 KB，内存无压力。
    /// </para>
    /// </summary>
    public const int MaxDimension = 512;

    /// <summary>格距上限（米）。超过 10 m 的格子已不属于「栅格仓储」范畴，多为误填。</summary>
    public const double MaxCellMeters = 10d;

    /// <summary>名称最大长度，避免界面标签被无限撑开。</summary>
    public const int MaxNameLength = 64;

    /// <summary>
    /// 保存地图到文件。<b>先写临时文件再原子替换</b>，避免写到一半失败留下损坏文件。
    /// </summary>
    /// <exception cref="MapLoadException">目录不可写、磁盘满等 I/O 错误。</exception>
    public static void Save(string path, MapDocument document)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(path);
        ArgumentNullException.ThrowIfNull(document);

        // 保存前也校验一遍：防止把非法尺寸写成「看起来正常」的文件，
        // 等到别人载入时才报错——那时已经很难追溯是哪次保存引入的。
        Validate(document);

        var json = JsonSerializer.Serialize(document, MapDocument.SerializerOptions);

        var tempPath = path + ".tmp";
        try
        {
            var directory = Path.GetDirectoryName(Path.GetFullPath(path));
            if (!string.IsNullOrEmpty(directory))
            {
                Directory.CreateDirectory(directory);
            }

            File.WriteAllText(tempPath, json);

            // File.Move(overwrite: true) 在同卷上是原子替换（NTFS）。
            File.Move(tempPath, path, overwrite: true);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or NotSupportedException)
        {
            TryDelete(tempPath);

            throw new MapLoadException($"保存地图失败：{ex.Message}", ex);
        }
    }

    /// <summary>
    /// 读取并校验地图文件。返回的文档保证可安全装入系统。
    /// </summary>
    /// <exception cref="MapLoadException">文件不存在、JSON 非法、或数据不满足约束。</exception>
    public static MapDocument Load(string path)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(path);

        if (!File.Exists(path))
        {
            throw new MapLoadException($"地图文件不存在：{path}");
        }

        string json;
        try
        {
            json = File.ReadAllText(path);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or NotSupportedException)
        {
            throw new MapLoadException($"读取地图文件失败：{ex.Message}", ex);
        }

        if (string.IsNullOrWhiteSpace(json))
        {
            throw new MapLoadException("地图文件为空。");
        }

        MapDocument? document;
        try
        {
            document = JsonSerializer.Deserialize<MapDocument>(json, MapDocument.SerializerOptions);
        }
        catch (JsonException ex)
        {
            throw new MapLoadException($"地图文件不是合法的 JSON：{ex.Message}", ex);
        }

        if (document is null)
        {
            throw new MapLoadException("地图文件内容为空对象。");
        }

        // 名称缺省时用文件名兜底，而不是让界面显示空字符串。
        if (string.IsNullOrWhiteSpace(document.Name))
        {
            var fallback = Path.GetFileNameWithoutExtension(path);
            document.Name = fallback.Length > MaxNameLength
                ? fallback[..MaxNameLength]
                : fallback;
        }

        Validate(document);
        return document;
    }

    /// <summary>
    /// 校验文档是否可安全装入系统。通过则返回（无副作用），否则抛
    /// <see cref="MapLoadException"/>，消息面向用户、可直接显示。
    /// </summary>
    public static void Validate(MapDocument document)
    {
        ArgumentNullException.ThrowIfNull(document);

        if (document.FormatVersion != MapDocument.CurrentFormatVersion)
        {
            throw new MapLoadException(
                $"不支持的地图格式版本 {document.FormatVersion}，"
                + $"本程序支持版本 {MapDocument.CurrentFormatVersion}。");
        }

        if (document.Columns <= 0 || document.Rows <= 0)
        {
            throw new MapLoadException($"地图尺寸非法：{document.Columns} 列 × {document.Rows} 行，列数与行数都必须为正。");
        }

        if (document.Columns > MaxDimension || document.Rows > MaxDimension)
        {
            throw new MapLoadException(
                $"地图尺寸过大：{document.Columns} 列 × {document.Rows} 行，单边上限 {MaxDimension} 格。");
        }

        // 先排掉 NaN：它与任何数比较都为 false，若不先拦，下面的上下限检查会全部放行。
        if (double.IsNaN(document.CellMeters) || double.IsInfinity(document.CellMeters))
        {
            throw new MapLoadException("格距不是有效数字。");
        }

        // 【格距下限：必须来自 RobotPhysicalSpec 的真实约束，不能硬编码】
        // 低于该值时车体缩放系数无解，原地旋转永远不可行，而且系统不会报任何错——
        // 现象是「程序运行正常，但所有车一动不动」。这是必须拦住的静默失效。
        var minCell = RobotPhysicalSpec.MinimumCellMeters;
        if (document.CellMeters < minCell)
        {
            throw new MapLoadException(
                $"格距过小：{document.CellMeters:F4} m，必须大于 {minCell:F4} m"
                + "（否则机器人无法在原地旋转，整车会永久卡死）。");
        }

        if (document.CellMeters > MaxCellMeters)
        {
            throw new MapLoadException(
                $"格距过大：{document.CellMeters:F4} m，上限 {MaxCellMeters:F1} m。");
        }

        if (document.Name is null)
        {
            throw new MapLoadException("地图名称为空。");
        }

        if (document.Name.Length > MaxNameLength)
        {
            throw new MapLoadException($"地图名称过长（{document.Name.Length} 字符，上限 {MaxNameLength}）。");
        }

        if (document.Obstacles is null)
        {
            throw new MapLoadException("障碍格列表为 null。");
        }

        // 障碍格：越界与重复都视为数据错误。
        // 越界会在 GridObstacleMap.SetBlocked 里抛 ArgumentOutOfRangeException，
        // 那个消息对用户没有意义（"格子超出地图范围"却不说是哪一个），所以在这一层拦。
        var seen = new HashSet<(int, int)>();
        foreach (var cell in document.Obstacles)
        {
            if (cell is null)
            {
                throw new MapLoadException("障碍格列表含空元素。");
            }

            if (cell.Column < 0 || cell.Column >= document.Columns
                || cell.Row < 0 || cell.Row >= document.Rows)
            {
                throw new MapLoadException(
                    $"障碍格 ({cell.Column}, {cell.Row}) 超出地图范围 "
                    + $"（列 0..{document.Columns - 1}，行 0..{document.Rows - 1}）。");
            }

            if (!seen.Add((cell.Column, cell.Row)))
            {
                throw new MapLoadException($"障碍格 ({cell.Column}, {cell.Row}) 重复出现。");
            }
        }
    }

    private static void TryDelete(string path)
    {
        try
        {
            if (File.Exists(path))
            {
                File.Delete(path);
            }
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            // 临时文件清理失败不应掩盖真正的错误；留一个残文件比抛第二个异常好。
        }
    }
}

/// <summary>
/// 地图文件相关操作的失败。<b>刻意与 <see cref="IOException"/> 分开</b>：
/// UI 需要把消息原样展示给用户，而不是显示堆栈或英文异常名。
/// </summary>
public sealed class MapLoadException : Exception
{
    public MapLoadException(string message)
        : base(message)
    {
    }

    public MapLoadException(string message, Exception innerException)
        : base(message, innerException)
    {
    }
}
