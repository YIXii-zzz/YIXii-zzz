namespace Rcs.Checks;

/// <summary>
/// 极简断言库，供所有检查项目共用。
/// <para>
/// <b>为什么做成共享项目？</b>原先 <c>Rcs.Core.Checks</c> 与 <c>Rcs.Render.Checks</c>
/// 各自复制了一份内容完全相同的 <c>Check.cs</c>（逐行比对确认仅命名空间一行不同）。
/// 两份副本意味着以后要么都改、要么悄悄分叉 —— 断言库一旦分叉，
/// 两个检查项目对"什么算失败"的口径就可能不一致，这是最难排查的一类问题。
/// </para>
/// <para>
/// <b>为什么不做成 NuGet 包？</b>几十行代码、只有一个消费方仓库，
/// 打包发布反而增加了维护环节。项目引用已足够。
/// </para>
/// <para>
/// 这里刻意<b>不</b>在失败时抛异常：一次运行应当把所有问题都报出来，
/// 而不是修好第一个才能看到第二个。失败只累计，最后由
/// <see cref="Failures"/> 决定进程退出码。
/// </para>
/// </summary>
public static class Check
{
    /// <summary>累计失败数。程序末尾用它决定返回 0 还是 1。</summary>
    public static int Failures { get; private set; }

    /// <summary>布尔断言。</summary>
    /// <param name="name">断言名称，会打印出来便于定位。</param>
    /// <param name="condition">必须为 true 才算通过。</param>
    public static void True(string name, bool condition)
    {
        if (condition)
        {
            Console.WriteLine($"PASS  {name}");
            return;
        }

        Failures++;
        Console.WriteLine($"FAIL  {name}");
    }

    /// <summary>相等断言，泛型实现可覆盖字符串、整数、枚举、记录等类型。</summary>
    public static void Equal<T>(string name, T expected, T actual)
    {
        if (EqualityComparer<T>.Default.Equals(expected, actual))
        {
            Console.WriteLine($"PASS  {name} = {actual}");
            return;
        }

        Failures++;
        Console.WriteLine($"FAIL  {name}: 期望 {expected}，实际 {actual}");
    }

    /// <summary>
    /// 浮点近似相等断言。
    /// <para>
    /// 默认容差 1e-9 对应"同一份计算应当逐位一致"的场景；
    /// 涉及物理积分累积或像素取整时必须显式传更大的容差，
    /// 否则会因为浮点误差把正确实现判成失败。
    /// </para>
    /// </summary>
    /// <param name="name">断言名称。</param>
    /// <param name="expected">期望值。</param>
    /// <param name="actual">实际值。</param>
    /// <param name="tolerance">允许的最大绝对误差。</param>
    public static void Near(string name, double expected, double actual, double tolerance = 1e-9)
    {
        if (Math.Abs(expected - actual) <= tolerance)
        {
            Console.WriteLine($"PASS  {name} = {actual:G6}");
            return;
        }

        Failures++;
        Console.WriteLine($"FAIL  {name}: 期望 {expected:G6}，实际 {actual:G6}，容差 {tolerance}");
    }
}
