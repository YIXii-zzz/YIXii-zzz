namespace Rcs.Core.Input;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Input（驾驶输入）
// ═══════════════════════════════════════════════════════════════════
// 把「原始按键」归一成「驾驶意图」的最小模块，只有两个类型（本文件）：
//   · DriveCommand    —— 三个指令：前进 / 左转 / 右转；
//   · DriveInputState —— 按键状态机：去重 OS 自动重复、累计按住时长（仿真秒）。
// 上层（Robot）只消费意图与时长，不关心具体键位；键位映射在 UI 层
// （RCS/Input/DriveKeyMap.cs），因此换键位不改 Core。
// 依赖方向：Input 不依赖任何其他模块（最底层之一）。
// ═══════════════════════════════════════════════════════════════════

/// <summary>驾驶指令。方向键与 WASD 都映射到这三个指令。</summary>
public enum DriveCommand
{
    Forward,
    TurnLeft,
    TurnRight,
}

/// <summary>
/// 按键状态机：把原始 KeyDown/KeyUp 归一成<b>至多一条</b>驾驶意图。
/// <para>
/// <b>单指令语义（系统要求）：</b>不存在指令等待队列，同一时刻只保存并执行一条指令。
/// </para>
/// <list type="bullet">
///   <item><b>同时按下</b>：只保留 <see cref="DriveCommand.Forward"/>（优先级最高）。</item>
///   <item><b>先后按下</b>：<b>停止先前指令、改执行后一条</b>——新指令立即抢占。</item>
///   <item><b>松开当前指令</b>：该指令结束；若此时仍有其它键物理按着，
///         按同一优先级规则重新选出一条（<b>压制解除</b>）——那些键一直是
///         用户按着的持续状态，不是被暂存等待的指令，因此不违反「无队列」。</item>
/// </list>
/// <para>
/// <b>为什么必须区分「新指令」与「OS 自动重复」：</b>按住不放时 WinForms 每秒送约 30 次
/// 同键 KeyDown。若把重复也当新指令，它会不断抢占别的新按键；若反过来把所有 KeyDown
/// 都当重复，先后按下的抢占就实现不了。判据是「本键是否已在按下集合中」——
/// 同键重复不算新指令，异键一律算。
/// </para>
/// <para>
/// 时长用仿真时间累加（由调用方每帧推进），而不是墙钟：仿真步长固定 10 ms，
/// 而重绘/线程调度会抖动；用墙钟会让「按住多久」受界面卡顿影响，
/// 也会让确定性测试无法复现。
/// </para>
/// </summary>
public sealed class DriveInputState
{
    /// <summary>
    /// 物理上仍按着的键（用于把 OS 自动重复与真正的新按下区分开）。
    /// <b>它不决定指令</b>：指令只看 <see cref="_activeCommand"/>。
    /// </summary>
    private readonly HashSet<DriveCommand> _physicallyHeld = new();

    /// <summary>当前生效的唯一指令；null 表示无指令。</summary>
    private DriveCommand? _activeCommand;

    /// <summary>当前生效指令已被按住的仿真时长（秒）。</summary>
    private double _activeHeldSeconds;

    /// <summary>当前生效的唯一指令；无指令时为 null。</summary>
    public DriveCommand? ActiveCommand => _activeCommand;

    /// <summary>某个<b>指令</b>当前是否生效（不看物理按键，自动重复不影响）。</summary>
    public bool IsHeld(DriveCommand command) => _activeCommand == command;

    /// <summary>
    /// 当前是否有生效指令。语义为 0 或 1——<b>永远不会大于 1</b>
    /// （旧实现是按住键个数，会到 2，与单指令语义矛盾）。
    /// </summary>
    public int HeldCount => _activeCommand is null ? 0 : 1;

    /// <summary>
    /// 处理一次 KeyDown。
    /// <para>
    /// 返回 true 表示「指令发生了变化」（新指令被采纳），调用方据此决定是否切换手动接管。
    /// </para>
    /// </summary>
    public bool OnKeyDown(DriveCommand command)
    {
        // OS 自动重复：同键重复不算新指令。
        var isRepeat = !_physicallyHeld.Add(command);
        if (isRepeat)
        {
            return false;
        }

        // 同时按下的优先级：前进优先。已在按着前进时，新按的转向不得抢占。
        if (command != DriveCommand.Forward && _physicallyHeld.Contains(DriveCommand.Forward))
        {
            return false;
        }

        // 先后按下：新指令抢占，先前指令（含其累计时长）立即作废，不排队。
        // 同键重复已在上面 `isRepeat` 处拦掉，走到这里的 command 必然与当前生效指令不同
        // （若相同，说明它还在 _physicallyHeld 里，上面就已 return false）。
        _activeCommand = command;
        _activeHeldSeconds = 0d;
        return true;
    }

    /// <summary>
    /// 处理一次 KeyUp，返回<b>该键若正生效</b>时累计按住的时长；未生效返回 0。
    /// <para>
    /// <b>压制解除：</b>松开生效指令后，若仍有别的键物理按着（它此前被优先级压制，
    /// 从未入过队列），则按同一优先级规则重新选出指令。这不违反「无等待队列」——
    /// 那些键一直是用户按着的持续状态，不是被暂存等待的指令。
    /// </para>
    /// <para>
    /// 松开<b>非生效</b>的键不改变当前指令——被抢占的旧键松手不应影响正在执行的新指令。
    /// </para>
    /// </summary>
    public double OnKeyUp(DriveCommand command)
    {
        _physicallyHeld.Remove(command);

        if (_activeCommand != command)
        {
            return 0d;
        }

        var held = _activeHeldSeconds;
        _activeCommand = null;
        _activeHeldSeconds = 0d;

        // 压制解除：仍有按着的键就重新选一条（前进优先，其次左转，再次右转）。
        _activeCommand = _physicallyHeld.Contains(DriveCommand.Forward) ? DriveCommand.Forward
            : _physicallyHeld.Contains(DriveCommand.TurnLeft) ? DriveCommand.TurnLeft
            : _physicallyHeld.Contains(DriveCommand.TurnRight) ? DriveCommand.TurnRight
            : null;

        return held;
    }

    /// <summary>某个指令累计被按住多久；非当前生效指令返回 0。</summary>
    public double HeldSeconds(DriveCommand command)
        => _activeCommand == command ? _activeHeldSeconds : 0d;

    /// <summary>
    /// 推进生效指令的累计时长。由仿真线程按固定步长调用，
    /// 因此按住时长与机器人实际推进的时间严格一致。
    /// </summary>
    public void AdvanceHeldTime(double dt)
    {
        if (dt <= 0 || _activeCommand is null)
        {
            return;
        }

        _activeHeldSeconds += dt;
    }

    /// <summary>窗口失焦时清空，避免「按住时切走」导致按键永久卡住。</summary>
    public void Reset()
    {
        _physicallyHeld.Clear();
        _activeCommand = null;
        _activeHeldSeconds = 0d;
    }
}
