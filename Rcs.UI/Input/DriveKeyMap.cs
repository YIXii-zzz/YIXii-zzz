using Rcs.Core.Input;

namespace Rcs.UI.Input;

/// <summary>
/// 把 WinForms 的 Keys 映射成驾驶指令，并统一处理方向键与 WASD 两套按键。
/// 单独成类是为了让「哪个键对应哪个指令」可被断言，不必启动窗口。
/// </summary>
public static class DriveKeyMap
{
    /// <summary>方向键与 WASD 都映射到同一组指令。</summary>
    public static bool TryMap(Keys key, out DriveCommand command)
    {
        switch (key)
        {
            case Keys.Up:
            case Keys.W:
                command = DriveCommand.Forward;
                return true;

            case Keys.Left:
            case Keys.A:
                command = DriveCommand.TurnLeft;
                return true;

            case Keys.Right:
            case Keys.D:
                command = DriveCommand.TurnRight;
                return true;

            default:
                command = default;
                return false;
        }
    }

    /// <summary>需要被当作输入键的方向键集合，否则 Control 会把它们当成焦点导航而收不到 KeyDown。</summary>
    public static bool IsDriveKey(Keys key) => TryMap(key, out _);
}
