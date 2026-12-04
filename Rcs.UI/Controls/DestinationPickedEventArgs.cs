using Rcs.Core.Grid;

namespace Rcs.UI.Controls;

/// <summary>
/// 用户在地图上单击选定了某一格时携带的数据。
/// <para>
/// 同时携带屏幕坐标与格子坐标是有意为之：
/// 格子坐标用于业务逻辑（寻路、合法性检查），
/// 屏幕坐标留给 UI 画点击反馈（例如在点击处闪一个小圈），
/// 这样上层不必为了画反馈再去反算一次。
/// </para>
/// </summary>
public sealed class DestinationPickedEventArgs : EventArgs
{
    public DestinationPickedEventArgs(GridPoint cell, Point screen)
    {
        Cell = cell;
        Screen = screen;
    }

    /// <summary>被点击的格子；可能在地图外或障碍上，由上层判断。</summary>
    public GridPoint Cell { get; }

    /// <summary>点击处的屏幕像素坐标。</summary>
    public Point Screen { get; }
}
