namespace Rcs.Contracts.Enums;

/// <summary>
/// 仓储业务任务类型
/// </summary>
public enum TaskType
{
    /// <summary>空车移动/漫游</summary>
    Move = 0,

    /// <summary>货架搬运/取货</summary>
    ShelfPick = 1,

    /// <summary>送往工位/投递</summary>
    ShelfDelivery = 2,

    /// <summary>空闲回库/靠壁停靠</summary>
    ReturnParking = 3
}
