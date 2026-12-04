using Rcs.Core.Grid;
using Rcs.Core.Persistence;
using Rcs.Core.Robots;
using Xunit;

namespace Rcs.Tests.Unit;

public sealed class MapPersistenceTests
{
    [Fact]
    public void FromAndToGrid_RoundTrip_PreservesAllData()
    {
        var grid = new GridDefinition(20, 15, 0.6);
        var map = new GridObstacleMap(20, 15);
        map.SetBlocked(new GridPoint(3, 4));
        map.SetBlocked(new GridPoint(10, 12));

        var doc = MapDocument.From("测试场地", grid, map);

        Assert.Equal("测试场地", doc.Name);
        Assert.Equal(MapDocument.CurrentFormatVersion, doc.FormatVersion);
        Assert.Equal(20, doc.Columns);
        Assert.Equal(15, doc.Rows);
        Assert.Equal(0.6, doc.CellMeters);
        Assert.Equal(2, doc.Obstacles.Count);

        var restoredGrid = doc.ToGrid();
        Assert.Equal(20, restoredGrid.Columns);
        Assert.Equal(15, restoredGrid.Rows);
        Assert.Equal(0.6, restoredGrid.CellMeters);

        var restoredMap = doc.ToObstacleMap();
        Assert.True(restoredMap.IsBlocked(new GridPoint(3, 4)));
        Assert.True(restoredMap.IsBlocked(new GridPoint(10, 12)));
        Assert.False(restoredMap.IsBlocked(new GridPoint(0, 0)));
        Assert.Equal(2, restoredMap.BlockedCount);
    }

    [Fact]
    public void SaveAndLoad_File_Succeeds()
    {
        var tempFile = Path.Combine(Path.GetTempPath(), $"rcs_test_{Guid.NewGuid():N}.rcsmap");
        try
        {
            var grid = new GridDefinition(10, 10, 0.55);
            var map = new GridObstacleMap(10, 10);
            map.SetBlocked(new GridPoint(1, 1));
            map.SetBlocked(new GridPoint(2, 2));

            var doc = MapDocument.From("文件保存测试", grid, map);
            MapFile.Save(tempFile, doc);

            Assert.True(File.Exists(tempFile));

            var loaded = MapFile.Load(tempFile);
            Assert.Equal("文件保存测试", loaded.Name);
            Assert.Equal(10, loaded.Columns);
            Assert.Equal(10, loaded.Rows);
            Assert.Equal(0.55, loaded.CellMeters);
            Assert.Equal(2, loaded.Obstacles.Count);
        }
        finally
        {
            if (File.Exists(tempFile))
            {
                File.Delete(tempFile);
            }
        }
    }

    [Fact]
    public void ExportDefaultSampleMaps_ToWorkspace()
    {
        var mapsDir = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "../../../../../maps"));
        Directory.CreateDirectory(mapsDir);

        // 1. 默认演示地图 (30x30, 0.55m)
        var demoGrid = GridDefinition.Default;
        var demoMap = GridObstacleMap.CreateDemo(demoGrid);
        var demoDoc = MapDocument.From("默认演示地图", demoGrid, demoMap);
        MapFile.Save(Path.Combine(mapsDir, "default-demo.json"), demoDoc);
        MapFile.Save(Path.Combine(mapsDir, "default-demo.rcsmap"), demoDoc);

        // 2. 紧凑型双排货架仓 (16x16, 0.60m)
        var smallGrid = new GridDefinition(16, 16, 0.60);
        var smallMap = new GridObstacleMap(16, 16);
        smallMap.FillRect(3, 3, 5, 12);
        smallMap.FillRect(10, 3, 12, 12);
        var smallDoc = MapDocument.From("小型标准货架仓", smallGrid, smallMap);
        MapFile.Save(Path.Combine(mapsDir, "small-warehouse.json"), smallDoc);

        // 3. 窄巷与十字路口测试图 (20x20, 0.70m)
        var crossGrid = new GridDefinition(20, 20, 0.70);
        var crossMap = new GridObstacleMap(20, 20);
        crossMap.FillRect(2, 2, 8, 8);
        crossMap.FillRect(11, 2, 17, 8);
        crossMap.FillRect(2, 11, 8, 17);
        crossMap.FillRect(11, 11, 17, 17);
        var crossDoc = MapDocument.From("十字枢纽与双十字通道", crossGrid, crossMap);
        MapFile.Save(Path.Combine(mapsDir, "cross-junction.json"), crossDoc);

        // 4. 空旷无障碍广场测试图 (12x12, 0.55m)
        var openGrid = new GridDefinition(12, 12, 0.55);
        var openMap = new GridObstacleMap(12, 12);
        var openDoc = MapDocument.From("空旷调度测试广场", openGrid, openMap);
        MapFile.Save(Path.Combine(mapsDir, "open-plaza.json"), openDoc);
    }

    [Theory]
    [InlineData(0, 10, 0.55, "列数与行数都必须为正")]
    [InlineData(10, 0, 0.55, "列数与行数都必须为正")]
    [InlineData(-5, 10, 0.55, "列数与行数都必须为正")]
    [InlineData(600, 10, 0.55, "单边上限")]
    [InlineData(10, 10, 0.1, "格距过小")]
    [InlineData(10, 10, 15.0, "格距过大")]
    [InlineData(10, 10, double.NaN, "有效数字")]
    public void Validate_IllegalGridParameters_ThrowsMapLoadException(int cols, int rows, double cellMeters, string expectedMessagePart)
    {
        var doc = new MapDocument
        {
            Columns = cols,
            Rows = rows,
            CellMeters = cellMeters,
            Name = "非法图",
        };

        var ex = Assert.Throws<MapLoadException>(() => MapFile.Validate(doc));
        Assert.Contains(expectedMessagePart, ex.Message);
    }

    [Fact]
    public void Validate_UnsupportedVersion_ThrowsMapLoadException()
    {
        var doc = new MapDocument
        {
            FormatVersion = 999,
            Columns = 10,
            Rows = 10,
            CellMeters = 0.55,
        };

        var ex = Assert.Throws<MapLoadException>(() => MapFile.Validate(doc));
        Assert.Contains("不支持的地图格式版本", ex.Message);
    }

    [Fact]
    public void Validate_ObstacleOutOfBounds_ThrowsMapLoadException()
    {
        var doc = new MapDocument
        {
            Columns = 10,
            Rows = 10,
            CellMeters = 0.55,
            Obstacles = new List<MapCell> { new() { Column = 10, Row = 5 } },
        };

        var ex = Assert.Throws<MapLoadException>(() => MapFile.Validate(doc));
        Assert.Contains("超出地图范围", ex.Message);
    }

    [Fact]
    public void Validate_DuplicateObstacle_ThrowsMapLoadException()
    {
        var doc = new MapDocument
        {
            Columns = 10,
            Rows = 10,
            CellMeters = 0.55,
            Obstacles = new List<MapCell>
            {
                new() { Column = 2, Row = 2 },
                new() { Column = 2, Row = 2 },
            },
        };

        var ex = Assert.Throws<MapLoadException>(() => MapFile.Validate(doc));
        Assert.Contains("重复出现", ex.Message);
    }

    [Fact]
    public void Load_NonExistentFile_ThrowsMapLoadException()
    {
        var ex = Assert.Throws<MapLoadException>(() => MapFile.Load(@"C:\non_existent_folder_xyz\test.rcsmap"));
        Assert.Contains("不存在", ex.Message);
    }

    [Fact]
    public void Load_CorruptedJson_ThrowsMapLoadException()
    {
        var tempFile = Path.Combine(Path.GetTempPath(), $"rcs_corrupt_{Guid.NewGuid():N}.rcsmap");
        try
        {
            File.WriteAllText(tempFile, "{ broken json content");
            var ex = Assert.Throws<MapLoadException>(() => MapFile.Load(tempFile));
            Assert.Contains("不是合法的 JSON", ex.Message);
        }
        finally
        {
            if (File.Exists(tempFile))
            {
                File.Delete(tempFile);
            }
        }
    }
}
