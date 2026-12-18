using RobotController.UI.Hmi.Logbook;

namespace RobotController.Tests.Hmi.Logbook;

public class LogbookV2ValidationTests
{
    [Theory]
    [InlineData("a.txt", true)]
    [InlineData("abcd.txt", true)]
    [InlineData("abcde.txt", true)]
    [InlineData("valid_export_file.txt", true)]
    [InlineData("valid_export_file.TXT", true)]
    [InlineData("valid_export_file.Txt", true)]
    [InlineData("valid_export_file.csv", false)]
    [InlineData("valid_export_file", false)]
    [InlineData("../traversal.txt", false)]
    [InlineData("path/file.txt", false)]
    [InlineData("path\\file.txt", false)]
    [InlineData("file:name.txt", false)]
    [InlineData("file<name.txt", false)]
    [InlineData("file>name.txt", false)]
    [InlineData("file\"name.txt", false)]
    [InlineData("file|name.txt", false)]
    [InlineData("file?name.txt", false)]
    [InlineData("file*name.txt", false)]
    [InlineData("x..y.txt", false)]
    public void ValidateExportFilename(string filename, bool expected)
    {
        var result = LogbookV2Validation.ValidateExportFilename(filename);
        Assert.Equal(expected, result.Ok);
        if (!expected) Assert.False(string.IsNullOrEmpty(result.Error));
    }

    [Fact]
    public void ValidateExportFilename_ControlCharsRejected()
    {
        Assert.False(LogbookV2Validation.ValidateExportFilename("file\tname.txt").Ok);
        Assert.False(LogbookV2Validation.ValidateExportFilename("file\0name.txt").Ok);
        Assert.False(LogbookV2Validation.ValidateExportFilename("file\nname.txt").Ok);
    }

    [Fact]
    public void ValidateExportFilename_LengthBoundaries()
    {
        // 4 chars: too short
        Assert.False(LogbookV2Validation.ValidateExportFilename("b.tx").Ok);
        // 5 chars: exactly minimum
        var exactly5 = "a.txt";
        Assert.True(LogbookV2Validation.ValidateExportFilename(exactly5).Ok);
        var exactly128 = new string('a', 124) + ".txt";
        Assert.True(LogbookV2Validation.ValidateExportFilename(exactly128).Ok);
        var tooLong = new string('a', 125) + ".txt";
        Assert.False(LogbookV2Validation.ValidateExportFilename(tooLong).Ok);
    }

    [Theory]
    [InlineData(10, true)]
    [InlineData(10000, true)]
    [InlineData(500, true)]
    [InlineData(9, false)]
    [InlineData(10001, false)]
    [InlineData(0, false)]
    [InlineData(-1, false)]
    public void ValidateMaxEntries(int value, bool expected)
    {
        var result = LogbookV2Validation.ValidateMaxEntries(value);
        Assert.Equal(expected, result.Ok);
        if (!expected) Assert.False(string.IsNullOrEmpty(result.Error));
    }
}
