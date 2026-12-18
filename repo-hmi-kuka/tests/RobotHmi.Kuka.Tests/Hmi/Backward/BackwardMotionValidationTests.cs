using RobotController.UI.Hmi.Backward;

namespace RobotController.Tests.Hmi.Backward;

public class BackwardMotionValidationTests
{
    [Theory]
    [InlineData("0", 0)]
    [InlineData("1", 1)]
    [InlineData("20", 20)]
    [InlineData("30", 30)]
    [InlineData("60", 60)]
    [InlineData(" 45 ", 45)]
    public void ValidMovementsRangeZeroToSixtyAcceptedWithoutClamping(string raw, int expected)
    {
        var errs = BackwardMotionValidation.ValidateDraft(true, raw, false, out var parsed);
        Assert.Empty(errs);
        Assert.Equal(expected, parsed);
    }

    [Theory]
    [InlineData("")]
    [InlineData("   ")]
    [InlineData("-1")]
    [InlineData("61")]
    [InlineData("75")]
    [InlineData("30.5")]
    [InlineData("abc")]
    [InlineData("20px")]
    public void InvalidOrOutOfBoundsMovementsRejectedWithoutClamping(string raw)
    {
        var errs = BackwardMotionValidation.ValidateDraft(true, raw, true, out _);
        Assert.Single(errs);
        Assert.Equal("movements", errs[0].Field);
        Assert.Contains("0..60", errs[0].Message);
    }

    [Fact]
    public void KrcXmlPreviewDistinguishesDefault30FalseFromFig620Example20True()
    {
        Assert.Equal(
            "<BACKWARD_STEP ENABLE=\"true\" MOVEMENTS=\"30\" BACKWARD_WARNING=\"false\"/>",
            BackwardMotionValidation.FormatKrcXmlPreview(true, 30, false));
        Assert.Equal(
            "<BACKWARD_STEP ENABLE=\"true\" MOVEMENTS=\"20\" BACKWARD_WARNING=\"true\"/>",
            BackwardMotionValidation.FormatKrcXmlPreview(true, 20, true));
    }

    [Fact]
    public void RestoreDefaultsAndFig620PresetStayLocalZeroIpcDraftsAndOutOfRange75LocksSaveWithoutClamp()
    {
        using var f = new BackwardMotionFixture();
        Assert.Equal("30", f.Vm.MovementsInput);

        // Out-of-range 75 -> red-frame error, raw text preserved ("75"), Save locked
        f.Vm.MovementsInput = "75";
        Assert.True(f.Vm.IsEditing);
        Assert.True(f.Vm.HasMovementsError);
        Assert.False(f.Vm.CanSaveConfig);
        Assert.Equal("75", f.Vm.MovementsInput);
        Assert.Empty(f.Requests);

        // Apply Fig. 6-20 preset -> valid local draft (TRUE / 20 / TRUE), 0 IPC
        f.Vm.ApplyFig620PresetCommand.Execute(null);
        Assert.True(f.Vm.IsEditing);
        Assert.False(f.Vm.HasMovementsError);
        Assert.Equal("20", f.Vm.MovementsInput);
        Assert.True(f.Vm.BackwardWarningInput);
        Assert.True(f.Vm.CanSaveConfig);
        Assert.Empty(f.Requests);

        // Restore Defaults -> local draft (TRUE / 30 / FALSE), 0 IPC
        f.Vm.CancelDraftCommand.Execute(null);
        f.Vm.ApplyFig620PresetCommand.Execute(null);
        f.Vm.RestoreDefaultsCommand.Execute(null);
        Assert.Equal("30", f.Vm.MovementsInput);
        Assert.False(f.Vm.BackwardWarningInput);
        Assert.Empty(f.Requests);
    }
}
