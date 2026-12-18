using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldRecipeTests
{
    private static WeldRecipeRecord ValidJob1() => new(
        JobId: 1, RecipeId: "RCP-MAG-01", Name: "Steel 1.0", Revision: 1, SynergicProgram: 17,
        TravelSpeedMmPerS: 20, CurrentA: 180, VoltageV: 22, WireSpeedMPerMin: 8,
        PreFlowS: 0.3, ArcTimeoutS: 0.5, CraterFillS: 0.5, PostFlowS: 0.5, BurnBackS: 0.05);

    [Fact]
    public void ValidRecipeConvertsSecondsToCheckedMillisecondsAndPreservesDistinctIds()
    {
        var r = ValidJob1();
        Assert.True(WeldRecipeValidation.TryValidate(r, out var timingsMs, out var error));
        Assert.Null(error);
        Assert.NotEqual(r.JobId, r.SynergicProgram);
        Assert.Equal(300u, timingsMs.PreFlowMs);
        Assert.Equal(500u, timingsMs.ArcTimeoutMs);
        Assert.Equal(500u, timingsMs.CraterFillMs);
        Assert.Equal(500u, timingsMs.PostFlowMs);
        Assert.Equal(50u, timingsMs.BurnBackMs);
    }

    [Theory]
    [InlineData(double.NaN, 180, 22, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(double.PositiveInfinity, 180, 22, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(0.05, 180, 22, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(101, 180, 22, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 0, 22, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 401, 22, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 0.5, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 41, 8, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 22, 0.05, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 22, 31, 0.3, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 22, 8, -0.1, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 22, 8, 10.1, 0.5, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 22, 8, 0.3, 0.005, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 22, 8, 0.3, 10.1, 0.5, 0.5, 0.05)]
    [InlineData(20, 180, 22, 8, 0.3, 0.5, -0.01, 0.5, 0.05)]
    [InlineData(20, 180, 22, 8, 0.3, 0.5, 0.5, 10.01, 0.05)]
    [InlineData(20, 180, 22, 8, 0.3, 0.5, 0.5, 0.5, -0.01)]
    public void OutOfRangeOrNonFiniteValuesAreRejectedWithoutClamping(
        double speed, double current, double voltage, double wire,
        double preFlow, double arcTimeout, double craterFill, double postFlow, double burnBack)
    {
        var invalid = ValidJob1() with
        {
            TravelSpeedMmPerS = speed, CurrentA = current, VoltageV = voltage, WireSpeedMPerMin = wire,
            PreFlowS = preFlow, ArcTimeoutS = arcTimeout, CraterFillS = craterFill, PostFlowS = postFlow, BurnBackS = burnBack
        };
        Assert.False(WeldRecipeValidation.TryValidate(invalid, out _, out var error));
        Assert.False(string.IsNullOrWhiteSpace(error));
    }

    [Fact]
    public void InvalidCatalogIdentitiesAreRejected()
    {
        Assert.False(WeldRecipeValidation.TryValidate(ValidJob1() with { JobId = 0 }, out _, out _));
        Assert.False(WeldRecipeValidation.TryValidate(ValidJob1() with { RecipeId = " " }, out _, out _));
        Assert.False(WeldRecipeValidation.TryValidate(ValidJob1() with { SynergicProgram = 0 }, out _, out _));
    }

    [Fact]
    public void SpeedConsistencyUsesStrictOneMicrometerPerSecondTolerance()
    {
        Assert.True(WeldRecipeValidation.IsSpeedConsistent(20.0, 20.0 + 0.5e-6));
        Assert.False(WeldRecipeValidation.IsSpeedConsistent(20.0, 20.0 + 2e-6));
        Assert.False(WeldRecipeValidation.IsSpeedConsistent(15.0, 20.0));
        Assert.False(WeldRecipeValidation.IsSpeedConsistent(double.NaN, 20.0));
    }

    [Fact]
    public void SeededCatalogSeparatesJobIdRecipeIdAndSynergicProgram()
    {
        var adapter = new FeatureSimWeldAdapter();
        var job1 = adapter.GetRecipe(1);
        var job2 = adapter.GetRecipe(2);
        Assert.Equal("RCP-MAG-01", job1.RecipeId);
        Assert.Equal(17, job1.SynergicProgram);
        Assert.Equal(20, job1.TravelSpeedMmPerS);
        Assert.Equal("RCP-MAG-02", job2.RecipeId);
        Assert.Equal(23, job2.SynergicProgram);
        Assert.Equal(15, job2.TravelSpeedMmPerS);
    }

    [Fact]
    public void RecipeSaveIncrementsRevisionOnlyOnCorrelatedAckAndBlocksWhenSelectedOrOperator()
    {
        long now = 1000;
        var adapter = new FeatureSimWeldAdapter(() => now);
        Assert.True(adapter.OpenRecipe(1));
        Assert.True(adapter.UpdateRecipeDraft(adapter.RecipeDraft! with { PreFlowS = 0.4, CurrentA = 190 }));
        Assert.True(adapter.SaveRecipe());
        Assert.NotNull(adapter.Pending);
        var reqId = adapter.Pending!.Id;

        // Pending leaves confirmed revision at 1 and locks Cancel/edits
        Assert.Equal(1, adapter.GetRecipe(1).Revision);
        Assert.False(adapter.CancelRecipe());
        Assert.False(adapter.UpdateRecipeDraft(adapter.RecipeDraft! with { CurrentA = 200 }));

        // REJECT keeps confirmed at r1 and keeps draft editable
        Assert.True(adapter.Reply(reqId, "REJECT"));
        Assert.Null(adapter.Pending);
        Assert.Equal(1, adapter.GetRecipe(1).Revision);
        Assert.NotNull(adapter.RecipeDraft);
        Assert.Equal(190, adapter.RecipeDraft!.CurrentA);

        // Save again and ACK -> increments to r2 and closes draft
        Assert.True(adapter.SaveRecipe());
        var ackId = adapter.Pending!.Id;
        Assert.True(adapter.Reply(ackId, "ACK"));
        Assert.Null(adapter.RecipeDraft);
        Assert.Equal(2, adapter.GetRecipe(1).Revision);
        Assert.Equal(190, adapter.GetRecipe(1).CurrentA);
        Assert.Equal(400u, adapter.LastValidatedTimingsMs!.PreFlowMs);

        // Complete seam + Save + Select -> Selected snapshot blocks recipe editing
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.OpenInline(WeldInlineKind.End));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.SaveProgram());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.True(adapter.Select());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.NotNull(adapter.Loaded);
        Assert.False(adapter.OpenRecipe(1));

        // Deselect unlocks in Expert/T1, but Operator/AUT locks recipe editing
        Assert.True(adapter.Deselect());
        adapter.UpdateContext(adapter.Context with { Role = "Operator", Mode = "AUT" });
        Assert.False(adapter.OpenRecipe(1));
    }

    [Fact]
    public void RecipeSaveTimeoutEntersStickyUnknownAndIgnoresLateAck()
    {
        long now = 1000;
        var adapter = new FeatureSimWeldAdapter(() => now, requestTimeoutMs: 5000);
        Assert.True(adapter.OpenRecipe(1));
        Assert.True(adapter.UpdateRecipeDraft(adapter.RecipeDraft! with { VoltageV = 24 }));
        Assert.True(adapter.SaveRecipe());
        var staleId = adapter.Pending!.Id;

        now = 6001;
        Assert.True(adapter.CheckTimeout());
        Assert.True(adapter.UnknownState);
        Assert.Equal(WeldProgramState.Unknown, adapter.Program);
        Assert.Equal(WeldProcessPhase.Unknown, adapter.Phase);
        Assert.Equal(1, adapter.GetRecipe(1).Revision);

        // Late ACK after timeout is ignored
        Assert.False(adapter.Reply(staleId, "ACK"));
        Assert.Equal(1, adapter.GetRecipe(1).Revision);
        Assert.True(adapter.UnknownState);
    }

    [Fact]
    public void InlineParametersInspectionPreservesStagedJobIdOnBack()
    {
        var adapter = new FeatureSimWeldAdapter();
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.PickJob(2));
        Assert.True(adapter.OpenRecipeInspection());
        Assert.Equal(2, adapter.RecipeInspectionJobId);
        Assert.True(adapter.CloseRecipeInspection());
        Assert.Null(adapter.RecipeInspectionJobId);
        Assert.NotNull(adapter.Inline);
        Assert.Equal(2, adapter.Inline!.JobId);
    }
}
