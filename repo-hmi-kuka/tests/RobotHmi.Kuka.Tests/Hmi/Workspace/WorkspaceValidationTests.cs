using System.Collections.Immutable;
using System.Text.Json;
using RobotController.UI.Hmi.Workspace;

namespace RobotController.Tests.Hmi.Workspace;

public class WorkspaceValidationTests
{
    [Fact] public void CartesianRejectsNonFiniteOrReversedBounds()
    {
        var region=WorkspaceRegion.Cartesian(1) with { Name="Cell", Pose=[double.NaN,0,0,0,0,0] };
        Assert.Contains(WorkspaceValidation.Region(region,WorkspaceTestData.Snapshot.Capabilities),e=>e.Field=="pose.X" && e.Message.Contains("mm"));
        region=region with { Pose=[0,0,0,0,0,0], X=new(2,1) };
        Assert.Contains(WorkspaceValidation.Region(region,WorkspaceTestData.Snapshot.Capabilities),e=>e.Field=="bounds.x");
    }
    [Fact] public void AxisUsesMetadataAndKeepsE3ToE6Unsupported()
    {
        var axis=new WorkspaceAxis("E1",6,"linear","mm",0,0,true);
        var region=WorkspaceRegion.AxisSpecific(1) with { Name="Axes",Axes=[axis] };
        Assert.Contains(WorkspaceValidation.Region(region,WorkspaceTestData.Snapshot.Capabilities),e=>e.Message.Contains("capability"));
        var caps=WorkspaceTestData.Snapshot.Capabilities with {Axes=WorkspaceTestData.Snapshot.Capabilities.Axes.Add(new("E1",6,"linear","mm"))};
        Assert.Empty(WorkspaceValidation.Region(region,caps));
        Assert.Empty(WorkspaceValidation.Region(region with {Axes=[axis with {Min=0,Max=10,Excluded=false}]},caps));
        Assert.NotEmpty(WorkspaceValidation.Region(region with {Axes=[axis with {Name="E3",Slot=8}]},caps));
    }
    [Theory][InlineData(0,0)][InlineData(101,0)][InlineData(1,-1)][InlineData(1,21)][InlineData(double.NaN,0)]
    public void ReteachUsesSphereAndAngleLimits(double radius,double angle)=>Assert.NotEmpty(WorkspaceValidation.Policy(new(true,radius,angle)));
    [Fact] public void ZeroAngleAndDisabledPolicyKeepIndependentStoredValues()=>Assert.Empty(WorkspaceValidation.Policy(new(false,100,0)));
    [Fact] public void MissingOrMalformedWorkspaceIsRejectedWithoutFallback()
    {
        Assert.False(WorkspaceValidation.TryParse(JsonSerializer.SerializeToElement(new{}),out _,out _));
        var node=WorkspaceTestData.Json;node["capabilities"]!["axes"]![0]!["unit"]="mm";
        Assert.False(WorkspaceValidation.TryParse(JsonSerializer.SerializeToElement(node),out _,out _));
    }
    [Fact] public void WellFormedUnknownRemainsDomainError()
    {
        var node=WorkspaceTestData.Json;node["quality"]="UNKNOWN";node["error"]="Persistence unavailable";
        Assert.True(WorkspaceValidation.TryParse(JsonSerializer.SerializeToElement(node),out var value,out _));
        Assert.Equal(WorkspaceQuality.Unknown,value!.Quality);Assert.Equal("Persistence unavailable",value.Error);
    }
    [Fact] public void ReteachExternalAxesRespectConfirmedStationUnitsAndRejectMismatch()
    {
        var node=WorkspaceTestData.Json;
        var axes=node["capabilities"]!["axes"]!.AsArray();
        axes.Add(System.Text.Json.Nodes.JsonNode.Parse("""{"name":"E1","slot":6,"type":"rotary","unit":"deg"}"""));
        node["capabilities"]!["reteach_external_supported"]=true;
        node["reteach"]!["external_axes"]=System.Text.Json.Nodes.JsonNode.Parse("""[{"name":"E1","slot":6,"type":"rotary","unit":"deg","limit":12.5}]""");
        Assert.True(WorkspaceValidation.TryParse(JsonSerializer.SerializeToElement(node),out var snap,out var err),err);
        Assert.Single(snap!.Reteach.NormalizedExternalAxes);
        Assert.Equal("deg",snap.Reteach.NormalizedExternalAxes[0].Unit);
        Assert.Equal(12.5,snap.Reteach.NormalizedExternalAxes[0].Limit);

        // Wrong unit (mm on rotary D500) or out-of-range (>100) must be rejected.
        var badUnit=node.DeepClone();
        badUnit["reteach"]!["external_axes"]![0]!["unit"]="mm";
        Assert.False(WorkspaceValidation.TryParse(JsonSerializer.SerializeToElement(badUnit),out _,out _));
        var badRange=node.DeepClone();
        badRange["reteach"]!["external_axes"]![0]!["limit"]=101.0;
        Assert.False(WorkspaceValidation.TryParse(JsonSerializer.SerializeToElement(badRange),out _,out _));
    }
}
