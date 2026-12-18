using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Workspace;
namespace RobotController.Tests.Hmi.Workspace;
public class WorkspaceTransactionTests
{
    [Fact] public void OperatorIsReadOnlyAndShowsReason(){using var f=new WorkspaceFixture("Operator");Assert.False(f.Vm.CanEdit);Assert.Contains("Expert",f.Vm.DisabledReason);f.Vm.BeginEdit();Assert.False(f.Vm.IsEditing);}
    [Fact] public void OpenAndTabAndRegionChangesSendNothing(){using var f=new WorkspaceFixture();f.Vm.OpenPage();f.Vm.SelectedVariant=WorkspaceVariant.Signals;f.Vm.SelectedRegion=8;f.Vm.Refresh();Assert.Empty(f.Requests);}
    [Fact] public async Task ReadbackBeforeAckCompletesOnlyAfterAck(){using var f=new WorkspaceFixture();f.EditCartesian();await f.Vm.SaveGeometryAsync();Assert.Equal(WorkspaceEditState.Complete,f.Vm.State);Assert.Single(f.Requests.Where(r=>r.GetProperty("op").GetString()=="WORKSPACE_SAVE_GEOMETRY"));Assert.Single(f.Vm.Confirmed!.Geometry.Cartesian);}
    [Fact] public async Task AckWithoutNewerReadbackIsAcceptedButNotComplete(){using var f=new WorkspaceFixture();f.ApplyReadback=false;f.EditCartesian();await f.Vm.SaveGeometryAsync();Assert.Equal(WorkspaceEditState.Accepted,f.Vm.State);Assert.False(f.Vm.CanCancel);}
    [Fact] public async Task TimeoutBecomesUnknownAndDoesNotReplay(){using var f=new WorkspaceFixture();f.Pending=new();f.EditCartesian();var save=f.Vm.SaveGeometryAsync();f.Clock=6000;f.Vm.Tick();Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);Assert.True(f.Vm.NeedsReadback);await f.Vm.SaveGeometryAsync();Assert.Single(f.Requests);f.Pending.SetResult(f.Acceptance(f.Requests[0]));await save;Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);}
    [Fact] public async Task CancelDiscardsOnlyUnsentDraft(){using var f=new WorkspaceFixture();f.EditCartesian();f.Vm.Cancel();Assert.False(f.Vm.IsEditing);Assert.Empty(f.Vm.Confirmed!.Geometry.Cartesian);f.EditCartesian();f.Pending=new();var task=f.Vm.SaveGeometryAsync();f.Vm.Cancel();Assert.True(f.Vm.IsEditing);f.Pending.SetResult(null);await task;Assert.True(f.Vm.NeedsReadback);f.Vm.Cancel();Assert.True(f.Vm.IsEditing);}
    [Fact] public async Task DirectSaveStillChecksRuntimeGuards(){using var f=new WorkspaceFixture();f.EditCartesian();f.Facts["virtual_enable"]=true;f.Publish();await f.Vm.SaveGeometryAsync();Assert.Empty(f.Requests);}
    [Fact] public void IndependentRevisionUpdatesPreserveDraft(){using var f=new WorkspaceFixture();f.EditCartesian();f.Facts["workspace"]!["signals_revision"]=new string('F',64);f.Publish();Assert.Equal("Cell",f.Vm.Name);Assert.True(f.Vm.CanSaveGeometry);Assert.Equal(new string('F',64),f.Vm.Confirmed!.SignalsRevision);}
    [Fact] public void OwnDomainRevisionChangeLocksDraft(){using var f=new WorkspaceFixture();f.EditCartesian();f.Facts["workspace"]!["geometry_revision"]=new string('F',64);f.Publish();Assert.True(f.Vm.NeedsReadback);Assert.Equal("Cell",f.Vm.Name);Assert.False(f.Vm.CanSaveGeometry);}
    [Fact] public async Task FreshDefinitiveRejectionRemainsEditable(){using var f=new WorkspaceFixture();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();f.Pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=false,accepted=false,hmi_meta=f.Meta(),error="disk refused"})});await save;Assert.Equal(WorkspaceEditState.Rejected,f.Vm.State);Assert.True(f.Vm.CanValidate);Assert.False(f.Vm.NeedsReadback);}
    [Fact] public async Task DisconnectAndLateAckCannotComplete(){using var f=new WorkspaceFixture();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();f.Session.Disconnect();Assert.True(f.Vm.NeedsReadback);f.Pending.SetResult(f.Acceptance(f.Requests[0]));await save;Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);}
    [Fact] public void AxisPresentationDoesNotInventCapabilities(){using var f=new WorkspaceFixture();f.Vm.SelectedVariant=WorkspaceVariant.AxisSpecific;f.Vm.BeginEdit();Assert.Equal(12,f.Vm.Axes.Count);Assert.All(f.Vm.Axes.Where(a=>a.Name.StartsWith("E")),a=>{Assert.False(a.Supported);Assert.NotEmpty(a.Reason);});}
    [Fact] public void VariantAndRegionChangesKeepDraftIdentity(){using var f=new WorkspaceFixture();f.EditCartesian();f.Vm.SelectedVariant=WorkspaceVariant.AxisSpecific;f.Vm.SelectedRegion=2;f.Vm.SelectedVariant=WorkspaceVariant.Cartesian;f.Vm.SelectedRegion=1;Assert.Equal("Cell",f.Vm.Name);Assert.Single(f.Vm.DraftGeometry!.Cartesian);}
    [Fact] public async Task MalformedSyncInvalidatesButDomainUnknownDoesNot(){using var f=new WorkspaceFixture();f.Facts["workspace"]!["quality"]="UNKNOWN";f.Facts["workspace"]!["error"]="disk error";await f.Session.Runtime.SyncAsync();Assert.True(f.Session.Runtime.Fresh);Assert.False(f.Vm.CanEdit);f.Facts["workspace"]=null;await f.Session.Runtime.SyncAsync();Assert.False(f.Session.Runtime.Fresh);}
    [Fact] public async Task AxisFieldsCannotBypassPendingMutationGuard(){using var f=new WorkspaceFixture();f.Vm.SelectedVariant=WorkspaceVariant.AxisSpecific;f.Vm.BeginEdit();f.Vm.Name="Axes";var axis=f.Vm.Axes[0];axis.Min="-1";axis.Max="1";f.Vm.Validate();f.Pending=new();var save=f.Vm.SaveGeometryAsync();axis.Min="-99";Assert.Equal("-1",axis.Min);f.Pending.SetResult(null);await save;}
    [Fact] public void ReleasedStartTokenIsNotHeldStart(){using var f=new WorkspaceFixture();f.Facts["start_hold_token"]="old-release-token";f.Publish();Assert.True(f.Vm.CanEdit,f.Vm.DisabledReason);}
    [Theory][InlineData("start_held",true)][InlineData("worker_active",true)][InlineData("jog_moving",true)][InlineData("sim_mode","AUT")][InlineData("execution_state","PAUSED")]
    public void RuntimeGuardChangesLockEditing(string field,object value){using var f=new WorkspaceFixture();f.EditCartesian();f.Facts[field]=JsonSerializer.SerializeToNode(value);f.Publish();Assert.False(f.Vm.CanSaveGeometry);Assert.False(f.Vm.CanValidate);Assert.NotEmpty(f.Vm.DisabledReason);}
    [Theory][InlineData("generation")][InlineData("session")][InlineData("context")][InlineData("source")]
    public void SourceIdentityChangesInvalidateUnsentDraft(string kind)
    {
        using var f=new WorkspaceFixture();f.EditCartesian();
        if(kind=="generation")f.Session.State.BeginConnection();
        else if(kind=="source")f.Session.State.Invalidate("hmi");
        else {var meta=f.Meta() with {SourceSession=kind=="session"?"NEW":"SIM",ContextRevision=kind=="context"?2:1};if(kind=="session")f.Session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new{}),true);f.Facts["hmi_meta"]=JsonSerializer.SerializeToNode(meta);f.Session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(f.Facts));}
        Assert.True(f.Vm.NeedsReadback);Assert.Equal("Cell",f.Vm.Name);Assert.Empty(f.Vm.Confirmed!.Geometry.Cartesian);
    }
    [Fact] public async Task ExplicitReadbackDoesNotRearmUntilDeliberateDiscard()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();f.Session.State.Invalidate("hmi");await f.Vm.ReadbackAsync();Assert.True(f.Vm.NeedsReadback);Assert.False(f.Vm.CanSaveGeometry);Assert.True(f.Vm.CanDiscard);f.Vm.Discard();Assert.False(f.Vm.NeedsReadback);Assert.True(f.Vm.CanEdit);Assert.False(f.Vm.CanSaveGeometry);
    }
    [Fact] public async Task PolicySavesItsDomainOnlyWithImmutableValues()
    {
        using var f=new WorkspaceFixture();f.Vm.SelectedVariant=WorkspaceVariant.Reteach;f.Vm.BeginEdit();f.Vm.PolicyEnabled=true;f.Vm.RadiusMm="100";f.Vm.AngleDeg="0";f.Vm.Validate();Assert.True(f.Vm.CanSavePolicy);await f.Vm.SavePolicyAsync();Assert.Equal(WorkspaceEditState.Complete,f.Vm.State);var request=f.Requests[0];Assert.Equal("RETEACH_POLICY_SAVE",request.GetProperty("op").GetString());Assert.False(request.TryGetProperty("geometry",out _));Assert.Equal(new string('D',64),request.GetProperty("expected_revision").GetString());Assert.Equal(new string('B',64),f.Vm.Confirmed!.GeometryRevision);
    }
    [Fact] public async Task SignalsSaveExplicitUnassignedWithoutInferringOutput()
    {
        using var f=new WorkspaceFixture();f.Vm.SelectedVariant=WorkspaceVariant.Signals;f.Vm.BeginEdit();f.Vm.Validate();await f.Vm.SaveSignalsAsync();Assert.Equal(WorkspaceEditState.Complete,f.Vm.State);var identity=f.Requests[0].GetProperty("signals").GetProperty("bindings")[0].GetProperty("identity");Assert.Equal("UNASSIGNED",identity.GetProperty("kind").GetString());Assert.False(identity.TryGetProperty("id",out _));
    }
    [Fact] public async Task StaleContextRefusalIsUnknownEvenWithFreshTelemetry()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();f.Pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=false,accepted=false,hmi_meta=f.Meta(),error="Workspace session/context/catalog/domain revision changed; explicit readback required"})});await save;Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);Assert.True(f.Vm.NeedsReadback);
    }
    [Fact] public async Task DisposeIgnoresLateCallbacks()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();f.Vm.Dispose();var state=f.Vm.State;f.Pending.SetResult(f.Acceptance(f.Requests[0]));await save;Assert.Equal(state,f.Vm.State);Assert.Empty(f.Vm.Confirmed!.Geometry.Cartesian);
    }
    [Fact] public async Task PendingNavigationRetainsOwnerAndUnsentNavigationPrompts()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();Assert.False(f.Vm.RequestLeave());Assert.True(f.Vm.LeavePrompt);f.Vm.Keep();Assert.False(f.Vm.LeavePrompt);Assert.True(f.Vm.IsEditing);f.Pending=new();var save=f.Vm.SaveGeometryAsync();Assert.True(f.Vm.RequestLeave());Assert.True(f.Vm.PresentationHidden);Assert.True(f.Vm.BlocksStart);f.Vm.OpenPage();Assert.False(f.Vm.PresentationHidden);f.Pending.SetResult(f.Acceptance(f.Requests[0]));await save;Assert.Equal(WorkspaceEditState.Complete,f.Vm.State);Assert.False(f.Vm.BlocksStart);
    }
    [Fact] public async Task AcceptedCanRequestExplicitReadbackWithoutAnotherMutation()
    {
        using var f=new WorkspaceFixture();f.ApplyReadback=false;f.EditCartesian();await f.Vm.SaveGeometryAsync();Assert.Equal(WorkspaceEditState.Accepted,f.Vm.State);Assert.True(f.Vm.CanReadback);f.ApplyReadback=true;f.Acceptance(f.Requests[0]);await f.Vm.ReadbackAsync();Assert.Equal(WorkspaceEditState.Complete,f.Vm.State);Assert.Single(f.Requests.Where(r=>r.GetProperty("op").GetString()=="WORKSPACE_SAVE_GEOMETRY"));
    }
    [Fact] public async Task LateRejectionIsUnknownEvenWithoutTimerCallback()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();f.Clock=5001;f.Session.State.Accept("status",f.Meta(),JsonSerializer.SerializeToElement(new{}),true);f.Publish();f.Pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=false,accepted=false,error="disk refused"})});await save;Assert.True(f.Vm.NeedsReadback);Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);
    }
    [Fact] public async Task FirstMatchingReadbackAfterTimeoutCannotCompleteWithoutTick()
    {
        using var f=new WorkspaceFixture();f.ApplyReadback=false;f.EditCartesian();await f.Vm.SaveGeometryAsync();Assert.Equal(WorkspaceEditState.Accepted,f.Vm.State);
        for(f.Clock=400;f.Clock<=4800;f.Clock+=400){f.Session.State.Accept("status",f.Meta(),JsonSerializer.SerializeToElement(new{}),true);f.Publish();}
        f.Clock=5001;f.ApplyReadback=true;f.Acceptance(f.Requests[0]);f.Publish();
        Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);Assert.True(f.Vm.NeedsReadback);
    }
    [Fact] public async Task MatchingReadbackThenBaselineRollbackCannotUseCachedMatchAtAck()
    {
        using var f=new WorkspaceFixture();var baseline=f.Facts["workspace"]!.DeepClone();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();
        var ack=f.Acceptance(f.Requests[0]);f.Publish();Assert.Equal(WorkspaceEditState.Requested,f.Vm.State);
        f.Facts["workspace"]=baseline;f.Publish();f.Pending.SetResult(ack);await save;
        Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);Assert.True(f.Vm.NeedsReadback);
    }
    [Theory][InlineData(false)][InlineData(true)]
    public async Task StickyUnknownRetainsConfirmedUntilExplicitReadback(bool contextChange)
    {
        using var f=new WorkspaceFixture();f.EditCartesian();var confirmed=f.Vm.Confirmed;
        if(contextChange)
        {
            f.ContextRevision=2;var meta=f.Meta();f.Facts["hmi_meta"]=JsonSerializer.SerializeToNode(meta);f.Session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(f.Facts));
        }
        else {f.Facts["workspace"]!["geometry_revision"]=new string('F',64);f.Publish();}
        Assert.True(f.Vm.NeedsReadback);Assert.Same(confirmed,f.Vm.Confirmed);
        f.Facts["workspace"]!["signals_revision"]=new string('0',64);f.Publish();
        Assert.Same(confirmed,f.Vm.Confirmed);Assert.Equal("Cell",f.Vm.Name);
        await f.Vm.ReadbackAsync();Assert.NotSame(confirmed,f.Vm.Confirmed);Assert.Equal(new string('0',64),f.Vm.Confirmed!.SignalsRevision);
        Assert.True(f.Vm.NeedsReadback);Assert.False(f.Vm.CanSaveGeometry);
    }
    [Theory][InlineData("missing")][InlineData("null")][InlineData("string")]
    public async Task MissingOrMalformedStartHeldCannotBypassDirectSave(string kind)
    {
        using var f=new WorkspaceFixture();f.EditCartesian();
        if(kind=="missing")f.Facts.AsObject().Remove("start_held");else f.Facts["start_held"]=kind=="null"?null:JsonSerializer.SerializeToNode("false");
        f.Publish();await f.Vm.SaveGeometryAsync();Assert.Empty(f.Requests);Assert.False(f.Vm.CanSaveGeometry);Assert.Contains("Start",f.Vm.DisabledReason);
    }
    [Fact] public async Task ExactAtomicDiskFailureIsRejectedWithUnchangedConfirmedAndEditableDraft()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();var confirmed=f.Vm.Confirmed;f.Pending=new();var save=f.Vm.SaveGeometryAsync();
        f.Pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=false,accepted=false,hmi_meta=f.Meta(),error="Workspace atomic disk commit failed; confirmed documents and revisions unchanged"})});await save;
        Assert.Equal(WorkspaceEditState.Rejected,f.Vm.State);Assert.Same(confirmed,f.Vm.Confirmed);Assert.True(f.Vm.CanValidate);Assert.False(f.Vm.NeedsReadback);Assert.Equal("Cell",f.Vm.Name);
    }
    [Theory][InlineData("missing")][InlineData("malformed")][InlineData("session")][InlineData("context")][InlineData("sequence")][InlineData("schema")][InlineData("quality")]
    public async Task InvalidAckMetadataCannotCompleteEvenWithMatchingReadback(string defect)
    {
        using var f=new WorkspaceFixture();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();var ack=f.Acceptance(f.Requests[0]);
        var node=System.Text.Json.Nodes.JsonNode.Parse(ack.Payload.GetRawText())!;DamageReplyMetadata(f,node,defect);f.Pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(node)});await save;
        Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);Assert.True(f.Vm.NeedsReadback);Assert.False(f.Vm.CanSaveGeometry);
    }
    [Theory][InlineData("missing")][InlineData("malformed")][InlineData("session")][InlineData("context")][InlineData("sequence")]
    public async Task InvalidRefusalMetadataDoesNotProveDefinitiveRejection(string defect)
    {
        using var f=new WorkspaceFixture();f.EditCartesian();f.Pending=new();var save=f.Vm.SaveGeometryAsync();
        var node=JsonSerializer.SerializeToNode(new{success=false,accepted=false,hmi_meta=f.Meta(),error="disk refused"})!;DamageReplyMetadata(f,node,defect);
        f.Pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(node)});await save;Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);Assert.True(f.Vm.NeedsReadback);
    }
    [Theory][InlineData(false)][InlineData(true)]
    public async Task CompletionImmediatelyDisplaysSelectedConfirmedFields(bool axes)
    {
        using var f=new WorkspaceFixture();if(axes){f.Vm.SelectedVariant=WorkspaceVariant.AxisSpecific;f.Vm.BeginEdit();f.Vm.Name="Axis zone";f.Vm.Axes[0].Min="-1";f.Vm.Axes[0].Max="1";f.Vm.Validate();}else f.EditCartesian();
        await f.Vm.SaveGeometryAsync();Assert.Equal(WorkspaceEditState.Complete,f.Vm.State);Assert.Equal(axes?"Axis zone":"Cell",f.Vm.Name);Assert.Equal(12,f.Vm.Axes.Count);
        if(axes)Assert.Equal("-1",f.Vm.Axes[0].Min);else Assert.Equal("-10",f.Vm.XMin);
    }
    [Fact] public async Task SaveReachesAcceptedBeforeSyncRequestAndKeepsPriorConfirmedUntilSyncCompletes()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();
        var syncRequested=new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        f.PendingSync=new(TaskCreationOptions.RunContinuationsAsynchronously);
        f.OnSyncRequested=_=>syncRequested.TrySetResult();
        var save=f.Vm.SaveGeometryAsync();
        try
        {
            await syncRequested.Task.WaitAsync(TimeSpan.FromSeconds(5));
            Assert.Equal(WorkspaceEditState.Accepted,f.Vm.State);
            Assert.Empty(f.Vm.Confirmed!.Geometry.Cartesian);
            Assert.False(f.Vm.CanCancel);
            f.PendingSync.SetResult(f.SyncMessage());
            await save;
            Assert.Equal(WorkspaceEditState.Complete,f.Vm.State);
            Assert.Single(f.Vm.Confirmed!.Geometry.Cartesian);
        }
        finally {f.PendingSync.TrySetCanceled();}
    }
    [Fact] public async Task UnvalidatedSyncWhileRequestedCannotOverwriteConfirmedWhenAckFails()
    {
        using var f=new WorkspaceFixture();f.EditCartesian();
        f.Pending=new(TaskCreationOptions.RunContinuationsAsynchronously);
        var save=f.Vm.SaveGeometryAsync();
        var ack=f.Acceptance(f.Requests[0]);
        f.Publish();
        var damaged=System.Text.Json.Nodes.JsonNode.Parse(ack.Payload.GetRawText())!;
        DamageReplyMetadata(f,damaged,"missing");
        f.Pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(damaged)});
        await save;
        Assert.Equal(WorkspaceEditState.Unknown,f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.Empty(f.Vm.Confirmed!.Geometry.Cartesian);
    }
    private static void DamageReplyMetadata(WorkspaceFixture f,System.Text.Json.Nodes.JsonNode reply,string defect)
    {
        if(defect=="missing")reply.AsObject().Remove("hmi_meta");
        else if(defect=="malformed")reply["hmi_meta"]="invalid";
        else reply["hmi_meta"]=JsonSerializer.SerializeToNode(f.Meta() with {SourceSession=defect=="session"?"FOREIGN":"SIM",ContextRevision=defect=="context"?99:1,SourceSequence=defect=="sequence"?1:f.Sequence,Schema=defect=="schema"?2:1,Quality=defect=="quality"?"UNKNOWN":"VALID"});
    }
}
