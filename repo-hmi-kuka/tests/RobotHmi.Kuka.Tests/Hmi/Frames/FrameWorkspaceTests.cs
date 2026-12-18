using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Frames;
namespace RobotController.Tests.Hmi.Frames;

public class FrameWorkspaceTests
{
    private static HmiSessionContext Session(Mock<IIpcClientService>? ipc=null)
    {
        var session=new HmiSessionContext((ipc??new Mock<IIpcClientService>()).Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"),a=>a());
        session.State.BeginConnection();var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=1,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
        session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new {ready=true}),true);
        session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(new {hmi_meta=meta,role="Expert",sim_mode="T1",worker_active=false,jog_moving=false,execution_state="IDLE",virtual_enable=false,loaded=(object?)null,
            model_id="ma2010",active_tool_id="torch",active_base_id="world",active_tool_revision="rev1",active_base_revision="base1",
            tools=new[]{new{id="torch",name="Torch",revision=new string('B',64),provenance="NUMERIC",data=new{tcp=new{x=1,y=2,z=3,rx=40,ry=50,rz=60}}}},
            bases=new[]{new{id="world",name="World",revision=new string('C',64),frame=new{x=0,y=0,z=0,rx=0,ry=0,rz=0}}}}));
        return session;
    }
    [Fact]
    public void CatalogSelectionAndPreviewDoNotActivateAndCancelNoRetainsDraft()
    {
        using var session=Session();using var vm=new FrameWorkspaceViewModel(session.Runtime);vm.Refresh();
        Assert.Equal("torch",vm.Selected?.Id);Assert.True(vm.CanEdit);Assert.Contains("saved changed",vm.ActiveSummary);
        vm.NumericCommand.Execute(null);Assert.True(vm.Editing);Assert.Equal("60",vm.A);
        vm.X="123";vm.NextCommand.Execute(null);Assert.True(vm.Preview);Assert.Contains("NUMERIC",vm.Quality);
        vm.CancelCommand.Execute(null);Assert.True(vm.DiscardPending);vm.KeepCommand.Execute(null);Assert.Equal("123",vm.X);Assert.True(vm.Preview);
        vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);Assert.False(vm.Editing);Assert.Equal(1,vm.Selected!.Pose.X);
        Assert.Equal("rev1",session.Runtime.Facts!.Value.GetProperty("active_tool_revision").GetString());
    }
    [Fact]
    public void MissingSourceKeepsVisibleDraftLockedUntilExplicitDiscard()
    {
        using var session=Session();using var vm=new FrameWorkspaceViewModel(session.Runtime);vm.Refresh();vm.NumericCommand.Execute(null);
        vm.Z="129.75";vm.NextCommand.Execute(null);Assert.True(vm.CanSave);
        var facts=session.Runtime.Facts!.Value;session.State.Invalidate("hmi");vm.Refresh();
        Assert.True(vm.Editing);Assert.True(vm.Preview);Assert.Equal("129.75",vm.Z);Assert.True(vm.DraftInvalidated);Assert.True(vm.InputsReadOnly);
        Assert.False(vm.CanSave);Assert.False(vm.CanUse);Assert.False(vm.NextCommand.CanExecute(null));Assert.False(vm.BackCommand.CanExecute(null));
        Assert.Contains("context",vm.Notice,StringComparison.OrdinalIgnoreCase);
        var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=2,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
        session.State.Accept("hmi",meta,facts);vm.Refresh();
        Assert.True(session.Runtime.Fresh);Assert.False(vm.CanSave); // Fresh again never revalidates an invalid draft.
        vm.CancelCommand.Execute(null);vm.KeepCommand.Execute(null);Assert.True(vm.Editing);Assert.False(vm.CanSave);
        vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);Assert.False(vm.Editing);Assert.True(vm.CanEdit);
    }
    [Fact]
    public void ChangedCatalogCannotRelabelOrRevalidatePinnedDraft()
    {
        using var session=Session();using var vm=new FrameWorkspaceViewModel(session.Runtime);vm.NumericCommand.Execute(null);vm.Z="129.75";
        var facts=JsonNode.Parse(session.Runtime.Facts!.Value.GetRawText())!;
        facts["tools"]![0]!["name"]="Remote name";facts["tools"]![0]!["revision"]=new string('D',64);
        var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=2,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
        session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(facts));vm.Refresh();
        Assert.True(vm.Editing);Assert.True(vm.DraftInvalidated);Assert.True(vm.InputsReadOnly);Assert.False(vm.CanNext);
        Assert.Contains("Torch [torch]",vm.RecordTitle);Assert.DoesNotContain("Remote name",vm.RecordTitle);Assert.Equal("129.75",vm.Z);
        Assert.Equal("Remote name",vm.Selected!.Name);Assert.Contains(new string('B',64),vm.SavedRevision);
    }
    [Fact]
    public void RenamePreviewHasNameSemanticsAndRequiresBackForCorrections()
    {
        using var session=Session();using var vm=new FrameWorkspaceViewModel(session.Runtime);
        vm.RenameCommand.Execute(null);vm.RecordName="Torch renamed";vm.NextCommand.Execute(null);
        Assert.True(vm.CanSave);Assert.Contains("Torch renamed",vm.RecordTitle);
        Assert.DoesNotContain("NUMERIC",vm.Notice,StringComparison.OrdinalIgnoreCase);
        Assert.False(vm.NextCommand.CanExecute(null));Assert.True(vm.BackCommand.CanExecute(null));
        vm.BackCommand.Execute(null);Assert.False(vm.CanSave);Assert.Equal("Torch renamed",vm.RecordName);
    }
    [Fact]
    public void ReopeningSameKindKeepsAUsableSavedSelection()
    {
        using var session=Session();using var vm=new FrameWorkspaceViewModel(session.Runtime);vm.SwitchKindCommand.Execute("tool");
        Assert.NotNull(vm.Selected);Assert.True(vm.CanEdit);vm.NumericCommand.Execute(null);Assert.True(vm.Editing);
    }
    [Fact]
    public void BlankNonfiniteOrCommaPreventsPreview()
    {
        using var session=Session();using var vm=new FrameWorkspaceViewModel(session.Runtime);vm.Refresh();vm.NumericCommand.Execute(null);
        foreach(var value in new[]{"","NaN","Infinity","1,2"}) {vm.X=value;vm.NextCommand.Execute(null);Assert.False(vm.Preview);Assert.False(vm.CanSave);}
    }
    [Fact]
    public async Task LostReadbackAfterAcceptedSaveStaysUnknownAndNeverReplays()
    {
        var ipc=new Mock<IIpcClientService>();var operations=new List<string>();
        ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns((string _,object payload,CancellationToken ct)=>
        {
            var op=JsonSerializer.SerializeToElement(payload).GetProperty("op").GetString()!;operations.Add(op);
            return Task.FromResult<IpcMessage?>(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=true,revision=new string('D',64)})});
        });
        using var session=Session(ipc);using var vm=new FrameWorkspaceViewModel(session.Runtime);vm.NumericCommand.Execute(null);vm.X="123";vm.NextCommand.Execute(null);
        await vm.SaveCommand.ExecuteAsync(null);Assert.Contains("UNKNOWN",vm.Notice);Assert.True(vm.Editing);Assert.True(vm.Preview);
        Assert.Equal("123",vm.X);Assert.False(vm.CanSave);Assert.False(vm.CanUse);Assert.False(vm.NextCommand.CanExecute(null));
        vm.Refresh();vm.SaveCommand.Execute(null);Assert.Equal(new[]{"FRAME_SAVE","SYNC"},operations);
    }
    [Fact]
    public async Task ExplicitSaveRejectionRetainsPreviewForCorrectionAndExplicitRetry()
    {
        var ipc=new Mock<IIpcClientService>();ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>()))
            .ReturnsAsync(new IpcMessage(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=false,error="Disk commit refused"})});
        using var session=Session(ipc);using var vm=new FrameWorkspaceViewModel(session.Runtime);vm.NumericCommand.Execute(null);vm.X="123";vm.NextCommand.Execute(null);
        await vm.SaveCommand.ExecuteAsync(null);Assert.True(vm.Editing);Assert.True(vm.Preview);Assert.Equal("123",vm.X);Assert.Contains("Disk",vm.Notice);
        ipc.Verify(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>()),Times.Once);
    }
}
