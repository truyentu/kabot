using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Foundation;

public sealed class RuntimeGuardTests
{
    private readonly Mock<IIpcClientService> _ipc=new();
    private long _sequence=10;
    private HmiSessionContext Session()
    {
        var session=new HmiSessionContext(_ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"tcp://127.0.0.1:1","tcp://127.0.0.1:2"),a=>a());
        session.State.BeginConnection();
        session.State.Accept("status",SourceQualityTests.Meta(1),JsonSerializer.SerializeToElement(new {ready=true}),true);
        Seed(session,Facts());return session;
    }
    private Dictionary<string,object?> Facts()=>new()
    {
        ["workspace"]=RobotController.Tests.Hmi.Workspace.WorkspaceTestData.Json,["success"]=true,["hmi_api"]=1,["hmi_meta"]=SourceQualityTests.Meta(++_sequence),["driver_name"]="FirmwareSimulator",
        ["role"]="Expert",["sim_mode"]="T1",["loaded"]=new {},["loaded_usable"]=false,["run_token"]="",["stop_fence"]=0,["jog_fence"]=0,
        ["jog_moving"]=false,["virtual_enable"]=true,["hold_token"]="",["jog_error"]="",["current_line"]=0,["execution_state"]="IDLE",["phase"]="UNKNOWN",["worker_active"]=false,
        ["active_tool_id"]="tool0",["active_base_id"]="base0",["joints"]=new double[8],["tcp_in_base"]=new double[6],
        ["sample_frame"]="TCP_IN_BASE",["pose_valid"]=true,["model_id"]="ma2010",["tools"]=new object[0],["bases"]=new object[0]
    };
    private void Seed(HmiSessionContext session,Dictionary<string,object?> facts)
    {
        facts["hmi_meta"]=SourceQualityTests.Meta(++_sequence);
        session.State.Accept("hmi",(HmiMetadata)facts["hmi_meta"]!,JsonSerializer.SerializeToElement(facts));
    }
    private ProgramWorkspaceViewModel Workspace(HmiSessionContext session)
    {
        var vm=new ProgramWorkspaceViewModel(Path.Combine(Path.GetTempPath(),"hmi-guard-"+Guid.NewGuid().ToString("N")),session.Runtime);
        vm.NewCommand.Execute(null);
        while(vm.NavigatorPopup is "NewTemplate" or "New") vm.ConfirmNavigatorPopupCommand.Execute(null);vm.OpenCommand.Execute(null);
        Assert.True(vm.Document!.ConfirmSelect(vm.Document.PrepareSelect(),"load-current"));
        vm.ConfirmNavigatorSelected();
        return vm;
    }
    [Theory] [InlineData("hmi_api")] [InlineData("pose_valid")] [InlineData("execution_state")] [InlineData("tools")]
    public async Task IncompleteSyncInvalidatesPreviouslyFreshSnapshot(string field)
    {
        using var session=Session();Assert.True(session.Runtime.Fresh);
        var data=Facts();data.Remove(field);
        _ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),default)).ReturnsAsync(new IpcMessage {Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(data)});
        await session.Runtime.SyncAsync();Assert.False(session.Runtime.Fresh);
    }
    [Fact] public async Task TransportFailureInvalidatesImmediatelyAndDoesNotEscapePoll()
    {
        using var session=Session();
        _ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),default)).ThrowsAsync(new IOException("lost"));
        await session.Runtime.SyncAsync();Assert.False(session.Runtime.Fresh);
    }
    [Theory] [InlineData("pose_valid")] [InlineData("active_tool_id")]
    public void CaptureRejectsUnavailablePoseOrFrameChangedSinceFormOpened(string field)
    {
        using var session=Session();var vm=Workspace(session);
        vm.InsertPtpCommand.Execute(null);Assert.True(vm.FormOpen);
        var data=Facts();data[field]=field=="pose_valid"?false:"another-tool";Seed(session,data);
        vm.CommitPtpCommand.Execute(null);
        Assert.False(vm.Document!.Dirty);Assert.True(vm.FormOpen);
    }
    [Fact] public void ForeignLoadedTokenDisablesRunEvenWithSameSavedRevision()
    {
        using var session=Session();var vm=Workspace(session);var artifact=vm.Document!.PrepareSelect();
        var data=Facts();data["sim_mode"]="AUT";data["loaded_usable"]=true;
        data["loaded"]=new {program_id=artifact.ModuleId,saved_revision=artifact.Revision,source_sha256=artifact.Sha256,loaded_token="foreign",context_revision=1};Seed(session,data);
        Assert.False(vm.CanRun);
    }
    [Fact] public async Task JogContextChangeCancelsIntentWithoutRenewing()
    {
        using var session=Session();var ops=new List<string>();
        _ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),default)).Returns((string type,object payload,CancellationToken ct)=>
        {
            var op=JsonSerializer.SerializeToElement(payload).GetProperty("op").GetString()!;ops.Add(op);
            return Task.FromResult<IpcMessage?>(new() {Type=type,Payload=JsonSerializer.SerializeToElement<object>(op=="SYNC"?Facts():new {success=true,hold_token="hold1"})});
        });
        var hold=new RobotController.UI.Hmi.Jog.JogHoldController(session.Runtime);
        await hold.BeginAsync(0,1);Assert.True(hold.HasIntent);
        var changed=Facts();changed["active_base_id"]="base-other";Seed(session,changed);
        await hold.TickAsync();Assert.False(hold.HasIntent);Assert.DoesNotContain("JOG_RENEW",ops);
    }
    [Fact] public async Task NavigationCancelsJogIntent()
    {
        using var session=Session();
        _ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),default)).Returns((string type,object payload,CancellationToken ct)=>
            Task.FromResult<IpcMessage?>(new() {Type=type,Payload=JsonSerializer.SerializeToElement<object>(JsonSerializer.SerializeToElement(payload).GetProperty("op").GetString()=="SYNC"?Facts():new {success=true,hold_token="hold1"})}));
        using var shell=new RobotController.UI.Hmi.Shell.HmiShellViewModel(session,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"hmi-shell-"+Guid.NewGuid().ToString("N")),"tcp://127.0.0.1:1","tcp://127.0.0.1:2"));
        await shell.Jog.BeginAsync(0,1);Assert.True(shell.Jog.HasIntent);
        shell.NavigateCommand.Execute("UI03-NAVIGATOR-R05");Assert.False(shell.Jog.HasIntent);
    }

    [Theory] [InlineData("JOG_BEGIN","JOG_STOP")] [InlineData("RUN","RUN_RELEASE")]
    public async Task HidingToolsReleasesHeldInputAndReopeningDoesNotReplay(string begin,string release)
    {
        using var session=Session();var ops=new List<string>();
        _ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),default)).Returns((string type,object payload,CancellationToken ct)=>
        {
            var op=JsonSerializer.SerializeToElement(payload).GetProperty("op").GetString()!;ops.Add(op);
            var facts=Facts();facts["virtual_enable"]=true;
            return Task.FromResult<IpcMessage?>(new() {Type=type,Payload=JsonSerializer.SerializeToElement<object>(
                op=="SYNC"?facts:new {success=true,hold_token="J1",start_hold_token="S1",run_token="R1"})});
        });
        await session.Runtime.SyncAsync();
        using var shell=new RobotController.UI.Hmi.Shell.HmiShellViewModel(session,new(HmiMode.Approved,HmiBackendKind.CoreSim,
            Path.Combine(Path.GetTempPath(),"hmi-tools-"+Guid.NewGuid().ToString("N")),"a","b"));
        await shell.SetSimToolsOpenAsync(true);
        if(begin=="RUN") await shell.Programs.StartHold.BeginAsync("L1");else await shell.Jog.BeginAsync(0,1);
        Assert.True(shell.Jog.HasIntent || shell.Programs.StartHold.HasIntent);
        await shell.SetSimToolsOpenAsync(false);
        Assert.False(shell.Jog.HasIntent);Assert.False(shell.Programs.StartHold.HasIntent);
        Assert.Contains(release,ops);var begins=ops.Count(x=>x==begin);
        await shell.SetSimToolsOpenAsync(true);
        Assert.Equal(begins,ops.Count(x=>x==begin));
        Assert.True(shell.Programs.StopCommand.CanExecute(null));
        Assert.DoesNotContain("FRAMES",ops);Assert.DoesNotContain("SELECT",ops);Assert.DoesNotContain("MODEL",ops);
    }
    [Fact] public async Task ResetRequiresConfirmationBeforeSending()
    {
        using var session=Session();var vm=Workspace(session);
        await vm.ResetCommand.ExecuteAsync(null);
        Assert.DoesNotContain(_ipc.Invocations,i=>i.Method.Name==nameof(IIpcClientService.SendHmiRequestAsync));
    }

    [Fact] public void DisconnectNotifiesProgramFeedbackToReplaceCachedExecutionText()
    {
        using var session=Session();
        using var shell=new RobotController.UI.Hmi.Shell.HmiShellViewModel(session,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"hmi-notify-"+Guid.NewGuid().ToString("N")),"tcp://127.0.0.1:1","tcp://127.0.0.1:2"));
        var changed=new List<string?>();shell.Programs.PropertyChanged+=(_,e)=>changed.Add(e.PropertyName);
        session.Disconnect();Assert.Equal("Execution UNKNOWN",shell.Programs.ExecutionText);
        Assert.Contains(nameof(ProgramWorkspaceViewModel.ExecutionText),changed);
    }
    [Fact] public void FailedSelectRetainsPreviousLoadedRecordButDisablesStart()
    {
        using var session=Session();var vm=Workspace(session);var previous=vm.Document!.Loaded;
        vm.Document.InvalidateLoaded();Assert.Same(previous,vm.Document.Loaded);Assert.False(vm.Document.CanStart);
    }

    [Fact] public async Task SelectAckWithoutReadbackCannotConfirmPreviousLoadedToken()
    {
        using var session=Session();var vm=Workspace(session);var artifact=vm.Document!.PrepareSelect();
        var data=Facts();data["loaded_usable"]=true;
        data["loaded"]=new {program_id=artifact.ModuleId,saved_revision=artifact.Revision,source_sha256=artifact.Sha256,loaded_token="load-current",context_revision=1};Seed(session,data);
        _ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),default)).Returns((string type,object payload,CancellationToken ct)=>
            Task.FromResult<IpcMessage?>(JsonSerializer.SerializeToElement(payload).GetProperty("op").GetString()=="SYNC"?null:new() {Type=type,Payload=JsonSerializer.SerializeToElement(new {success=true,loaded=new {loaded_token="new-load"}})}));
        await vm.SelectCommand.ExecuteAsync(null);Assert.False(vm.Document.CanStart);Assert.Contains("UNKNOWN",vm.Notice);
    }

}


