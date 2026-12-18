using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Diagnostics;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Diagnostics;

public class MonitorTransactionTests
{
    private sealed class Fixture : IDisposable
    {
        public long Now;public long Seq=1;
        public Mock<IIpcClientService> Ipc=new();public HmiSessionContext Session;
        public JsonObject Facts=JsonNode.Parse("""{"role":"Expert","sim_mode":"T1","execution_state":"IDLE","loaded":null,"worker_active":false,"jog_moving":false,"virtual_enable":false,"model_id":"","active_tool_id":"tool_default","active_base_id":"world","hmi_meta":{}}""")!.AsObject();
        public TaskCompletionSource<HmiIoWriteResponse?>? Pending;
        public HmiIoSnapshot Next=IoSnapshotTests.Sample();public List<HmiIoWriteRequest> Writes=[];
        public MonitorWorkspaceViewModel Vm;
        public Fixture()
        {
            Session=new(Ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,@"E:\isolated","tcp://127.0.0.1:1","tcp://127.0.0.1:2"),a=>a(),new(()=>Now));
            Session.State.BeginConnection();Accept();
            Ipc.Setup(i=>i.GetIoStateAsync(It.IsAny<CancellationToken>())).ReturnsAsync(()=>Next);
            Ipc.Setup(i=>i.SetIoOutputAsync(It.IsAny<HmiIoWriteRequest>(),It.IsAny<CancellationToken>())).Returns((HmiIoWriteRequest r,CancellationToken _)=>
            {Writes.Add(r);return Pending?.Task??Task.FromResult<HmiIoWriteResponse?>(Ack(r));});
            Vm=new(Session,Ipc.Object,()=>Now);
        }
        public void Accept()
        {
            var meta=IoSnapshotTests.Meta(Seq++);Facts["hmi_meta"]=JsonSerializer.SerializeToNode(meta);
            Session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new {live=true}),true);
            Session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(Facts));
        }
        public static HmiIoWriteResponse Ack(HmiIoWriteRequest r)=>new(){Success=true,Accepted=true,Index=r.Index,Value=r.Value,
            MapRevision=r.MapRevision,BaseSequence=r.ExpectedSequence,Metadata=IoSnapshotTests.Meta()};
        public async Task Prepare()
        {await Vm.RefreshCommand.ExecuteAsync(null);Vm.Tab="Outputs";Vm.SelectedIndex=13;Vm.BeginOutputCommand.Execute(null);Vm.Target=true;}
        public void Dispose(){Vm.Dispose();Session.Dispose();}
    }

    [Fact] public void PageModuleNavigationNeverDispatches()
    {using var f=new Fixture();f.Vm.OpenPage(true);f.Vm.Module="Firmware";f.Vm.Module="Cycle timing";
     Assert.Contains("Module: Cycle timing",f.Vm.SelectionDetails);Assert.Contains("Version / compatibility: UNKNOWN",f.Vm.SelectionDetails);
     Assert.DoesNotContain("DO[",f.Vm.SelectionDetails);f.Vm.OpenPage(false);Assert.Empty(f.Ipc.Invocations.Where(x=>!x.Method.Name.StartsWith("add_")));}
    [Fact] public async Task CancelOnlyDiscardsExplicitTarget()
    {using var f=new Fixture();await f.Prepare();Assert.True(f.Vm.DialogOpen);f.Vm.CancelDialogCommand.Execute(null);Assert.False(f.Vm.DialogOpen);Assert.False(f.Vm.Io.Bit(true,13));Assert.Empty(f.Writes);}
    [Fact] public async Task AckDoesNotToggleReadbackAndRequiresNewerSource()
    {
        using var f=new Fixture();await f.Prepare();await f.Vm.SendOutputCommand.ExecuteAsync(null);
        Assert.Single(f.Writes);Assert.True(f.Vm.WaitingReadback);Assert.False(f.Vm.Io.Bit(true,13));Assert.False(f.Vm.CanWrite);
        f.Next=IoSnapshotTests.Sample(2,outputs:8192);await f.Vm.RefreshCommand.ExecuteAsync(null);
        Assert.False(f.Vm.WaitingReadback);Assert.True(f.Vm.Io.Bit(true,13));Assert.Contains("matches",f.Vm.Notice);
    }
    [Fact] public async Task PendingBlocksCancelRepeatAndNavigationThenAckDoesNotReplay()
    {
        using var f=new Fixture();await f.Prepare();f.Pending=new(TaskCreationOptions.RunContinuationsAsynchronously);var work=f.Vm.SendOutputCommand.ExecuteAsync(null);
        Assert.True(f.Vm.Busy);Assert.False(f.Vm.CancelDialogCommand.CanExecute(null));Assert.False(f.Vm.SendOutputCommand.CanExecute(null));
        Assert.False(f.Vm.RefreshCommand.CanExecute(null));f.Vm.CancelDialogCommand.Execute(null);Assert.True(f.Vm.DialogOpen);
        f.Pending.SetResult(Fixture.Ack(Assert.Single(f.Writes)));await work;Assert.True(f.Vm.WaitingReadback);Assert.False(f.Vm.DialogOpen);Assert.Single(f.Writes);
    }
    [Theory][InlineData("null")][InlineData("wrong-session")][InlineData("wrong-target")][InlineData("wrong-base")][InlineData("context")]
    public async Task UncertainAckKeepsBitAndRequiresReadback(string fault)
    {
        using var f=new Fixture();await f.Prepare();f.Pending=new(TaskCreationOptions.RunContinuationsAsynchronously);var work=f.Vm.SendOutputCommand.ExecuteAsync(null);
        var ack=Fixture.Ack(Assert.Single(f.Writes));
        if(fault=="context"){f.Session.State.Disconnect();f.Session.State.BeginConnection();f.Accept();}
        ack=fault switch {"wrong-session"=>ack with {Metadata=IoSnapshotTests.Meta(session:"foreign")},"wrong-target"=>ack with {Value=false},"wrong-base"=>ack with {BaseSequence=88},_=>ack};
        f.Pending.SetResult(fault=="null"?null:ack);await work;
        Assert.True(f.Vm.NeedsReadback);Assert.False(f.Vm.WaitingReadback);Assert.False(f.Vm.CanWrite);Assert.Contains("UNKNOWN",f.Vm.Notice);Assert.Equal(0,f.Vm.Io.Cached!.Outputs);Assert.Single(f.Writes);
    }
    [Fact] public async Task RejectionPreservesBitWithoutWaiting()
    {using var f=new Fixture();await f.Prepare();f.Pending=new();var work=f.Vm.SendOutputCommand.ExecuteAsync(null);f.Pending.SetResult(new(){Success=false,Error="Protected",Metadata=IoSnapshotTests.Meta()});await work;Assert.False(f.Vm.WaitingReadback);Assert.Equal(0,f.Vm.Io.Cached!.Outputs);Assert.Contains("rejected",f.Vm.Notice);}
    [Fact] public async Task NewerMismatchedReadbackIsNotSuccess()
    {using var f=new Fixture();await f.Prepare();await f.Vm.SendOutputCommand.ExecuteAsync(null);f.Next=IoSnapshotTests.Sample(2);await f.Vm.RefreshCommand.ExecuteAsync(null);Assert.False(f.Vm.WaitingReadback);Assert.Contains("mismatch",f.Vm.Notice);Assert.False(f.Vm.Io.Bit(true,13));}
    [Fact] public async Task WaitingTimeoutDoesNotReplay()
    {using var f=new Fixture();await f.Prepare();await f.Vm.SendOutputCommand.ExecuteAsync(null);f.Now=5001;f.Accept();f.Vm.Refresh();Assert.False(f.Vm.WaitingReadback);Assert.True(f.Vm.NeedsReadback);Assert.Contains("UNKNOWN",f.Vm.Notice);Assert.Single(f.Writes);}
    [Theory][InlineData("role","Operator")][InlineData("sim_mode","AUT")][InlineData("execution_state","RUNNING")]
    public async Task CurrentContextLocksWrites(string key,string value)
    {using var f=new Fixture();await f.Prepare();f.Facts[key]=value;f.Accept();f.Vm.Refresh();Assert.False(f.Vm.CanWrite);Assert.False(f.Vm.SendOutputCommand.CanExecute(null));Assert.Empty(f.Writes);}
    [Theory][InlineData("worker_active")][InlineData("jog_moving")][InlineData("virtual_enable")]
    public async Task ActiveInputsLockWrites(string key)
    {using var f=new Fixture();await f.Prepare();f.Facts[key]=true;f.Accept();f.Vm.Refresh();Assert.False(f.Vm.CanWrite);Assert.Empty(f.Writes);}
    [Theory][InlineData("-1")][InlineData("16")][InlineData("1.5")][InlineData("1,5")][InlineData("NaN")][InlineData("")]
    public void InvalidGoToRetainsSelectionAndDialog(string text)
    {using var f=new Fixture();f.Vm.SelectedIndex=6;f.Vm.GoToCommand.Execute(null);f.Vm.GoToText=text;f.Vm.ConfirmGoToCommand.Execute(null);Assert.Equal(6,f.Vm.SelectedIndex);Assert.True(f.Vm.DialogOpen);f.Vm.CancelDialogCommand.Execute(null);Assert.Equal(6,f.Vm.SelectedIndex);}
    [Fact] public async Task OnlyOutputs13AndExplicitTargetAreEligible()
    {using var f=new Fixture();await f.Vm.RefreshCommand.ExecuteAsync(null);foreach(var i in Enumerable.Range(0,16)){f.Vm.Tab="Outputs";f.Vm.SelectedIndex=i;Assert.Equal(i==13,f.Vm.CanWrite);f.Vm.Tab="Inputs";Assert.False(f.Vm.CanWrite);}f.Vm.Tab="Outputs";f.Vm.SelectedIndex=13;f.Vm.BeginOutputCommand.Execute(null);Assert.Null(f.Vm.Target);Assert.False(f.Vm.SendOutputCommand.CanExecute(null));}
    [Fact] public async Task FirmwareQualityIndependentFromTransportAndCycleUnknown()
    {using var f=new Fixture();await f.Vm.RefreshCommand.ExecuteAsync(null);f.Now=2001;f.Accept();f.Vm.Refresh();f.Vm.Module="Firmware";Assert.Contains(f.Vm.Metrics,r=>r.Value.Contains("STALE"));f.Vm.Module="IPC";Assert.Contains(f.Vm.Metrics,r=>r.Value=="CONNECTED");f.Vm.Module="Cycle timing";Assert.Contains(f.Vm.Metrics,r=>r.Value=="NOT SET");Assert.Contains(f.Vm.Metrics,r=>r.Value=="NOT MEASURED");Assert.DoesNotContain(f.Vm.Metrics,r=>r.Value=="0"||r.Value=="PASS");}
    [Fact] public async Task DisconnectDoesNotReplayAndDisablesRefresh()
    {using var f=new Fixture();await f.Prepare();await f.Vm.SendOutputCommand.ExecuteAsync(null);f.Session.State.Disconnect();f.Vm.Refresh();Assert.False(f.Vm.RefreshCommand.CanExecute(null));Assert.True(f.Vm.NeedsReadback);f.Session.State.BeginConnection();f.Accept();f.Vm.Refresh();Assert.Single(f.Writes);Assert.False(f.Vm.CanWrite);Assert.Null(f.Vm.Io.Bit(true,13));}
}
