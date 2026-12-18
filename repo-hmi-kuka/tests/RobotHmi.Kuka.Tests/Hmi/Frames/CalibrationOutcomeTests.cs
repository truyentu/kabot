using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Frames;
namespace RobotController.Tests.Hmi.Frames;
public class CalibrationOutcomeTests
{
    [Theory][InlineData(false)][InlineData(true)]
    public async Task MissingOrMismatchedCaptureAckNeverAppendsAndLocksDraft(bool mismatched)
    {
        var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=1,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
        var facts=JsonNode.Parse(JsonSerializer.Serialize(new{success=true,hmi_api=1,workspace=RobotController.Tests.Hmi.Workspace.WorkspaceTestData.Json,hmi_meta=meta,driver_name="FirmwareSimulator",role="Expert",sim_mode="T1",loaded=(object?)null,loaded_usable=false,
            worker_active=false,jog_moving=false,pose_valid=true,virtual_enable=false,execution_state="IDLE",run_token="",hold_token="",jog_error="",phase="NONE",sample_frame="TCP_IN_BASE",stop_fence=0,jog_fence=0,current_line=0,
            model_id="ma2010",active_tool_id="torch",active_tool_name="Torch",active_base_id="world",active_tool_revision=new string('B',64),active_base_revision=new string('C',64),joints=new double[8],tcp_in_base=new double[6],
            tools=new[]{new{id="torch",name="Torch",revision=new string('B',64),provenance="NUMERIC",data=new{tcp=new{x=1,y=2,z=3,rx=4,ry=5,rz=6}}}},bases=Array.Empty<object>(),
            calibration=new{token="cal",kind="tool",id="torch",revision=new string('B',64),valid=true,required=4,samples=Array.Empty<object>(),result=(object?)null,
                current_sample=new{id="sample",frame="FLANGE_IN_WORLD",pose=new double[6],joints=new double[8],source="LIVE"}}}))!;
        var ipc=new Mock<IIpcClientService>();var operations=new List<string>();
        var pending=new TaskCompletionSource<IpcMessage?>();
        ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns((string _,object payload,CancellationToken ct)=>
        {
            var op=JsonSerializer.SerializeToElement(payload).GetProperty("op").GetString()!;operations.Add(op);
            if(op=="CAL_CAPTURE")return pending.Task;
            object response=op=="CAL_BEGIN"?new{success=true,token="cal"}:facts;
            if(op=="SYNC")facts["hmi_meta"]!["source_seq"]=facts["hmi_meta"]!["source_seq"]!.GetValue<int>()+1;
            return Task.FromResult<IpcMessage?>(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(response)});
        });
        using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"),a=>a());
        session.State.BeginConnection();session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new{ready=true}),true);session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(facts));
        using var vm=new FrameWorkspaceViewModel(session.Runtime);await vm.BeginMeasuredCommand.ExecuteAsync(null);Assert.False(vm.DraftInvalidated,vm.Notice);await vm.NextCommand.ExecuteAsync(null);
        vm.CalibrateCommand.Execute(null);var capture=vm.ConfirmCaptureCommand.ExecuteAsync(null);Assert.True(vm.Busy);Assert.False(vm.CanCalibrate);Assert.Equal(0,vm.CapturedCount);
        if(mismatched)
        {
            facts["calibration"]!["samples"]=new JsonArray(facts["calibration"]!["current_sample"]!.DeepClone());
            pending.SetResult(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=true,count=1,sample_id="other-sample"})});
        }
        else pending.SetResult(null);
        await capture;Assert.True(vm.DraftInvalidated);Assert.True(vm.Editing);Assert.Equal(0,vm.CapturedCount);Assert.Empty(vm.Measurements);Assert.False(vm.CanSave);
        vm.Refresh();vm.ConfirmCaptureCommand.Execute(null);Assert.Single(operations.Where(o=>o=="CAL_CAPTURE"));
        vm.CancelCommand.Execute(null);vm.KeepCommand.Execute(null);Assert.True(vm.Editing);Assert.True(vm.DraftInvalidated);
    }
}
