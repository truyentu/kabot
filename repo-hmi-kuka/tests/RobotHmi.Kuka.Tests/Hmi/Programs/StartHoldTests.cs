using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Foundation;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Programs;
public sealed class StartHoldTests
{
    [Fact] public async Task FreshT1NeedsExplicitEnableAndContextLossCancelsWithoutRenew()
    {
        var ipc=new Mock<IIpcClientService>();
        using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"tcp://127.0.0.1:1","tcp://127.0.0.1:2"),a=>a());
        session.State.BeginConnection();session.State.Accept("status",SourceQualityTests.Meta(),JsonSerializer.SerializeToElement(new {ready=true}),true);
        long seq=2;bool enabled=false;var ops=new List<string>();
        object Facts()=>new {success=true,hmi_api=1,workspace=RobotController.Tests.Hmi.Workspace.WorkspaceTestData.Json,hmi_meta=SourceQualityTests.Meta(++seq),driver_name="FirmwareSimulator",role="Expert",sim_mode="T1",loaded=(object)new {loaded_token="L",program_id="P",source_sha256=new string('A',64),saved_revision=1,context_revision=1},loaded_usable=true,run_token="R",stop_fence=0,jog_fence=0,jog_moving=false,hold_token="",jog_error="",current_line=1,execution_state="IDLE",phase="NONE",worker_active=false,active_tool_id="tool",active_base_id="base",joints=new double[8],tcp_in_base=new double[6],sample_frame="TCP_IN_BASE",pose_valid=true,model_id="model",tools=Array.Empty<object>(),bases=Array.Empty<object>(),virtual_enable=enabled};
        ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),default)).Returns((string t,object p,CancellationToken c)=>
        {
            var op=JsonSerializer.SerializeToElement(p).GetProperty("op").GetString()!;ops.Add(op);
            return Task.FromResult<IpcMessage?>(new(){Type=t,Payload=JsonSerializer.SerializeToElement(op=="SYNC"?Facts():(object)new {success=true,accepted=true,start_hold_token="H",run_token="R"})});
        });
        await session.Runtime.SyncAsync();var hold=new ProgramStartHoldController(session.Runtime);
        await hold.BeginAsync("L");Assert.False(hold.HasIntent);Assert.DoesNotContain("RUN",ops);
        enabled=true;await session.Runtime.SyncAsync();await hold.BeginAsync("L");Assert.True(hold.HasIntent,hold.Error);
        session.Disconnect();await hold.TickAsync();Assert.False(hold.HasIntent);Assert.DoesNotContain("RUN_RENEW",ops);
    }
}
