using System.Text.Json;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
namespace RobotController.Tests.Hmi.Shell;
public class StatusPopoverTests
{
 [Fact] public void ProgramStatusShowsNameAndRevisionInsteadOfTransportIdentity()
 {
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());
  Seed(session,1,new {saved_revision=7,loaded_token="private-token",source_sha256="internal-digest",source_map=new[]{new {File="WELD_DEMO.dat"},new {File="WELD_DEMO.src"}}});
  using var vm=new StatusPopoverViewModel(session);
  foreach(var slot in new[]{"program","interpreter"})
  {
   vm.Open(slot);Assert.Contains("WELD_DEMO.src · r7",vm.Details);
   Assert.DoesNotContain("private-token",vm.Details);Assert.DoesNotContain("source_sha256",vm.Details);Assert.DoesNotContain("source_map",vm.Details);
  }
 }
 [Fact] public void UnsupportedSlotsHaveNoMutationOrGenericRoutes()
 {
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());
  using var vm=new StatusPopoverViewModel(session);
  foreach(var slot in new[]{"drive","mode"}) {vm.Open(slot);Assert.Empty(vm.Routes);Assert.False(vm.ApplyCommand.CanExecute(null));Assert.Contains("UNSUPPORTED",vm.Details);}
  vm.Open("submit");Assert.True(vm.IsSubmit);Assert.Equal(2,vm.Routes.Count);Assert.Equal("UI07-SUBMIT-CONFIG-R10",vm.Routes[0].ScreenId);Assert.Equal("UI03-NAVIGATOR-R05/system",vm.Routes[1].ScreenId);Assert.False(vm.ApplyCommand.CanExecute(null));Assert.False(vm.SubmitSelectStartCommand.CanExecute(null));Assert.DoesNotContain("UNSUPPORTED",vm.Details);
 }
 [Theory] [InlineData(1,1,3)] [InlineData(3,1,10)] [InlineData(30,10,50)] [InlineData(100,75,100)]
 public void PresetsMoveToAdjacentValue(int value,int lower,int higher)
 { Assert.Equal(lower,StatusPopoverViewModel.AdjacentPreset(value,-1));Assert.Equal(higher,StatusPopoverViewModel.AdjacentPreset(value,1)); }
 [Fact] public void CloseDiscardsUnsentDraftAndNeverSends()
 {
  var ipc=new Mock<IIpcClientService>();using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());
  using var vm=new StatusPopoverViewModel(session);vm.OpenDomain("program");vm.DraftValue=50;vm.Close();
  Assert.False(vm.IsOpen);Assert.Null(vm.DraftValue);Assert.DoesNotContain(ipc.Invocations,x=>x.Method.Name=="SendHmiRequestAsync");
 }

 [Fact] public void FreshDraftStaysSeparateAndManualUnsupported()
 {
  var ipc=new Mock<IIpcClientService>();using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());
  Seed(session,1);using var vm=new StatusPopoverViewModel(session);vm.OpenDomain("program");
  Assert.True(vm.CanEdit);Assert.Equal(100,vm.DraftValue);vm.MinusCommand.Execute(null);
  Assert.Equal(75,vm.DraftValue);Assert.Contains("Program 100",vm.ConfirmedText);
  Assert.True(vm.ApplyCommand.CanExecute(null));vm.OpenDomain("manual");Assert.False(vm.CanEdit);Assert.Null(vm.DraftValue);
  Assert.DoesNotContain(ipc.Invocations,x=>x.Method.Name=="SendHmiRequestAsync");
 }
 [Fact] public void NewerSourceDiscardsUnsentDraftWithoutReplay()
 {
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());
  Seed(session,1);using var vm=new StatusPopoverViewModel(session);vm.OpenDomain("program");vm.DraftValue=50;
  Seed(session,2);vm.Refresh();Assert.Null(vm.DraftValue);Assert.False(vm.ApplyCommand.CanExecute(null));
 }

 [Fact] public async Task PendingRequestSurvivesHideAndLossBecomesUnknownWithoutReplay()
 {
  var ipc=new Mock<IIpcClientService>();var reply=new TaskCompletionSource<RobotController.Common.Messages.IpcMessage?>();
  ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns(reply.Task);
  using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());
  Seed(session,1);using var vm=new StatusPopoverViewModel(session);vm.OpenDomain("program");vm.DraftValue=50;
  var apply=vm.ApplyCommand.ExecuteAsync(null);Assert.Equal("REQUESTED",vm.Outcome);vm.Close();
  Assert.True(vm.Pending);Assert.Equal(50,vm.DraftValue);Assert.Contains("Program 100",vm.ConfirmedText);
  session.Disconnect();Assert.Equal("UNKNOWN",vm.Outcome);Assert.Null(vm.DraftValue);
  reply.SetResult(null);await apply;
  ipc.Verify(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>()),Times.Once);
 }

 [Fact] public async Task AckAndPreAckReadbackDoNotConfirmUntilNewerMatchingSource()
 {
  var ipc=new Mock<IIpcClientService>();var final=new TaskCompletionSource<RobotController.Common.Messages.IpcMessage?>();string? request=null;int syncs=0;
  ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns((string _,object payload,CancellationToken ct)=>
  {
   var json=System.Text.Json.JsonSerializer.SerializeToElement(payload);
   if(json.GetProperty("op").GetString()=="OVERRIDE") {request=json.GetProperty("request_id").GetString();return Task.FromResult<RobotController.Common.Messages.IpcMessage?>(new(){Type="HMI_SIM",Payload=System.Text.Json.JsonSerializer.SerializeToElement(new{success=true})});}
   if(++syncs==2)return final.Task;
   return Task.FromResult<RobotController.Common.Messages.IpcMessage?>(Snapshot(2,request!));
  });
  using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());Seed(session,1);
  using var vm=new StatusPopoverViewModel(session);vm.OpenDomain("program");vm.DraftValue=50;
  var apply=vm.ApplyCommand.ExecuteAsync(null);Assert.Equal("ACCEPTED",vm.Outcome);Assert.Equal(100,vm.Confirmed("program"));
  vm.Close();Assert.True(vm.Pending);final.SetResult(Snapshot(3,request!));await apply;
  Assert.Equal("CONFIRMED",vm.Outcome);Assert.Equal(50,vm.Confirmed("program"));Assert.False(vm.Pending);
 }
 private static RobotController.Common.Messages.IpcMessage Snapshot(long seq,string request)=>new(){Type="HMI_SIM",Payload=System.Text.Json.JsonSerializer.SerializeToElement(new
 {
  success=true,hmi_api=1,workspace=RobotController.Tests.Hmi.Workspace.WorkspaceTestData.Json,hmi_meta=new RobotController.Common.Messages.HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=seq,ContextRevision=1,CapabilityRevision=1,Quality="VALID"},driver_name="FirmwareSimulator",
  model_id="ma2010",active_tool_id="t1",active_base_id="b1",role="Operator",sim_mode="T1",execution_state="IDLE",jog_moving=false,worker_active=false,virtual_enable=false,
  run_token="",hold_token="",jog_error="",phase="IDLE",sample_frame="TCP_IN_BASE",loaded_usable=false,pose_valid=true,stop_fence=0,jog_fence=0,current_line=0,loaded=(object?)null,joints=new double[8],tcp_in_base=new double[6],tools=Array.Empty<object>(),bases=Array.Empty<object>(),
  overrides=new{program=50,jog=10,manual=(int?)null,revision=2,last_request_id=request,last_domain="program"}
 })};

 [Fact] public void HeldJogPreventsApplyDespiteFreshIdleSource()
 {
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());Seed(session,1);
  using var vm=new StatusPopoverViewModel(session,()=>true);vm.OpenDomain("program");vm.DraftValue=50;
  Assert.False(vm.CanEdit);Assert.False(vm.ApplyCommand.CanExecute(null));
 }

 [Fact] public void OwnerRoutesStayPinnedAndUnavailableRoutesCannotNavigate()
 {
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());
  using var vm=new StatusPopoverViewModel(session,routeAvailable:_=>false);string? navigated=null;vm.Navigate+=id=>navigated=id;
  vm.Open("frames");Assert.Equal("UI05-FRAME-FLOW-R08",vm.Routes[0].ScreenId);Assert.False(vm.Routes[0].IsAvailable);
  vm.RouteCommand.Execute("UI05-FRAME-FLOW-R08");Assert.Null(navigated);Assert.True(vm.IsOpen);
  vm.Open("runmode");Assert.Equal("UI04-RUNMODE-R07",vm.Routes[0].ScreenId);
 }

 [Fact] public async Task FreshMismatchingPendingExpiresAndUnaffectedDomainStillUpdates()
 {
  long now=0;var ipc=new Mock<IIpcClientService>();var reply=new TaskCompletionSource<RobotController.Common.Messages.IpcMessage?>();
  ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns(reply.Task);
  using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,"isolated","a","b"),a=>a());Seed(session,1);
  using var vm=new StatusPopoverViewModel(session,monotonicMs:()=>now,requestTimeoutMs:5000);vm.OpenDomain("program");vm.DraftValue=50;var apply=vm.ApplyCommand.ExecuteAsync(null);
  var snapshot=Snapshot(2,"foreign");var json=snapshot.Payload.ToString().Replace("\"jog\":10","\"jog\":30");
  session.State.Accept("hmi",snapshot.Payload.GetProperty("hmi_meta").Deserialize<RobotController.Common.Messages.HmiMetadata>(),System.Text.Json.JsonSerializer.Deserialize<System.Text.Json.JsonElement>(json));vm.Refresh();
  Assert.Equal(100,vm.Confirmed("program"));Assert.Equal(30,vm.Confirmed("jog"));Assert.True(vm.Pending);
  now=5000;vm.Refresh();Assert.Equal("UNKNOWN",vm.Outcome);Assert.False(vm.Pending);Assert.Equal(100,vm.Confirmed("program"));
  vm.Close();vm.OpenDomain("program");Assert.Equal("UNKNOWN",vm.Outcome);Assert.False(vm.CanEdit);
  reply.SetResult(null);await apply;
  ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).ReturnsAsync(Snapshot(3,"foreign"));
  await vm.SyncCommand.ExecuteAsync(null);Assert.Equal("NONE",vm.Outcome);Assert.Equal(50,vm.Confirmed("program"));Assert.Contains("Prior write outcome remains unproven",vm.TransactionText);
  Assert.Equal(2,ipc.Invocations.Count(x=>x.Method.Name=="SendHmiRequestAsync"));
 }
 private static void Seed(HmiSessionContext session,long sequence,object? loaded=null)
 {
  if(!session.State.IsConnected)session.State.BeginConnection();
  var meta=new RobotController.Common.Messages.HmiMetadata {Schema=1,SourceSession="SIM",SourceSequence=sequence,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
  var f=System.Text.Json.JsonSerializer.SerializeToElement(new {hmi_meta=meta,loaded,model_id="ma2010",active_tool_id="t1",active_base_id="b1",role="Operator",sim_mode="T1",execution_state="IDLE",jog_moving=false,worker_active=false,virtual_enable=false,overrides=new {program=100,jog=10,manual=(int?)null,revision=sequence}});
  session.State.Accept("status",meta,f,true);session.State.Accept("hmi",meta,f);
 }
}
