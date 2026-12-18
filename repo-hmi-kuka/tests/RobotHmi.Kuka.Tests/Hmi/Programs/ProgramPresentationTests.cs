using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Programs;

public class ProgramPresentationTests
{
 [Fact] public void ErrorBannerUsesTheCoreExecutionErrorField()
 {
  using var session=Session();var vm=new ProgramWorkspaceViewModel(Path.GetTempPath(),session.Runtime);
  UpdateFacts(session,f=>{f["execution_state"]="ERROR";f["execution_error"]="LIN endpoint rejected";});
  Assert.Contains("LIN endpoint rejected",vm.ExecutionMessage);
 }
 [Theory]
 [InlineData("program_id")]
 [InlineData("saved_revision")]
 [InlineData("source_sha256")]
 public void MonitorRejectsForeignIdentityEvenWhenTheTokenMatches(string field)
 {
  using var session=Session();var vm=new ProgramWorkspaceViewModel(Path.GetTempPath(),session.Runtime);
  var pair=new ProgramPairSnapshot(Guid.NewGuid().ToString("N"),"Monitor",1,"DEF Monitor()\nWAIT SEC 1\nEND\n","DEFDAT Monitor\nENDDAT\n");
  vm.Document=new(pair);var artifact=vm.Document.PrepareSelect();Assert.True(vm.Document.ConfirmSelect(artifact,"loaded-token"));
  UpdateFacts(session,f=>{f["loaded"]=JsonSerializer.SerializeToNode(new{loaded_token="loaded-token",program_id=artifact.ModuleId,saved_revision=artifact.Revision,source_sha256=artifact.Sha256});f["current_line"]=artifact.Map.First(m=>m.File=="Monitor.src" && m.OriginalLine==2).MergedLine;});
  Assert.Equal(pair.Source.TrimEnd('\n'),vm.ExecutionMonitorText.TrimEnd('\n'));Assert.Equal(2,vm.ExecutionMonitorLine);
  // Editing the local draft cannot rewrite the immutable loaded code or move its pointer.
  vm.Document.EditSource("DEF Monitor()\nWAIT SEC 999\nEND\n");vm.CaretLine=3;
  Assert.DoesNotContain("999",vm.ExecutionMonitorText);Assert.Equal(2,vm.ExecutionMonitorLine);
  UpdateFacts(session,f=>f["loaded"]![field]=field=="saved_revision"?JsonValue.Create(99):JsonValue.Create("foreign"));
  Assert.Empty(vm.ExecutionMonitorText);Assert.Equal(0,vm.ExecutionMonitorLine);
 }
 private static HmiSessionContext Session()
 {
  var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"monitor-"+Guid.NewGuid().ToString("N")),"a","b");
  var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());Shell.ActiveFramePresentationTests.Seed(session);return session;
 }
 private static void UpdateFacts(HmiSessionContext session,Action<JsonObject> change)
 {
  var facts=JsonSerializer.SerializeToNode(session.Runtime.Facts!.Value)!.AsObject();change(facts);
  var previous=JsonSerializer.Deserialize<HmiMetadata>(facts["hmi_meta"]!.ToJsonString())!;
  var meta=previous with {SourceSequence=previous.SourceSequence+1};
  facts["hmi_meta"]=JsonSerializer.SerializeToNode(meta);
  Assert.True(session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(facts)));
 }
 [Theory]
 [InlineData("Expert","T1","IDLE",true,true,true)]
 [InlineData("Operator","T1","IDLE",true,true,false)]
 [InlineData("Expert","AUT","IDLE",true,false,false)]
 [InlineData("Expert","T1","RUNNING",false,false,false)]
 [InlineData("Expert","T1","PAUSED",false,false,false)]
 public void RunModeChoicesFollowAuthoritativeContext(string role,string mode,string state,bool go,bool motion,bool single)
 {
  var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"runmode-view-"+Guid.NewGuid().ToString("N")),"a","b");
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
  Shell.ActiveFramePresentationTests.Seed(session,role,mode,state);
  var vm=new ProgramWorkspaceViewModel(options.Workspace,session.Runtime);
  Assert.Equal(go,vm.SetRunModeCommand.CanExecute("#GO"));
  Assert.Equal(motion,vm.SetRunModeCommand.CanExecute("#MSTEP"));
  Assert.Equal(single,vm.SetRunModeCommand.CanExecute("#ISTEP"));
  session.State.Invalidate("hmi");
  Assert.False(vm.SetRunModeCommand.CanExecute("#GO"));
 }
 [Fact] public void SwitchingInlineMotionNotifiesTheBoundMotionDataLabel()
 {
  var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"presentation-"+Guid.NewGuid().ToString("N")),"a","b");
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
  var vm=new ProgramWorkspaceViewModel(options.Workspace,session.Runtime);
  var changed=new List<string?>();vm.PropertyChanged+=(_,e)=>changed.Add(e.PropertyName);
  vm.MotionKind="LIN";
  Assert.Contains(nameof(vm.MotionDataLabel),changed);
  Assert.Equal("CPDAT1",vm.MotionDataLabel);
  changed.Clear();vm.MotionKind="PTP";
  Assert.Contains(nameof(vm.MotionDataLabel),changed);
  Assert.Equal("PDAT1",vm.MotionDataLabel);
 }
}
