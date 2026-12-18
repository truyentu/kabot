using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
namespace RobotController.Tests.Hmi.Shell;
public class ActiveFramePresentationTests
{
 [Fact] public void OperatorExecutionFeedbackDoesNotExposeInternalRunToken()
 {
  var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"run-view-"+Guid.NewGuid().ToString("N")),"a","b");
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());Seed(session);
  using var shell=new HmiShellViewModel(session,options);Assert.DoesNotContain("private-run-token",shell.Programs.ExecutionText);
 }
 [Fact] public void ActiveFramesUseRuntimeNotLegacyStatusOrDraftSelection()
 {
  var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"frames-view-"+Guid.NewGuid().ToString("N")),"a","b");
  using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
  Seed(session);using var shell=new HmiShellViewModel(session,options);
  shell.SelectedTool=new("other-tool","Draft Tool");shell.SelectedBase=new("other-base","Draft Base");
  Assert.Equal("Torch",shell.Tool);Assert.Equal("Fixture",shell.Base);
  shell.TopbarCommand.Execute("frames");Assert.Contains("tool-A",shell.Popovers.Details);Assert.Contains("tool-rev-9",shell.Popovers.Details);Assert.Contains("base-rev-3",shell.Popovers.Details);
  session.State.Invalidate("hmi");Assert.Equal("—",shell.Tool);Assert.Equal("—",shell.Base);
 }
 internal static void Seed(HmiSessionContext session,string role="Expert",string mode="T1",string execution="IDLE")
 {
  session.State.BeginConnection();var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=1,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
  session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new {hmi_meta=meta,driver_name="FirmwareSimulator",active_tool_id="wrong-tool",active_base_id="wrong-base"}),true);
  session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(new {hmi_meta=meta,model_id="ma2010",active_tool_id="tool-A",active_base_id="base-A",active_tool_revision="tool-rev-9",active_base_revision="base-rev-3",role,sim_mode=mode,execution_state=execution,worker_active=false,pose_valid=true,jog_moving=false,virtual_enable=false,loaded_usable=false,loaded=(object?)null,current_line=0,run_token="private-run-token",phase="NONE",tools=new[]{new{id="tool-A",name="Torch"}},bases=new[]{new{id="base-A",name="Fixture"}}}));
 }
}

