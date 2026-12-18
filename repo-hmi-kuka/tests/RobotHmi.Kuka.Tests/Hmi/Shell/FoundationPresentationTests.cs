using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Jog;

namespace RobotController.Tests.Hmi.Shell;
public class FoundationPresentationTests
{
 private static HmiLaunchOptions Options()=>new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"foundation-"+Guid.NewGuid().ToString("N")),"a","b");
 private static void Sample(HmiSessionContext session,long sequence=2,bool pose=true,bool enable=false)
 {
  if(!session.State.IsConnected)ActiveFramePresentationTests.Seed(session);
  var data=JsonNode.Parse(session.Runtime.Facts!.Value.GetRawText())!;
  data["hmi_meta"]!["source_seq"]=sequence;
  data["joints"]=JsonSerializer.SerializeToNode(new double[]{12.34,-20,30,40,50,60,70,80});
  data["pose_valid"]=pose;data["virtual_enable"]=enable;
  data["loaded"]=JsonSerializer.SerializeToNode(new {saved_revision=7,source_map=new[]{new{File="C:\\work\\WELD_DEMO.src"}},loaded_token="private",program_id="secret"});
  var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=sequence,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
  Assert.True(session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(data)));
 }
 [Fact] public void TopbarAndPopupShowSameLoadedNameAndDoNotExposeIdentity()
 {
  var options=Options();using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());Sample(session);
  using var shell=new HmiShellViewModel(session,options);shell.Popovers.Open("program");
  Assert.Contains("WELD_DEMO.src",shell.SelectedProgram);Assert.Contains("r7",shell.SelectedProgram);Assert.Contains("WELD_DEMO.src · r7",shell.Popovers.Details);
  Assert.DoesNotContain("secret",shell.SelectedProgram);session.State.Invalidate("hmi");Assert.Equal("—",shell.SelectedProgram);
 }
 [Fact] public void AxisPositionUsesCoherentFreshSampleAndNeverDisplaysStaleCache()
 {
  long now=0;var options=Options();using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a(),new ControllerStateStore(()=>now));Sample(session);
  using var shell=new HmiShellViewModel(session,options);
  Assert.Equal("12.34",shell.AxisRows[0][1]);Assert.Equal("—",shell.AxisRows[0][2]);Assert.Equal("—",shell.AxisRows[6][1]);
  now=501;Assert.Equal("—",shell.AxisRows[0][1]);now=0;Assert.Equal("12.34",shell.AxisRows[0][1]);
  session.Disconnect();Assert.Equal("—",shell.AxisRows[0][1]);
 }
 [Fact] public void InvalidPoseCannotBecomeActualPosition()
 {
  var options=Options();using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());Sample(session,pose:false);
  using var shell=new HmiShellViewModel(session,options);Assert.Equal("—",shell.AxisRows[0][1]);
 }
 private static void ReplaceFact(HmiSessionContext session,string key,JsonNode? value)
 {
  var data=JsonNode.Parse(session.Runtime.Facts!.Value.GetRawText())!;
  data[key]=value;data["hmi_meta"]!["source_seq"]=3;
  var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=3,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
  Assert.True(session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(data)));
 }
 [Theory]
 [InlineData("null")]
 [InlineData("[0,0,0,0,0,0]")]
 [InlineData("[0,0,0,0,0,0,0,\"NaN\"]")]
 [InlineData("[1e400,0,0,0,0,0,0,0]")]
 public void MalformedOrNonfiniteSampleNeverShowsPartialActualPosition(string json)
 {
  var options=Options();using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());Sample(session);
  ReplaceFact(session,"joints",JsonNode.Parse(json));using var shell=new HmiShellViewModel(session,options);
  Assert.All(shell.AxisRows.Take(8),row=>Assert.Equal("—",row[1]));
 }
 [Theory]
 [InlineData("null")]
 [InlineData("{\"program_id\":\"secret\",\"source_map\":null}")]
 [InlineData("{\"program_id\":\"secret\",\"source_map\":[{\"File\":42}]}")]
 [InlineData("{\"program_id\":\"secret\",\"source_map\":[{\"File\":\"Only.dat\"}]}")]
 public void MissingSrcNameNeverExposesTransportIdentity(string json)
 {
  var options=Options();using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());Sample(session);
  ReplaceFact(session,"loaded",JsonNode.Parse(json));using var shell=new HmiShellViewModel(session,options);
  shell.Popovers.Open("program");Assert.Equal("—",shell.SelectedProgram);Assert.DoesNotContain("secret",shell.Popovers.Details);
 }
 [Fact] public async Task JogWithoutVirtualEnableDoesNotSendRequest()
 {
  var options=Options();var ipc=new Mock<IIpcClientService>();using var session=new HmiSessionContext(ipc.Object,options,a=>a());Sample(session);
  var jog=new JogHoldController(session.Runtime);await jog.BeginAsync(0,1);
  Assert.False(jog.HasIntent);Assert.DoesNotContain(ipc.Invocations,i=>i.Method.Name=="SendHmiRequestAsync");
 }
}
