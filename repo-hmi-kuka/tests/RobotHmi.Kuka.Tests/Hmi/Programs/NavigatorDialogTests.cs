using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;
using RobotController.Tests.Hmi.Foundation;
namespace RobotController.Tests.Hmi.Programs;
public class NavigatorDialogTests
{
 [Theory][InlineData("Expert",true)][InlineData("Operator",false)]
 public void NewUsesOnlyModuleTemplateAndCreatesOnlyAfterNameConfirmation(string role,bool template)
 {
  var ipc=new Mock<IIpcClientService>();using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"tcp://127.0.0.1:1","tcp://127.0.0.1:2"),a=>a());
  session.State.BeginConnection();session.State.Accept("status",SourceQualityTests.Meta(1),JsonSerializer.SerializeToElement(new {ready=true}),true);
  var facts=new {success=true,hmi_api=1,workspace=RobotController.Tests.Hmi.Workspace.WorkspaceTestData.Json,hmi_meta=SourceQualityTests.Meta(2),driver_name="FirmwareSimulator",role,sim_mode="T1",loaded=new {},loaded_usable=false,run_token="",stop_fence=0,jog_fence=0,jog_moving=false,hold_token="",jog_error="",current_line=0,execution_state="IDLE",phase="UNKNOWN",worker_active=false,active_tool_id="tool0",active_base_id="base0",joints=new double[8],tcp_in_base=new double[6],sample_frame="TCP_IN_BASE",pose_valid=true,model_id="ma2010",tools=new object[0],bases=new object[0]};
  session.State.Accept("hmi",facts.hmi_meta,JsonSerializer.SerializeToElement(facts));
  var vm=new ProgramWorkspaceViewModel(Path.Combine(Path.GetTempPath(),"hmi-dialog-"+Guid.NewGuid().ToString("N")),session.Runtime);
  vm.NewCommand.Execute(null);Assert.Equal(template?"NewTemplate":"New",vm.NavigatorPopup);Assert.Empty(vm.Modules);
  if(template) {vm.ConfirmNavigatorPopupCommand.Execute(null);Assert.Equal("New",vm.NavigatorPopup);Assert.Empty(vm.Modules);}
  vm.OperationName="NEW_JOB";vm.ConfirmNavigatorPopupCommand.Execute(null);Assert.Single(vm.Modules);Assert.Equal("NEW_JOB",vm.Modules[0].Name);Assert.Empty(vm.NavigatorPopup);
 }
}
