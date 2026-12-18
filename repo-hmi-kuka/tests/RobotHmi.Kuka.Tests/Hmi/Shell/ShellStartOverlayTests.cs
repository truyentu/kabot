using System.IO;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
namespace RobotController.Tests.Hmi.Shell;
public class ShellStartOverlayTests
{
 [Fact] public async Task MenuAndAllProgramOverlaysBlockShellStartAndDoNotReplay()
 {
  var ipc=new Mock<IIpcClientService>();var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"shell-overlay-"+Guid.NewGuid().ToString("N")),"a","b");
  using var session=new HmiSessionContext(ipc.Object,options,a=>a());using var shell=new HmiShellViewModel(session,options);
  Assert.True(shell.StartSurfaceClear);
  shell.Menu.Open();Assert.False(shell.StartSurfaceClear);await shell.StartT1Async();shell.Menu.Close();
  foreach(var popup in new[]{"New","Dirty","Properties"}) {shell.Programs.NavigatorPopup=popup;Assert.False(shell.StartSurfaceClear);Assert.False(shell.CanHoldStartT1);await shell.StartT1Async();shell.Programs.CancelNavigatorPopupCommand.Execute(null);}
  shell.Programs.FormOpen=true;Assert.False(shell.StartSurfaceClear);shell.Programs.FormOpen=false;
  shell.Programs.PointFramesOpen=true;Assert.False(shell.StartSurfaceClear);shell.Programs.PointFramesOpen=false;
  shell.Programs.TouchUpPending=true;Assert.False(shell.StartSurfaceClear);shell.Programs.TouchUpPending=false;
  shell.Programs.ResetPending=true;Assert.False(shell.StartSurfaceClear);shell.Programs.ResetPending=false;
  shell.TopbarCommand.Execute("identity");Assert.False(shell.StartSurfaceClear);await shell.StartT1Async();shell.ClosePopupCommand.Execute(null);
  shell.NavigateCommand.Execute("UI04-RUNMODE-R07");Assert.False(shell.StartSurfaceClear);await shell.StartT1Async();
  shell.NavigateCommand.Execute("UI04-EXECUTION-FLOW-R07");
  Assert.True(shell.StartSurfaceClear);Assert.DoesNotContain(ipc.Invocations,i=>i.Method.Name=="SendHmiRequestAsync");
 }
}
