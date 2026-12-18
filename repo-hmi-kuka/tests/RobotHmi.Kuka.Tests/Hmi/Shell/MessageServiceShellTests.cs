using System.IO;
using System.Security;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Diagnostics;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
namespace RobotController.Tests.Hmi.Shell;
public class MessageServiceShellTests
{
 private sealed class F:IDisposable
 {
  public Mock<IIpcClientService> Ipc=new();public HmiSessionContext Session;public HmiShellViewModel Shell;
  public F()
  {
   var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"message-service-"+Guid.NewGuid().ToString("N")),"a","b");
   Session=new(Ipc.Object,options,a=>a(),new(()=>0));ActiveFramePresentationTests.Seed(Session);
   var facts=JsonNode.Parse(Session.Runtime.Facts!.Value.GetRawText())!;facts["driver_name"]="FirmwareSimulator";
   Session.State.Accept("hmi",new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=2,ContextRevision=1,CapabilityRevision=1,Quality="VALID"},JsonSerializer.SerializeToElement(facts));
   var sample=MessageLogTests.Sample() with{Metadata=MessageLogTests.Sample().Metadata! with{SourceSession="SIM"},Events=MessageLogTests.Sample().Events!.Select(e=>e with{Id="SIM:"+e.Sequence,Session="SIM"}).ToArray()};
   Ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).ReturnsAsync(IpcMessage.Create("HMI_SIM",JsonSerializer.SerializeToElement(sample)));
   Shell=new(Session,options);
  }
  public void Dispose()=>Shell.Dispose();
 }
 [Fact]public void AllNewOwnersNavigateWithoutDispatchOrCoreRoleChange()
 {using var f=new F();foreach(var route in new[]{"UI08-MESSAGES-R11","UI08-LOG-R11","UI08-USERS-R12","UI08-MAINTENANCE-R12","UI08-BACKUP-R12","UI08-RESTORE-R12"}){f.Shell.NavigateCommand.Execute(route);Assert.Equal(route,f.Shell.Screen);}Assert.Equal("Operator",f.Shell.Service.Role);Assert.DoesNotContain(f.Ipc.Invocations,i=>i.Method.Name=="SendHmiRequestAsync");}
 [Fact]public async Task ExportPreviewBlocksRouterAndStartUntilExplicitClose()
 {using var f=new F();f.Shell.NavigateCommand.Execute("UI08-LOG-R11");await f.Shell.Messages.RefreshCommand.ExecuteAsync(null);f.Shell.Messages.ExportCommand.Execute(null);Assert.False(f.Shell.StartSurfaceClear);f.Shell.NavigateCommand.Execute("UI08-DIAGNOSTICS-R11");Assert.Equal("UI08-LOG-R11",f.Shell.Screen);f.Shell.Messages.ClosePreviewCommand.Execute(null);f.Shell.NavigateCommand.Execute("UI08-DIAGNOSTICS-R11");Assert.Equal("UI08-DIAGNOSTICS-R11",f.Shell.Screen);}
 [Fact]public void AuthenticationDialogBlocksShellNavigationUntilCancel()
 {using var f=new F();f.Shell.NavigateCommand.Execute("UI08-USERS-R12");f.Shell.Service.LoginCommand.Execute(null);Assert.True(f.Shell.Service.DialogOpen);Assert.False(f.Shell.MessageCommandsAvailable);f.Shell.NavigateCommand.Execute("UI08-LOG-R11");Assert.Equal("UI08-USERS-R12",f.Shell.Screen);Assert.False(f.Shell.StartSurfaceClear);f.Shell.Service.CancelCommand.Execute(null);f.Shell.NavigateCommand.Execute("UI08-LOG-R11");Assert.Equal("UI08-LOG-R11",f.Shell.Screen);Assert.False(f.Shell.Service.DialogOpen);}
 [Fact]public void RailReadOnlyCountersCanBeHostedWithoutTwoWayBindingException()
 {
  ShellLayoutTests.OnSta(()=>
  {
   using var f=new F();var view=new ShellChromeView{DataContext=f.Shell};
   view.Measure(new System.Windows.Size(597,750));view.Arrange(new System.Windows.Rect(0,0,597,750));view.UpdateLayout();view.DataContext=null;
  });
 }

 private static void CloseService(F f)
 {var close=f.Shell.Service.FooterActions.Single(a=>a.Caption=="Close");close.Command.Execute(close.Parameter);}
 private static void Login(F f)
 {
  using var secret=new SecureString();foreach(var c in "local-SIM-only")secret.AppendChar(c);
  Assert.True(f.Shell.Service.SetupSimCredential(secret,secret));Assert.True(f.Shell.Service.SubmitLogin(secret));Finish(f);
 }
 private static void Finish(F f)
 {
  var v=f.Shell.Service;var id=v.TransactionId;Assert.True(v.AcceptSimResponse(id,v.ServiceSource));
  if(v.TransactionKind=="Backup"){Assert.True(v.AdvanceSimPhase(id,"COPYING"));Assert.True(v.AdvanceSimPhase(id,"VERIFYING"));}
  Assert.True(v.CompleteSimResult(id,v.ServiceSource,v.SourceSequence+1,true));
 }
 [Theory][InlineData("USERS")][InlineData("MAINTENANCE")][InlineData("BACKUP")][InlineData("RESTORE")]
 public void ServiceCloseReturnsPriorContextWithoutDispatch(string owner)
 {
  using var f=new F();var origin=new HmiRouteContext("UI08-LOG-R11","retained-row",17,9);
  f.Shell.Router.Navigate(origin);f.Shell.NavigateCommand.Execute("UI08-"+owner+"-R12");CloseService(f);
  Assert.Equal(origin,f.Shell.Router.Current);Assert.False(f.Shell.Service.DialogOpen);
  Assert.DoesNotContain(f.Ipc.Invocations,i=>i.Method.Name=="SendHmiRequestAsync");
 }
 [Fact]public void CloseDiscardsUnsubmittedConfirmationAndRestorePreview()
 {
  using var f=new F();Login(f);f.Shell.NavigateCommand.Execute("UI08-BACKUP-R12");
  f.Shell.Service.BackupCommand.Execute(null);Assert.True(f.Shell.Service.ShowConfirmation);CloseService(f);
  Assert.Equal("UI03-NAVIGATOR-R05",f.Shell.Screen);Assert.False(f.Shell.Service.Busy);Assert.Empty(f.Shell.Service.Packages);
  f.Shell.NavigateCommand.Execute("UI08-BACKUP-R12");f.Shell.Service.BackupCommand.Execute(null);f.Shell.Service.ConfirmCommand.Execute(null);Finish(f);
  f.Shell.NavigateCommand.Execute("UI08-RESTORE-R12");f.Shell.Service.SelectedPackage=f.Shell.Service.Packages.Single();f.Shell.Service.ValidateRestoreCommand.Execute(null);
  Assert.True(f.Shell.Service.RestorePreview);CloseService(f);Assert.False(f.Shell.Service.RestorePreview);Assert.Null(f.Shell.Service.StagedDraft);
 }
 [Theory][InlineData("Login")][InlineData("Password")]
 public void CloseFencesSubmittedAuthenticationAndReturnsOrigin(string kind)
 {
  using var f=new F();if(kind=="Password")Login(f);
  using var p=new SecureString();foreach(var c in "local-SIM-only")p.AppendChar(c);
  using var next=new SecureString();foreach(var c in "next-SIM-only")next.AppendChar(c);
  if(!f.Shell.Service.CredentialConfigured)Assert.True(f.Shell.Service.SetupSimCredential(p,p));
  f.Shell.NavigateCommand.Execute("UI08-USERS-R12");
  Assert.True(kind=="Login"?f.Shell.Service.SubmitLogin(p):f.Shell.Service.SubmitPasswordChange(p,next,next));
  var id=f.Shell.Service.TransactionId;var revision=f.Shell.Service.CredentialRevision;CloseService(f);
  Assert.Equal("UI03-NAVIGATOR-R05",f.Shell.Screen);Assert.Equal("Operator",f.Shell.Service.Role);Assert.Equal("UNKNOWN",f.Shell.Service.Phase);
  Assert.False(f.Shell.Service.AcceptSimResponse(id,f.Shell.Service.ServiceSource));Assert.False(f.Shell.Service.CompleteSimResult(id,f.Shell.Service.ServiceSource,99,true));
  Assert.Equal(revision,f.Shell.Service.CredentialRevision);
 }
 [Theory][InlineData("Backup")][InlineData("Restore")][InlineData("Maintenance")]
 public void PendingCloseAndExactRecentRetainTransactionWithoutOpeningGeneralNavigation(string kind)
 {
  using var f=new F();Login(f);var v=f.Shell.Service;
  if(kind=="Restore"){v.BackupCommand.Execute(null);v.ConfirmCommand.Execute(null);Finish(f);}
  f.Shell.NavigateCommand.Execute("UI08-USERS-R12"); // A service origin must not replace the pending owner's identity.
  var owner="UI08-"+kind.ToUpperInvariant()+"-R12";f.Shell.NavigateCommand.Execute(owner);
  if(kind=="Backup")v.BackupCommand.Execute(null);
  else if(kind=="Restore"){v.SelectedPackage=v.Packages.Single();v.ValidateRestoreCommand.Execute(null);v.StageRestoreCommand.Execute(null);}
  else {v.Person="SIM";v.OrderReference="E04";v.Comment="SIM statement";v.SaveMaintenanceCommand.Execute(null);}
  v.ConfirmCommand.Execute(null);Assert.True(v.Busy);var id=v.TransactionId;var count=v.Packages.Count;
  Assert.True(v.AcceptSimResponse(id,v.ServiceSource));if(kind=="Backup")Assert.True(v.AdvanceSimPhase(id,"COPYING"));var phase=v.Phase;
  CloseService(f);Assert.Equal("UI08-USERS-R12",f.Shell.Screen);Assert.True(v.Hidden);Assert.False(v.DialogOpen);Assert.True(v.Busy);Assert.False(f.Shell.StartSurfaceClear);
  f.Shell.NavigateCommand.Execute("UI08-LOG-R11");Assert.Equal("UI08-USERS-R12",f.Shell.Screen);
  Assert.False(f.Shell.Router.Navigate(new("UI08-DIAGNOSTICS-R11")));
  f.Shell.NavigateCommand.Execute(owner);Assert.Equal(owner,f.Shell.Screen);Assert.Equal(owner,v.Page);Assert.True(v.ShowTransaction);Assert.False(v.Hidden);
  Assert.Equal(id,v.TransactionId);Assert.Equal(phase,v.Phase);Assert.Equal(count,v.Packages.Count);Assert.Empty(v.Ledger);Assert.Null(v.StagedDraft);
  Assert.DoesNotContain(f.Ipc.Invocations,i=>i.Method.Name=="SendHmiRequestAsync");
  if(kind=="Backup")Assert.True(v.AdvanceSimPhase(id,"VERIFYING"));
  Assert.True(v.CompleteSimResult(id,v.ServiceSource,v.SourceSequence+1,true));
  Assert.Equal(count+(kind=="Backup"?1:0),v.Packages.Count);Assert.Equal(kind=="Maintenance"?1:0,v.Ledger.Count);
  Assert.Equal(kind=="Restore",v.StagedDraft!=null);Assert.False(v.CompleteSimResult(id,v.ServiceSource,v.SourceSequence+1,true));
 }
 [Fact]public void PendingFooterCannotChangePageWhenShellRouteIsBlockedAndHideRemainsLocal()
 {
  using var f=new F();Login(f);f.Shell.NavigateCommand.Execute("UI08-BACKUP-R12");var v=f.Shell.Service;
  v.BackupCommand.Execute(null);v.ConfirmCommand.Execute(null);var id=v.TransactionId;
  v.HideCommand.Execute(null);Assert.Equal("UI08-BACKUP-R12",f.Shell.Screen);Assert.True(v.Hidden);Assert.False(v.DialogOpen);
  var restore=v.FooterActions.Single(a=>a.Caption=="Restore from…");restore.Command.Execute(restore.Parameter);
  Assert.Equal("UI08-BACKUP-R12",v.Page);Assert.Equal(f.Shell.Screen,v.Page);Assert.Equal(id,v.TransactionId);
  f.Shell.NavigateCommand.Execute("UI08-BACKUP-R12");Assert.True(v.ShowTransaction);Assert.False(v.Hidden);
 }
}
