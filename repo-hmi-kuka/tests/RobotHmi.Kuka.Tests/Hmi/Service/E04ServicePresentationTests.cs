using System.IO;
using System.Security;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Service;

namespace RobotController.Tests.Hmi.Service;

public sealed class E04ServicePresentationTests
{
    private sealed class Fixture : IDisposable
    {
        public HmiSessionContext Session { get; }
        public ServiceWorkspaceViewModel Vm { get; }
        public ServiceProjectSnapshot Project=new(1,"SIM-R1","ma2010","XYZ_mm_ABC_deg_RzRyRx","r-current","{}","SIM");
        public Fixture()
        {
            Session=new(new Mock<IIpcClientService>().Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"),a=>a(),new ControllerStateStore(()=>0));
            Session.State.BeginConnection();
            var metadata=new HmiMetadata{Schema=1,SourceSession="CORE-SIM",SourceSequence=1,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
            Session.State.Accept("status",metadata,JsonSerializer.SerializeToElement(new{ready=true}),true);
            Session.State.Accept("hmi",metadata,JsonSerializer.Deserialize<JsonElement>("""{"hmi_meta":{"source_session":"CORE-SIM","context_revision":1},"driver_name":"FirmwareSimulator","role":"Operator","sim_mode":"T1","execution_state":"IDLE","model_id":"ma2010","active_tool_id":"tool1","active_base_id":"base1","active_tool_revision":"t1","active_base_revision":"b1","loaded":null,"worker_active":false,"jog_moving":false,"virtual_enable":false,"tools":[],"bases":[],"station":{}}"""));
            Vm=new(Session,()=>0,()=>new DateOnly(2026,11,14),projectSnapshot:()=>Project);
        }
        public void Login()
        {
            using var secret=new SecureString();foreach(var c in "chosen-local-SIM")secret.AppendChar(c);
            Assert.True(Vm.SetupSimCredential(secret,secret));Assert.True(Vm.SubmitLogin(secret));
            Assert.True(Vm.AcceptSimResponse(Vm.TransactionId,Vm.ServiceSource));
            Assert.True(Vm.CompleteSimResult(Vm.TransactionId,Vm.ServiceSource,1,true));
        }
        public void Dispose(){Vm.Dispose();Session.Dispose();}
    }

    [Fact] public void MaintenanceFooterOpensOverviewWithoutChangingOwnerOrSubmittingRecord()
    {
        using var f=new Fixture();f.Vm.OpenPage("UI08-MAINTENANCE-R12");
        var overview=f.Vm.FooterActions.Single(a=>a.Caption=="Overview");overview.Command.Execute(overview.Parameter);
        Assert.Equal(1,f.Vm.MaintenanceTabIndex);Assert.Equal("UI08-MAINTENANCE-R12",f.Vm.Page);
        Assert.False(f.Vm.Busy);Assert.Empty(f.Vm.Ledger);
        var save=f.Vm.FooterActions.Single(a=>a.Caption=="Save");Assert.False(save.Enabled);
        save.Command.Execute(save.Parameter);Assert.False(f.Vm.DialogOpen);
    }
    [Fact] public void OverviewDisablesSaveAndDirectCommandCannotSubmitValidExpertDraft()
    {
        using var f=new Fixture();f.Login();f.Vm.OpenPage("UI08-MAINTENANCE-R12");
        f.Vm.Person="SIM technician";f.Vm.OrderReference="SIM-1";f.Vm.Comment="Inspected in SIM";
        var changes=new List<string?>();f.Vm.PropertyChanged+=(_,e)=>changes.Add(e.PropertyName);
        f.Vm.MaintenanceOverviewCommand.Execute(null);
        Assert.False(f.Vm.FooterActions.Single(a=>a.Caption=="Save").Enabled);
        f.Vm.SaveMaintenanceCommand.Execute(null);
        Assert.False(f.Vm.DialogOpen);Assert.False(f.Vm.Busy);Assert.Empty(f.Vm.Ledger);
        Assert.Contains(nameof(f.Vm.FooterActions),changes);
        f.Vm.MaintenanceTabIndex=0;
        Assert.True(f.Vm.FooterActions.Single(a=>a.Caption=="Save").Enabled);
        f.Vm.SaveMaintenanceCommand.Execute(null);Assert.True(f.Vm.ShowConfirmation);
    }
    [Fact] public void RepeatedRefreshRetainsFooterButtonsUntilOwnerOrEligibilityChanges()
    {
        using var f=new Fixture();f.Login();f.Vm.OpenPage("UI08-MAINTENANCE-R12");
        var actions=f.Vm.FooterActions;var overview=actions.Single(a=>a.Caption=="Overview");
        for(var i=0;i<5;i++){f.Vm.Refresh();Assert.Same(actions,f.Vm.FooterActions);Assert.Same(overview,f.Vm.FooterActions.Single(a=>a.Caption=="Overview"));}
        overview.Command.Execute(overview.Parameter);
        Assert.False(f.Vm.FooterActions.Single(a=>a.Caption=="Save").Enabled);
        Assert.NotSame(actions,f.Vm.FooterActions);
    }
    [Fact] public void MaintenanceConfirmationRowsStayPinnedWhenDraftChanges()
    {
        using var f=new Fixture();f.Login();f.Vm.OpenPage("UI08-MAINTENANCE-R12");
        f.Vm.Person="SIM technician";f.Vm.OrderReference="SIM-1";f.Vm.Comment="Original statement";
        f.Vm.SaveMaintenanceCommand.Execute(null);
        var rows=f.Vm.ConfirmationRows;Assert.Equal(5,rows.Count);
        f.Vm.Person="Changed";f.Vm.Comment="Changed";
        Assert.Equal("SIM technician",f.Vm.ConfirmationRows.Single(r=>r.Label=="Person").Value);
        Assert.Equal("Original statement",rows.Single(r=>r.Label=="Comment").Value);
        f.Vm.ConfirmCommand.Execute(null);Assert.False(f.Vm.Busy);Assert.Empty(f.Vm.Ledger);
    }
    [Fact] public void RestoreRowsAreBoundedWhitelistedAndPinnedToComparedSnapshots()
    {
        using var f=new Fixture();f.Login();
        f.Project=f.Project with {ProjectRevision="r-backup",ProjectJson="""{"active_tool_id":"tool-old","station":{"revision":"s-old"},"unknown":"omit","password":"omit"}"""};
        f.Vm.BackupCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);
        var id=f.Vm.TransactionId;Assert.True(f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource));Assert.True(f.Vm.AdvanceSimPhase(id,"COPYING"));Assert.True(f.Vm.AdvanceSimPhase(id,"VERIFYING"));Assert.True(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,2,true));
        f.Project=f.Project with {ProjectRevision="r-current",ProjectJson=JsonSerializer.Serialize(new {active_tool_id="tool-current",station=new {revision="s-current",values=Enumerable.Range(0,400).ToArray(),note=new string('x',500)},unknown="omit",secret="omit"})};
        f.Vm.OpenPage("UI08-RESTORE-R12");f.Vm.SelectedPackage=f.Vm.Packages.Single();f.Vm.ValidateRestoreCommand.Execute(null);
        var rows=f.Vm.RestoreComparisonRows;
        Assert.Equal("r-current",rows.Single(r=>r.Data=="Project revision").Current);
        Assert.Equal("r-backup",rows.Single(r=>r.Data=="Project revision").Proposed);
        Assert.Equal(new[]{"Program","Frames","Station","Recipe","Project revision"},rows.Select(r=>r.Data));
        Assert.Contains("tool-current",rows.Single(r=>r.Data=="Frames").Current);
        Assert.Contains("tool-old",rows.Single(r=>r.Data=="Frames").Proposed);
        Assert.Contains("Unavailable",rows.Single(r=>r.Data=="Program").Proposed);
        Assert.Contains("Unavailable",rows.Single(r=>r.Data=="Recipe").Proposed);
        Assert.All(rows,r=>{Assert.True(r.Current.Length<=260);Assert.True(r.Proposed.Length<=260);});
        Assert.DoesNotContain(rows,r=>r.Data.Contains("unknown") || r.Data.Contains("secret") || r.Data.Contains("password"));
        Assert.Contains("display limit reached",f.Vm.RestoreDiff);
        f.Project=f.Project with {ProjectRevision="changed",ProjectJson="{}"};
        Assert.Equal(rows,f.Vm.RestoreComparisonRows);Assert.Contains("Maintenance merge plan",f.Vm.RestoreDiff);
        f.Vm.Refresh();Assert.Empty(f.Vm.RestoreComparisonRows);Assert.False(f.Vm.CanStageRestore);
    }
    [Fact] public void BackupFooterBlocksOwnerChangeWhilePendingAndConfigurationReturnsToFirstTab()
    {
        using var f=new Fixture();f.Login();f.Vm.OpenPage("UI08-BACKUP-R12");
        var backup=f.Vm.FooterActions.Single(a=>a.Caption=="Back up");backup.Command.Execute(backup.Parameter);
        Assert.True(f.Vm.ShowConfirmation);Assert.Equal("Backup · Confirm",f.Vm.DialogTitle);
        f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;
        Assert.True(f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource));Assert.True(f.Vm.AdvanceSimPhase(id,"COPYING"));
        Assert.Equal("Backup · COPYING",f.Vm.DialogTitle);
        f.Vm.BackupTabIndex=1;var configuration=f.Vm.FooterActions.Single(a=>a.Caption=="Configuration");configuration.Command.Execute(configuration.Parameter);
        Assert.Equal(0,f.Vm.BackupTabIndex);Assert.Equal(id,f.Vm.TransactionId);Assert.Equal("COPYING",f.Vm.Phase);
        var restore=f.Vm.FooterActions.Single(a=>a.Caption=="Restore from…");restore.Command.Execute(restore.Parameter);
        Assert.Equal("UI08-BACKUP-R12",f.Vm.Page);Assert.True(f.Vm.Busy);Assert.True(f.Vm.DialogOpen);Assert.False(restore.Enabled);
        f.Vm.HideCommand.Execute(null);Assert.False(f.Vm.DialogOpen);
        f.Vm.RecentCommand.Execute(null);Assert.Equal("Backup · COPYING",f.Vm.DialogTitle);
        Assert.Equal(id,f.Vm.TransactionId);Assert.Empty(f.Vm.Packages);
    }
}
