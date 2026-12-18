using System.IO;
using System.Security;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Service;

namespace RobotController.Tests.Hmi.Service;

public sealed class ServiceWorkspaceTests
{
    private sealed class Fixture : IDisposable
    {
        public long Now;
        public long Sequence=1;
        public readonly Mock<IIpcClientService> Ipc=new();
        public readonly HmiSessionContext Session;
        public readonly JsonNode Facts;
        public readonly ServiceWorkspaceViewModel Vm;
        public bool ProgramOpen;
        public Fixture()
        {
            Facts=JsonNode.Parse("""{"hmi_meta":{"source_session":"CORE-SIM","context_revision":1},"driver_name":"FirmwareSimulator","role":"Operator","sim_mode":"T1","execution_state":"IDLE","model_id":"ma2010","active_tool_id":"tool1","active_base_id":"base1","active_tool_revision":"t1","active_base_revision":"b1","loaded":null,"worker_active":false,"jog_moving":false,"virtual_enable":false,"tools":[],"bases":[],"station":{"saved_revision":"s1","applied_revision":"s1"}}""")!;
            Session=new(Ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"),a=>a(),new ControllerStateStore(()=>0));
            Session.State.BeginConnection();Accept();
            Vm=new(Session,()=>Now,()=>new DateOnly(2026,11,14),()=>ProgramOpen);
        }
        public void Accept()
        {
            var meta=new HmiMetadata{Schema=1,SourceSession="CORE-SIM",SourceSequence=++Sequence,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
            Session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new{ready=true}),true);
            Session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(Facts));
        }
        public void Login()
        {
            if(!Vm.CredentialConfigured){using var s=Secret("chosen-local-SIM");using var r=Secret("chosen-local-SIM");Assert.True(Vm.SetupSimCredential(s,r));}
            using var p=Secret("chosen-local-SIM");Assert.True(Vm.SubmitLogin(p));Finish();Assert.Equal("Expert",Vm.Role);
        }
        public void Finish()
        {
            var id=Vm.TransactionId;Assert.True(Vm.AcceptSimResponse(id,Vm.ServiceSource));
            if(Vm.TransactionKind=="Backup"){Assert.True(Vm.AdvanceSimPhase(id,"COPYING"));Assert.True(Vm.AdvanceSimPhase(id,"VERIFYING"));}
            Assert.True(Vm.CompleteSimResult(id,Vm.ServiceSource,Vm.SourceSequence+1,true));
        }
        public void Draft(string kind="Basic inspection",string day="2026-11-14")
        {Vm.MaintenanceType=kind;Vm.ServiceDay=day;Vm.Person="SIM technician";Vm.OrderReference="SIM-1201";Vm.Comment="Inspection statement";}
        public void Append(string kind="Basic inspection",string day="2026-11-14")
        {Draft(kind,day);Vm.SaveMaintenanceCommand.Execute(null);Vm.ConfirmCommand.Execute(null);Finish();}
        public void Backup(){Vm.BackupCommand.Execute(null);Vm.ConfirmCommand.Execute(null);Finish();}
        public void Dispose(){Vm.Dispose();Session.Dispose();}
    }
    private static SecureString Secret(string value){var s=new SecureString();foreach(var c in value)s.AppendChar(c);s.MakeReadOnly();return s;}

    [Fact] public void LocalExpertRequiresSetupMatchingResponseAndCompletionWithoutCoreRoleChange()
    {
        using var f=new Fixture();Assert.Equal("Operator",f.Vm.Role);using var p=Secret("chosen-local-SIM");Assert.False(f.Vm.SubmitLogin(p));
        using var repeat=Secret("chosen-local-SIM");Assert.True(f.Vm.SetupSimCredential(p,repeat));Assert.True(f.Vm.SubmitLogin(p));Assert.Equal("Operator",f.Vm.Role);
        Assert.False(f.Vm.AcceptSimResponse("wrong",f.Vm.ServiceSource));Assert.True(f.Vm.AcceptSimResponse(f.Vm.TransactionId,f.Vm.ServiceSource));Assert.Equal("Operator",f.Vm.Role);
        Assert.True(f.Vm.CompleteSimResult(f.Vm.TransactionId,f.Vm.ServiceSource,1,true));Assert.Equal("Expert",f.Vm.Role);Assert.Equal("Operator",f.Facts["role"]!.GetValue<string>());
        f.Ipc.Verify(x=>x.SendHmiRequestAsync(It.IsAny<string>(),It.IsAny<object>(),It.IsAny<CancellationToken>()),Times.Never);
    }
    [Theory][InlineData("Cancel")][InlineData("Default")][InlineData("Idle")][InlineData("AUT")][InlineData("Disconnect")][InlineData("Context")][InlineData("Navigate")]
    public void RevocationFencesLateAuth(string reason)
    {
        using var f=new Fixture();using var p=Secret("chosen-local-SIM");using var r=Secret("chosen-local-SIM");f.Vm.SetupSimCredential(p,r);f.Vm.SubmitLogin(p);
        var id=f.Vm.TransactionId;var source=f.Vm.ServiceSource;f.Vm.AcceptSimResponse(id,source);
        switch(reason){case "Cancel":f.Vm.CancelCommand.Execute(null);break;case "Default":f.Vm.DefaultCommand.Execute(null);break;case "Idle":f.Now=300000;break;case "AUT":f.Facts["sim_mode"]="AUT";f.Accept();break;case "Disconnect":f.Session.Disconnect();break;case "Context":f.Facts["hmi_meta"]!["context_revision"]=2;f.Accept();break;case "Navigate":f.Vm.OpenPage("UI08-MAINTENANCE-R12");break;}
        f.Vm.Refresh();Assert.False(f.Vm.CompleteSimResult(id,source,1,true));Assert.Equal("Operator",f.Vm.Role);
    }
    [Fact] public void PasswordCaseRepeatAndAcceptedChangeRequireRelogin()
    {
        using var f=new Fixture();f.Login();using var old=Secret("CHOSEN-local-SIM");using var goodOld=Secret("chosen-local-SIM");using var next=Secret("next-SIM-value");using var mismatch=Secret("Next-SIM-value");
        Assert.False(f.Vm.SubmitPasswordChange(old,next,next));Assert.False(f.Vm.SubmitPasswordChange(goodOld,next,mismatch));Assert.Equal(1,f.Vm.CredentialRevision);
        Assert.True(f.Vm.SubmitPasswordChange(goodOld,next,next));var id=f.Vm.TransactionId;f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource);Assert.Equal(1,f.Vm.CredentialRevision);
        f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,f.Vm.SourceSequence+1,true);Assert.Equal(2,f.Vm.CredentialRevision);Assert.Equal("Operator",f.Vm.Role);
        Assert.True(f.Vm.SubmitLogin(next));f.Finish();Assert.Equal("Expert",f.Vm.Role);
    }
    [Fact] public void CancellingPasswordReportsUnknownAndCannotComplete()
    {
        using var f=new Fixture();f.Login();using var old=Secret("chosen-local-SIM");using var next=Secret("next-SIM-value");Assert.True(f.Vm.SubmitPasswordChange(old,next,next));var id=f.Vm.TransactionId;
        f.Vm.CancelCommand.Execute(null);Assert.Contains("UNKNOWN",f.Vm.Notice);Assert.Equal("Operator",f.Vm.Role);Assert.False(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,2,true));
    }
    [Theory][InlineData("")][InlineData("2026-11-15")][InlineData("2026-02-30")]
    public void InvalidMaintenanceDateDoesNotRequest(string day)
    {using var f=new Fixture();f.Login();f.Draft(day:day);f.Vm.SaveMaintenanceCommand.Execute(null);Assert.False(f.Vm.DialogOpen);Assert.False(f.Vm.Busy);Assert.Empty(f.Vm.Ledger);}
    [Theory][InlineData("person")][InlineData("order")][InlineData("comment")][InlineData("type")][InlineData("long")]
    public void RequiredBoundedMaintenanceFieldsFailBeforeRequest(string field)
    {using var f=new Fixture();f.Login();f.Draft();switch(field){case "person":f.Vm.Person="";break;case "order":f.Vm.OrderReference="";break;case "comment":f.Vm.Comment="";break;case "type":f.Vm.MaintenanceType="OEM schedule";break;default:f.Vm.Comment=new string('x',241);break;}f.Vm.SaveMaintenanceCommand.Execute(null);Assert.False(f.Vm.DialogOpen);Assert.Empty(f.Vm.Ledger);}
    [Fact] public void MaintenanceConfirmationAckAndNewerReadbackAreSeparateAndIdempotent()
    {
        using var f=new Fixture();f.Login();f.Draft();f.Vm.SaveMaintenanceCommand.Execute(null);Assert.True(f.Vm.DialogOpen);f.Vm.CancelCommand.Execute(null);Assert.Empty(f.Vm.Ledger);
        f.Vm.SaveMaintenanceCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource);Assert.Empty(f.Vm.Ledger);
        Assert.False(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,f.Vm.SourceSequence,true));Assert.True(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,f.Vm.SourceSequence+1,true));Assert.Single(f.Vm.Ledger);Assert.Equal("—",f.Vm.Ledger[0].OperatingHours);
        Assert.False(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,f.Vm.SourceSequence+1,true));f.Vm.SaveMaintenanceCommand.Execute(null);Assert.False(f.Vm.DialogOpen);Assert.Contains("Duplicate",f.Vm.Notice);
    }
    [Theory][InlineData("AUT")][InlineData("RUNNING")][InlineData("stale")][InlineData("disconnect")][InlineData("program")][InlineData("worker")][InlineData("jog")][InlineData("enable")]
    public void UnsafeOrUnknownContextBlocksAndFencesMaintenance(string condition)
    {
        using var f=new Fixture();f.Login();f.Draft();f.Vm.SaveMaintenanceCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;var source=f.Vm.ServiceSource;f.Vm.AcceptSimResponse(id,source);
        switch(condition){case "AUT":f.Facts["sim_mode"]="AUT";break;case "RUNNING":f.Facts["execution_state"]="RUNNING";break;case "stale":f.Session.State.Invalidate("hmi");break;case "disconnect":f.Session.Disconnect();break;case "program":f.ProgramOpen=true;break;case "worker":f.Facts["worker_active"]=true;break;case "jog":f.Facts["jog_moving"]=true;break;case "enable":f.Facts["virtual_enable"]=true;break;}
        if(condition is not ("stale" or "disconnect"))f.Accept();f.Vm.Refresh();Assert.False(f.Vm.CompleteSimResult(id,source,f.Vm.SourceSequence+1,true));Assert.Empty(f.Vm.Ledger);Assert.False(f.Vm.CanMutate);
    }
    [Fact] public void BackupPhasesPinRevisionsAndAppendImmutableRamVersionsOnlyAtFinalResult()
    {
        using var f=new Fixture();f.Login();f.Append();f.Vm.BackupCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;
        Assert.False(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,f.Vm.SourceSequence+1,true));Assert.True(f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource));Assert.Empty(f.Vm.Packages);
        Assert.False(f.Vm.AdvanceSimPhase(id,"VERIFYING"));Assert.True(f.Vm.AdvanceSimPhase(id,"COPYING"));Assert.True(f.Vm.AdvanceSimPhase(id,"VERIFYING"));Assert.True(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,f.Vm.SourceSequence+1,true));
        var first=Assert.Single(f.Vm.Packages);Assert.False(first.Persisted);Assert.Single(first.Ledger);f.Append("Lubrication","2026-11-13");f.Backup();Assert.Equal(2,f.Vm.Packages.Count);Assert.Single(first.Ledger);Assert.NotEqual(first.Id,f.Vm.Packages[1].Id);
    }
    [Fact] public void BackupContextChangeTimeoutAndHideDoNotReplayOrPublish()
    {
        using var f=new Fixture();f.Login();f.Vm.BackupCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;
        f.Vm.HideCommand.Execute(null);Assert.True(f.Vm.Busy);f.Vm.RecentCommand.Execute(null);Assert.Equal(id,f.Vm.TransactionId);
        f.Facts["station"]!["saved_revision"]="s2";f.Accept();f.Vm.Refresh();Assert.False(f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource));Assert.Empty(f.Vm.Packages);
        f.Vm.BackupCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);id=f.Vm.TransactionId;f.Now=31000;f.Vm.Refresh();Assert.False(f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource));Assert.Contains("UNKNOWN",f.Vm.Notice);Assert.Empty(f.Vm.Packages);
    }
    [Theory][InlineData("schema")][InlineData("robot")][InlineData("model")][InlineData("frame")][InlineData("integrity")]
    public void RestoreIncompatiblePackageCannotPreviewOrStage(string mismatch)
    {
        using var f=new Fixture();f.Login();f.Backup();var p=f.Vm.Packages[0];var s=p.Snapshot;
        if(mismatch=="schema")s=s with{Schema=2};if(mismatch=="robot")s=s with{RobotId="another"};if(mismatch=="model")s=s with{ModelId="another"};if(mismatch=="frame")s=s with{FrameConvention="other"};
        f.Vm.SelectedPackage=new ServicePackage("bad",s,p.Ledger,mismatch=="integrity"?"FAIL":"SIM_OK");f.Vm.ValidateRestoreCommand.Execute(null);Assert.False(f.Vm.RestorePreview);Assert.Null(f.Vm.StagedDraft);
    }
    [Fact] public void RestoreStagesDraftPreservesNewerLedgerAndNeverMutatesActiveFacts()
    {
        using var f=new Fixture();f.Login();f.Append();f.Backup();var package=f.Vm.Packages[0];f.Append("Lubrication","2026-11-13");var before=f.Facts.ToJsonString();
        f.Vm.SelectedPackage=package;f.Vm.ValidateRestoreCommand.Execute(null);Assert.True(f.Vm.RestorePreview);f.Vm.StageRestoreCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource);Assert.Null(f.Vm.StagedDraft);
        Assert.True(f.Vm.CompleteSimResult(id,f.Vm.ServiceSource,f.Vm.SourceSequence+1,true));Assert.NotNull(f.Vm.StagedDraft);Assert.False(f.Vm.StagedDraft!.Activated);Assert.False(f.Vm.StagedDraft.Persisted);Assert.Equal(2,f.Vm.Ledger.Count);Assert.Equal(before,f.Facts.ToJsonString());
        f.Vm.ValidateRestoreCommand.Execute(null);f.Vm.StageRestoreCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);f.Finish();Assert.Equal(2,f.Vm.Ledger.Count);
    }
    [Fact] public void MergeAddsMissingOlderIdsAndRejectsConflictsAtomically()
    {
        var recent=new ServiceLedgerRecord("new","Basic inspection",new(2026,11,14),"tech","order","recent","SIM",2);
        var old=new ServiceLedgerRecord("old","Lubrication",new(2026,11,13),"tech","order","old","SIM",1);
        Assert.True(ServiceLedgerMerge.TryMerge([recent],[old],out var merged,out _));Assert.Equal(2,merged.Count);Assert.Contains(recent,merged);
        Assert.True(ServiceLedgerMerge.TryMerge(merged,[old],out var again,out _));Assert.Equal(2,again.Count);
        Assert.False(ServiceLedgerMerge.TryMerge([recent],[old,recent with{Comment="conflict"}],out var rejected,out _));Assert.Empty(rejected);
        Assert.False(ServiceLedgerMerge.TryMerge([recent],[old,recent with{Id="other"}],out rejected,out _));Assert.Empty(rejected);
    }
    [Fact] public void SelectedPackageChangeInvalidatesRestorePreviewAndLateResult()
    {
        using var f=new Fixture();f.Login();f.Backup();f.Vm.SelectedPackage=f.Vm.Packages[0];f.Vm.ValidateRestoreCommand.Execute(null);f.Vm.StageRestoreCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;
        f.Vm.SelectedPackage=null;Assert.False(f.Vm.RestorePreview);Assert.False(f.Vm.AcceptSimResponse(id,f.Vm.ServiceSource));Assert.Null(f.Vm.StagedDraft);
    }
    [Fact] public void HideAuthDialogFencesLateSuccess()
    {
        using var f=new Fixture();using var s=Secret("chosen-local-SIM");using var r=Secret("chosen-local-SIM");f.Vm.SetupSimCredential(s,r);f.Vm.SubmitLogin(s);var id=f.Vm.TransactionId;var source=f.Vm.ServiceSource;
        f.Vm.HideCommand.Execute(null);Assert.False(f.Vm.AcceptSimResponse(id,source));Assert.Equal("Operator",f.Vm.Role);
    }
    [Theory][InlineData("")][InlineData("malformed")][InlineData("[]")]
    public void RestoreMalformedProjectSnapshotFailsBeforeDiff(string json)
    {
        using var f=new Fixture();f.Login();f.Backup();var p=f.Vm.Packages[0];f.Vm.SelectedPackage=new ServicePackage("malformed",p.Snapshot with{ProjectJson=json},[],"SIM_OK");
        f.Vm.ValidateRestoreCommand.Execute(null);Assert.False(f.Vm.RestorePreview);Assert.Null(f.Vm.StagedDraft);
    }
    [Fact] public void RestoreFutureLedgerRecordCannotStage()
    {
        using var f=new Fixture();f.Login();f.Backup();var p=f.Vm.Packages[0];var future=new ServiceLedgerRecord("future","Repair",new(2026,11,15),"tech","order","comment","SIM",1);
        f.Vm.SelectedPackage=new ServicePackage("future",p.Snapshot,[future],"SIM_OK");f.Vm.ValidateRestoreCommand.Execute(null);Assert.False(f.Vm.RestorePreview);
    }
    [Fact] public void InitialCredentialAndLoginDoNotRequireLoadedRobotModel()
    {
        using var f=new Fixture();f.Facts["model_id"]="";f.Accept();using var s=Secret("chosen-local-SIM");using var r=Secret("chosen-local-SIM");Assert.True(f.Vm.SetupSimCredential(s,r));Assert.True(f.Vm.SubmitLogin(s));f.Finish();Assert.Equal("Expert",f.Vm.Role);
        f.Vm.BackupCommand.Execute(null);Assert.False(f.Vm.DialogOpen);Assert.Empty(f.Vm.Packages);
    }    [Fact] public void NavigationAfterIdleCannotRenewExpiredExpert()
    {
        using var f=new Fixture();f.Login();f.Now=300000;f.Vm.OpenPage("UI08-BACKUP-R12");Assert.Equal("Operator",f.Vm.Role);Assert.False(f.Vm.CanMutate);
    }
    [Fact] public void HidingConfirmationCannotBeReplayedByConfirmOrRecent()
    {
        using var f=new Fixture();f.Login();f.Vm.BackupCommand.Execute(null);Assert.True(f.Vm.DialogOpen);f.Vm.HideCommand.Execute(null);f.Vm.RecentCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);Assert.False(f.Vm.Busy);Assert.Empty(f.Vm.Packages);
    }    [Theory][InlineData("open")][InlineData("hide")]
    public void UnsubmittedRestorePreviewIsDiscardedByBackOrMaintenanceNavigation(string action)
    {
        using var f=new Fixture();f.Login();f.Backup();f.Vm.OpenPage("UI08-RESTORE-R12");f.Vm.SelectedPackage=f.Vm.Packages[0];f.Vm.ValidateRestoreCommand.Execute(null);Assert.True(f.Vm.RestorePreview);
        if(action=="open")f.Vm.OpenPage("UI08-MAINTENANCE-R12");else f.Vm.HideCommand.Execute(null);
        Assert.False(f.Vm.RestorePreview);f.Vm.OpenPage("UI08-RESTORE-R12");Assert.False(f.Vm.CanStageRestore);Assert.Empty(f.Vm.Ledger);Assert.Single(f.Vm.Packages);Assert.Null(f.Vm.StagedDraft);
    }
    [Fact] public void LeavePageClearsDialogsHiddenStateAndSignalsTransientSecretClearing()
    {
        using var f=new Fixture();var method=f.Vm.GetType().GetMethod("LeavePage");Assert.NotNull(method);
        var cleared=false;f.Vm.PropertyChanged+=(_,e)=>{if(e.PropertyName=="TransientInputRevision")cleared=true;};
        f.Vm.LoginCommand.Execute(null);Assert.True(f.Vm.DialogOpen);method!.Invoke(f.Vm,null);Assert.False(f.Vm.DialogOpen);Assert.False(f.Vm.Hidden);Assert.True(cleared);
        f.Login();f.Backup();f.Vm.SelectedPackage=f.Vm.Packages[0];f.Vm.ValidateRestoreCommand.Execute(null);Assert.True(f.Vm.RestorePreview);f.Vm.HideCommand.Execute(null);method.Invoke(f.Vm,null);Assert.False(f.Vm.RestorePreview);Assert.False(f.Vm.Hidden);
    }
    [Fact] public void RestoreDiffShowsWhitelistedValuesRevisionsAndAtomicLedgerAddRetainPlan()
    {
        using var f=new Fixture();f.Login();
        f.Facts["tools"]=JsonNode.Parse("""[{"id":"torch","name":"Torch","revision":"tool-old-r1","data":{"tcp":{"x":12,"y":0,"z":160,"rx":0,"ry":0,"rz":0}}}]""");
        f.Facts["bases"]=JsonNode.Parse("""[{"id":"work","name":"Work","revision":"base-old-r1","frame":{"x":5,"y":0,"z":0,"rx":0,"ry":0,"rz":0}}]""");
        f.Facts["station"]=JsonNode.Parse("""{"saved_revision":"station-old-r1","applied_revision":"station-applied","saved":{"policy":"INDEPENDENT","included":["positioner_d500"],"frames":{"positioner_d500":{"root_revision":"root-r1","root":[1,2,3,0,0,0]}}}}""");f.Accept();f.Backup();
        var package=f.Vm.Packages[0];var older=new ServiceLedgerRecord("missing-older-id","Repair",new(2026,11,12),"older technician","older order","old row","FEATURE_SIM:CORE-SIM",1);
        f.Append();var retained=f.Vm.Ledger[0];
        f.Facts["tools"]![0]!["revision"]="tool-current-r2";f.Facts["tools"]![0]!["data"]!["tcp"]!["x"]=99;
        f.Facts["bases"]![0]!["revision"]="base-current-r2";f.Facts["bases"]![0]!["frame"]!["x"]=25;
        f.Facts["station"]!["saved_revision"]="station-current-r2";f.Facts["station"]!["saved"]!["policy"]="TIME_SYNCHRONIZED";f.Accept();
        f.Vm.SelectedPackage=new ServicePackage("older",package.Snapshot with{ProjectJson=package.Snapshot.ProjectJson.TrimEnd('}')+",\"password\":\"must-never-display\"}"},[older],"SIM_OK");
        var before=f.Facts.ToJsonString();f.Vm.ValidateRestoreCommand.Execute(null);Assert.True(f.Vm.RestorePreview);var diff=f.Vm.RestoreDiff;
        Assert.Contains("tool-current-r2",diff);Assert.Contains("tool-old-r1",diff);Assert.Contains("99",diff);Assert.Contains("12",diff);Assert.Contains("base-current-r2",diff);Assert.Contains("base-old-r1",diff);Assert.Contains("station-current-r2",diff);Assert.Contains("station-old-r1",diff);Assert.Contains("TIME_SYNCHRONIZED",diff);Assert.Contains("INDEPENDENT",diff);
        Assert.Contains("ADD missing-older-id",diff);Assert.Contains("RETAIN "+retained.Id,diff);Assert.DoesNotContain("must-never-display",diff);Assert.Equal(before,f.Facts.ToJsonString());Assert.Single(f.Vm.Ledger);Assert.Null(f.Vm.StagedDraft);
    }    [Theory][InlineData("Backup")][InlineData("Restore")]
    public void LeavePagePreservesSubmittedServiceCorrelationWithoutReplay(string kind)
    {
        using var f=new Fixture();f.Login();
        if(kind=="Restore"){f.Backup();f.Vm.SelectedPackage=f.Vm.Packages[0];f.Vm.ValidateRestoreCommand.Execute(null);f.Vm.StageRestoreCommand.Execute(null);}else f.Vm.BackupCommand.Execute(null);
        f.Vm.ConfirmCommand.Execute(null);var id=f.Vm.TransactionId;f.Vm.LeavePage();Assert.True(f.Vm.Busy);Assert.False(f.Vm.DialogOpen);Assert.True(f.Vm.Hidden);Assert.Equal(id,f.Vm.TransactionId);
        f.Vm.RecentCommand.Execute(null);Assert.True(f.Vm.DialogOpen);Assert.False(f.Vm.Hidden);Assert.Equal(id,f.Vm.TransactionId);f.Finish();if(kind=="Restore")Assert.NotNull(f.Vm.StagedDraft);else Assert.Single(f.Vm.Packages);
    }
    [Fact] public void LeavePageFencesSubmittedAuthAndClearsConfirmation()
    {
        using var f=new Fixture();using var p=Secret("chosen-local-SIM");using var r=Secret("chosen-local-SIM");f.Vm.SetupSimCredential(p,r);f.Vm.SubmitLogin(p);var id=f.Vm.TransactionId;var source=f.Vm.ServiceSource;f.Vm.LeavePage();Assert.False(f.Vm.AcceptSimResponse(id,source));Assert.Equal("Operator",f.Vm.Role);
        f.Login();f.Vm.BackupCommand.Execute(null);f.Vm.LeavePage();f.Vm.ConfirmCommand.Execute(null);Assert.False(f.Vm.Busy);Assert.Empty(f.Vm.Packages);
    }
    [Fact] public void RestoreComparisonBoundsLargeValuesAndLeafCountWithExplicitOmission()
    {
        using var f=new Fixture();f.Login();f.Backup();var package=f.Vm.Packages[0];
        var json=JsonNode.Parse(package.Snapshot.ProjectJson)!;var values=new JsonArray();for(var i=0;i<400;i++)values.Add(new JsonObject{["id"]="tool-"+i,["name"]=new string('z',2000),["revision"]="r"+i,["data"]=new JsonObject{["tcp"]=new JsonObject{["x"]=i}}});json["tools"]=values;
        f.Vm.SelectedPackage=new ServicePackage("large",package.Snapshot with{ProjectJson=json.ToJsonString()},[],"SIM_OK");f.Vm.ValidateRestoreCommand.Execute(null);Assert.True(f.Vm.RestorePreview);Assert.True(f.Vm.RestoreDiff.Length<100000);Assert.Contains("display limit",f.Vm.RestoreDiff);Assert.Contains("truncated",f.Vm.RestoreDiff);Assert.Null(f.Vm.StagedDraft);
    }    [Fact] public void RestoreComparisonDeduplicatesIdenticalIncomingRecordIdsLikeAtomicMerge()
    {
        using var f=new Fixture();f.Login();f.Append();f.Backup();var package=f.Vm.Packages[0];var row=f.Vm.Ledger[0];
        var older=new ServiceLedgerRecord("older-identical","Repair",new(2026,11,12),"tech","order","older statement","SIM",1);
        f.Vm.SelectedPackage=new ServicePackage("duplicate-identical",package.Snapshot,[row,row,older,older],"SIM_OK");
        f.Vm.ValidateRestoreCommand.Execute(null);Assert.True(f.Vm.RestorePreview);var diff=f.Vm.RestoreDiff;
        Assert.Equal(1,diff.Split("RETAIN "+row.Id,StringSplitOptions.None).Length-1);
        Assert.Equal(1,diff.Split("ADD "+older.Id,StringSplitOptions.None).Length-1);
        f.Vm.StageRestoreCommand.Execute(null);f.Vm.ConfirmCommand.Execute(null);f.Finish();Assert.Equal(2,f.Vm.Ledger.Count);Assert.NotNull(f.Vm.StagedDraft);
    }}





