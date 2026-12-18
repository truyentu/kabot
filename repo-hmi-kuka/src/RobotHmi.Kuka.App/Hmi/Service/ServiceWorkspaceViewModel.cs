using System.Collections.ObjectModel;
using System.Diagnostics;
using System.Globalization;
using System.Security;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Service;

/// <summary>R12 FEATURE_SIM service in RAM. Does not send service, role, motion or activation operations to core.</summary>
public sealed partial class ServiceWorkspaceViewModel : ObservableObject,IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly Func<long> _clock;
    private readonly Func<DateOnly> _today;
    private readonly Func<bool> _programOpen;
    private readonly Func<ServiceProjectSnapshot> _snapshot;
    private readonly RamSimCredential _credential=new();
    private readonly ObservableCollection<ServiceLedgerRecord> _ledger=[];
    private readonly ObservableCollection<ServicePackage> _packages=[];
    private long _epoch,_lastActivity,_ledgerRevision;
    private string? _observedContext;
    private bool _disposed,_refreshing;
    private Pending? _pending;
    private Confirmation? _confirmation;
    private ServicePackage? _previewPackage;
    private string? _previewContext;
    private long _previewLedger;
    private ServiceProjectSnapshot? _previewProject;
    private byte[]? _nextDigest;
    private sealed record Confirmation(string Kind,string Context,long Ledger,ServiceProjectSnapshot Project,ServiceLedgerRecord? Record,ServicePackage? Package);
    private sealed class Pending(string id,string source,long epoch,long deadline,Confirmation confirmation,bool credentialValid)
    {
        public string Id {get;}=id;
        public string Source {get;}=source;
        public long Epoch {get;}=epoch;
        public long Deadline {get;}=deadline;
        public Confirmation Confirmation {get;}=confirmation;
        public bool CredentialValid {get;}=credentialValid;
        public string Phase {get;set;}="REQUESTED";
    }
    [ObservableProperty] private string _page="UI08-USERS-R12",_role="Operator",_notice="FEATURE_SIM RAM · configure an initial local SIM credential explicitly. Core role is independent.";
    [ObservableProperty] private string _dialog="",_transactionId="",_transactionKind="",_transactionPage="",_phase="IDLE";
    [ObservableProperty] private bool _busy,_restorePreview,_hidden;
    [ObservableProperty] private string _maintenanceType="Basic inspection",_serviceDay="",_person="",_orderReference="",_comment="";
    [ObservableProperty] private ServicePackage? _selectedPackage;
    [ObservableProperty] private ServiceStagedDraft? _stagedDraft;
    public ReadOnlyObservableCollection<ServiceLedgerRecord> Ledger {get;}
    public ReadOnlyObservableCollection<ServicePackage> Packages {get;}
    public IReadOnlyList<string> MaintenanceTypes {get;}=["Basic inspection","Lubrication","Repair"];
    public IReadOnlyList<ServiceLedgerGroup> LedgerGroups=>MaintenanceTypes.Select(k=>new ServiceLedgerGroup(k,Array.AsReadOnly(_ledger.Where(r=>r.Kind==k).ToArray()))).ToArray();
    public long SourceSequence {get;private set;}
    public int CredentialRevision {get;private set;}
    public bool CredentialConfigured=>_credential.Configured;
    public string ServiceSource=>"FEATURE_SIM:"+(_session.State.SourceSession??"OFFLINE");
    public bool DialogOpen=>Dialog.Length>0;
    public long TransientInputRevision {get;private set;}
    public bool ShowUsers=>Page=="UI08-USERS-R12";
    public bool ShowMaintenance=>Page=="UI08-MAINTENANCE-R12";
    public bool ShowBackup=>Page=="UI08-BACKUP-R12";
    public bool ShowRestore=>Page=="UI08-RESTORE-R12";
    public bool ShowLogin=>Dialog=="Login";
    public bool ShowSetup=>Dialog=="Setup";
    public bool ShowPassword=>Dialog=="Password";
    public bool ShowConfirmation=>Dialog=="Confirm";
    public bool ShowTransaction=>Dialog=="Transaction";
    [ObservableProperty] private int _maintenanceTabIndex,_backupTabIndex;
    public sealed record FooterAction(string Caption,System.Windows.Input.ICommand Command,object? Parameter=null,bool Enabled=true);
    private (string Page,bool Save,bool Mutate,bool Busy,bool Dialog)? _footerKey;
    private IReadOnlyList<FooterAction> _footerActions=[];
    public IReadOnlyList<FooterAction> FooterActions
    {
        get
        {
            var key=(Page,CanSaveMaintenance,CanMutate,Busy,DialogOpen);
            if(_footerKey==key)return _footerActions;
            _footerKey=key;
            return _footerActions=ShowMaintenance?
        [new("Save",SaveMaintenanceCommand,Enabled:CanSaveMaintenance),new("Overview",MaintenanceOverviewCommand),new("User group",NavigateCommand,"UI08-USERS-R12",!Busy && !DialogOpen),new("Backup Manager",NavigateCommand,"UI08-BACKUP-R12",!Busy && !DialogOpen),new("Close",CloseCommand)]:ShowBackup?
        [new("Back up",BackupCommand,Enabled:CanMutate),new("Configuration",BackupConfigurationCommand),new("Restore from…",NavigateCommand,"UI08-RESTORE-R12",!Busy && !DialogOpen),new("User group",NavigateCommand,"UI08-USERS-R12",!Busy && !DialogOpen),new("Close",CloseCommand)]:
        [new("User group",NavigateCommand,"UI08-USERS-R12",!Busy && !DialogOpen),new("Maintenance",NavigateCommand,"UI08-MAINTENANCE-R12",!Busy && !DialogOpen),new("Backup Manager",NavigateCommand,"UI08-BACKUP-R12",!Busy && !DialogOpen),new("Restore",NavigateCommand,"UI08-RESTORE-R12",!Busy && !DialogOpen),new("Close",CloseCommand)];
        }
    }
    public string DialogTitle=>ShowTransaction?$"{TransactionKind} · {Phase}":ShowConfirmation?$"{_confirmation?.Kind} · Confirm":ShowSetup?"Initial local SIM setup":ShowLogin?"User group · Log-on":ShowPassword?"User group · Password":Title;
    public string OwnerTitle=>ShowBackup?"Backup configuration / Manager · SIM":Title;
    [RelayCommand] private void MaintenanceOverview()=>MaintenanceTabIndex=1;
    [RelayCommand] private void BackupConfiguration()=>BackupTabIndex=0;
    public string Title=>ShowUsers?"User group":ShowMaintenance?"Maintenance handbook":ShowBackup?"Backup Manager":"Restore from… / project data";
    public string ContextText=>$"FEATURE_SIM RAM inside CORE_SIM · {Role} · {(CoreReady?"T1 / IDLE / fresh":"UNKNOWN / blocked")} · persisted:false";
    public string PermissionText=>"Operator: inspect metadata. Local service Expert: record / backup / stage under fresh T1/IDLE guards.\nUser / Administrator: deferred. Safety recovery / maintenance: unsupported.\nNo safety, drive or physical mode authority.";
    public string DueText=>"Operating hours: — · Due: UNKNOWN · recording is an operator statement; no physical condition cleared.";
    public string CoverageText=>"RAM snapshots: fresh core Tool/Base and station data. Programs/recipe adapters unavailable. No credentials, safety, I/O, OS, firmware, RDC or KOP. No file/USB/network/retention.";
    public string UnsupportedReason=>"Unavailable: no automatic backup, durable destination, USB/network, retention/deletion, credentials or signal mapping adapter. Signals: UNKNOWN.";
    public IReadOnlyList<ServiceConfirmationRow> ConfirmationRows=>_confirmation?.Record is {} r?
        Array.AsReadOnly(new ServiceConfirmationRow[]{new("Type",r.Kind),new("Person",r.Person),new("Service day",r.Date),new("Order",r.OrderReference),new("Comment",r.Comment)}):Array.Empty<ServiceConfirmationRow>();
    public bool ShowMaintenanceConfirmation=>ShowConfirmation && _confirmation?.Record!=null;
    public bool ShowGeneralConfirmation=>ShowConfirmation && _confirmation?.Record==null;
    public IReadOnlyList<ServiceComparisonRow> RestoreComparisonRows=>_previewPackage is {} p && _previewProject is {} current?ServiceRestoreComparison.Rows(current,p):Array.Empty<ServiceComparisonRow>();
    public string ConfirmationText=>_confirmation is {} c?$"{c.Kind} · project {Short(c.Project.ProjectRevision)} / ledger {c.Ledger}\n{(c.Record is {} r?$"{r.Kind} · {r.Date}\n{r.Person} · {r.OrderReference}\n{r.Comment}":c.Package?.Caption??"Append a new immutable RAM version.")}\nNo activation or persistence.":"";
    public string TransactionText=>$"{TransactionKind} · {Phase}\nRequest {Short(TransactionId)} · source {ServiceSource}\nACK ≠ completion. Copying / verifying / final readback are explicit injected SIM phases. No percentage supplied.";
    public string NextSimCaption=>Phase switch {"REQUESTED"=>"SIM inject ACK","ACCEPTED" when TransactionKind=="Backup"=>"SIM COPYING","COPYING"=>"SIM VERIFYING",_=>"SIM final readback"};
    public string RestoreDiff=>_previewPackage is {} p && _previewProject is {} current?
        ServiceRestoreComparison.Describe(current,p,_ledger):"Select a RAM package, then validate schema / robot / model / frame / integrity fixture.";
    public string StagedText=>StagedDraft is {} s?$"Staged {s.PackageId} · activated:false · persisted:false":"No staged project draft";
    public bool CanSaveMaintenance=>CanMutate && MaintenanceTabIndex==0;
    partial void OnMaintenanceTabIndexChanged(int value)
    {OnPropertyChanged(nameof(CanSaveMaintenance));OnPropertyChanged(nameof(FooterActions));}
    public bool CanMutate=>!_disposed && CoreReady && Role=="Expert" && !Busy && !DialogOpen;
    public bool CanAuth=>!_disposed && CoreReady && !Busy;
    public bool CanPassword=>CanAuth && Role=="Expert" && CredentialConfigured;
    public bool CanValidateRestore=>CanMutate && SelectedPackage!=null;
    public bool CanStageRestore=>CanMutate && PreviewCurrent;
    private static string Short(string value)=>value[..Math.Min(12,value.Length)];

    public ServiceWorkspaceViewModel(HmiSessionContext session,Func<long>? monotonicMs=null,Func<DateOnly>? today=null,Func<bool>? programOpen=null,Func<ServiceProjectSnapshot>? projectSnapshot=null)
    {
        _session=session;_clock=monotonicMs??(()=>Environment.TickCount64);_today=today??(()=>DateOnly.FromDateTime(DateTime.Today));_programOpen=programOpen??(()=>false);_snapshot=projectSnapshot??CaptureProject;
        Ledger=new(_ledger);Packages=new(_packages);ServiceDay=_today().ToString("yyyy-MM-dd");_lastActivity=_clock();_observedContext=Context;
        _session.Changed+=Refresh;_session.State.Changed+=Refresh;_session.Runtime.Changed+=Refresh;Refresh();
    }
    private bool CoreReady
    {
        get
        {
            if(!_session.Runtime.Fresh || _programOpen() || _session.Runtime.Facts is not {} f)return false;
            try{var bk=f.TryGetProperty("backend_kind",out var bEl)&&bEl.ValueKind==JsonValueKind.String?bEl.GetString():null;return KukaBackendAndAxisProjection.ResolveBackendKind(f.GetProperty("driver_name").GetString(),bk)!=null && f.GetProperty("sim_mode").GetString()=="T1" && f.GetProperty("execution_state").GetString()=="IDLE" &&
                f.GetProperty("loaded").ValueKind==JsonValueKind.Null && !f.GetProperty("worker_active").GetBoolean() && !f.GetProperty("jog_moving").GetBoolean() && !f.GetProperty("virtual_enable").GetBoolean();}
            catch(Exception ex) when(ex is KeyNotFoundException or InvalidOperationException){return false;}
        }
    }
    private string? Context
    {get{try{return _session.Runtime.CaptureContext;}catch(Exception ex) when(ex is KeyNotFoundException or InvalidOperationException){return null;}}}
    private ServiceProjectSnapshot CaptureProject()
    {
        var f=_session.Runtime.Facts??throw new InvalidOperationException("No fresh core facts");
        var data=new SortedDictionary<string,JsonElement>(StringComparer.Ordinal);
        foreach(var key in new[]{"tools","bases","station","active_tool_id","active_base_id","active_tool_revision","active_base_revision"})if(f.TryGetProperty(key,out var v))data[key]=v.Clone();
        var json=JsonSerializer.Serialize(data);var model=f.TryGetProperty("model_id",out var m)?m.GetString()??"":"";
        return new(1,"SIM-R1",model,"XYZ_mm_ABC_deg_RzRyRx",Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(json))),json,CoverageText);
    }
    private bool TryProject(out ServiceProjectSnapshot snapshot,bool requireModel=true)
    {
        try{snapshot=_snapshot();if(snapshot.Schema!=1 || (requireModel && string.IsNullOrWhiteSpace(snapshot.ModelId)) || string.IsNullOrWhiteSpace(snapshot.RobotId) || string.IsNullOrWhiteSpace(snapshot.FrameConvention) || string.IsNullOrWhiteSpace(snapshot.ProjectRevision) || string.IsNullOrWhiteSpace(snapshot.ProjectJson))throw new InvalidOperationException();return true;}
        catch{snapshot=null!;Notice="Snapshot UNKNOWN · load a SIM robot model and obtain fresh project readback.";return false;}
    }
    public void Refresh()
    {
        if(_disposed || _refreshing)return;_refreshing=true;
        try
        {
            var context=Context;
            if(!CoreReady || context==null || context!=_observedContext || _clock()-_lastActivity>=300000)
            {if(Role!="Operator" || Busy || DialogOpen || RestorePreview)Revoke("Role/context expired · UNKNOWN; explicit fresh readback and login required.");}
            _observedContext=context;
            if(_pending is {} p && (_clock()>p.Deadline || !PinsCurrent(p.Confirmation)))InvalidatePending("Transaction outcome UNKNOWN · context/revisions/timeout changed; no replay.");
            if(RestorePreview && !PreviewCurrent){ClearPreview();Notice="Restore preview invalidated · package/context/revisions changed.";}
            Notify();
        }
        finally{_refreshing=false;}
    }
    public void OpenPage(string screenId)
    {
        Refresh();
        if(screenId is not ("UI08-USERS-R12" or "UI08-MAINTENANCE-R12" or "UI08-BACKUP-R12" or "UI08-RESTORE-R12"))return;
        if(Busy && TransactionKind is "Login" or "Password")Revoke("Authentication closed · outcome UNKNOWN; no late elevation.");
        else if(Busy){Hidden=true;Dialog="";}
        else {Hidden=false;Dialog="";}
        if(!Busy)ClearPreview();
        ClearTransientInputs();_confirmation=null;Page=screenId;Touch();Notify();
    }
    /// <summary>Leaves service presentation without cancelling a submitted backup/restore or replaying it on return.</summary>
    public void LeavePage()
    {
        Refresh();
        if(Busy && TransactionKind is "Login" or "Password")Revoke("Authentication closed · outcome UNKNOWN; no late elevation.");
        Dialog="";Hidden=Busy;_confirmation=null;
        if(!Busy)ClearPreview();
        ClearTransientInputs();Notify();
    }
    private void ClearTransientInputs(){TransientInputRevision++;OnPropertyChanged(nameof(TransientInputRevision));}
    private void Touch()=>_lastActivity=_clock();
    private void ClearDigest(){if(_nextDigest!=null)CryptographicOperations.ZeroMemory(_nextDigest);_nextDigest=null;}
    private void ClearPreview(){RestorePreview=false;_previewPackage=null;_previewContext=null;_previewProject=null;}
    private void Revoke(string reason)
    {Role="Operator";_epoch++;_pending=null;Busy=false;Dialog="";_confirmation=null;ClearDigest();ClearPreview();Phase="UNKNOWN";Notice=reason;Notify();}
    private void InvalidatePending(string reason)
    {_epoch++;_pending=null;Busy=false;Dialog="";_confirmation=null;ClearDigest();Phase="UNKNOWN";Notice=reason;Notify();}
    public bool SetupSimCredential(SecureString password,SecureString repeat)
    {
        Refresh();if(!CanAuth || CredentialConfigured || password.Length<1 || password.Length>240 || !_credential.Equal(password,repeat)){Notice="Initial SIM setup requires matching nonempty masked inputs (max 240).";return false;}
        var digest=_credential.Derive(password);try{_credential.SetDigest(digest);}finally{CryptographicOperations.ZeroMemory(digest);}
        CredentialRevision=1;Dialog="";Touch();Notice="Initial local SIM credential configured in RAM · not core authentication.";Notify();return true;
    }
    public bool SubmitLogin(SecureString password,string requestedRole="Expert")
    {
        Refresh();if(!CanAuth || !CredentialConfigured || requestedRole!="Expert" || password.Length is <1 or >240){Notice="Explicit initial SIM setup and supported Expert group required.";return false;}
        var valid=_credential.Matches(password);Role="Operator";
        return Begin("Login",null,null,valid);
    }
    public bool SubmitPasswordChange(SecureString oldPassword,SecureString newPassword,SecureString repeated)
    {
        Refresh();if(!CanPassword || newPassword.Length is <1 or >240 || !_credential.Matches(oldPassword) || !_credential.Equal(newPassword,repeated)){Notice="Case-sensitive old password and exact new/repeat required (1–240).";return false;}
        ClearDigest();_nextDigest=_credential.Derive(newPassword);if(Begin("Password",null,null,true))return true;ClearDigest();return false;
    }
    private bool Begin(string kind,ServiceLedgerRecord? record,ServicePackage? package,bool credentialValid=true,Confirmation? frozen=null)
    {
        if(!CoreReady || Busy || Context is not {} context || !TryProject(out var project,kind is not ("Login" or "Password")))return false;
        var c=frozen??new(kind,context,_ledgerRevision,project,record,package);
        if(!PinsCurrent(c))return false;
        _pending=new(Guid.NewGuid().ToString("N"),ServiceSource,_epoch,_clock()+30000,c,credentialValid);TransactionId=_pending.Id;TransactionKind=kind;
        TransactionPage=kind switch {"Backup"=>"UI08-BACKUP-R12","Restore"=>"UI08-RESTORE-R12","Maintenance"=>"UI08-MAINTENANCE-R12",_=>"UI08-USERS-R12"};
        Phase="REQUESTED";Busy=true;Dialog="Transaction";Hidden=false;_confirmation=null;Touch();Notice="Request submitted · ACK and final readback remain separate.";Notify();return true;
    }
    private bool PinsCurrent(Confirmation c)=>CoreReady && c.Context==Context && c.Ledger==_ledgerRevision && TryProject(out var current,c.Kind is not ("Login" or "Password")) && current==c.Project &&
        (c.Kind is "Login" or "Password" || Role=="Expert") && (c.Package==null || ReferenceEquals(c.Package,SelectedPackage));
    private bool PendingCurrent(string requestId,string? source=null)
    {Refresh();return _pending is {} p && p.Id==requestId && p.Epoch==_epoch && (source==null || source==p.Source) && PinsCurrent(p.Confirmation);}
    public bool AcceptSimResponse(string requestId,string source)
    {
        if(!PendingCurrent(requestId,source) || _pending!.Phase!="REQUESTED")return false;
        _pending.Phase="ACCEPTED";Phase="ACCEPTED";Notice="SIM ACK accepted · no record/package/draft/role published.";Notify();return true;
    }
    public bool AdvanceSimPhase(string requestId,string phase)
    {
        if(!PendingCurrent(requestId) || _pending!.Confirmation.Kind!="Backup" || !((_pending.Phase=="ACCEPTED" && phase=="COPYING") || (_pending.Phase=="COPYING" && phase=="VERIFYING")))return false;
        _pending.Phase=phase;Phase=phase;Notify();return true;
    }
    public bool CompleteSimResult(string requestId,string source,long sourceSequence,bool success,string integrityFixture="SIM_OK")
    {
        if(!PendingCurrent(requestId,source) || sourceSequence<=SourceSequence || sourceSequence>9007199254740991 || _pending!.Phase!=(_pending.Confirmation.Kind=="Backup"?"VERIFYING":"ACCEPTED"))return false;
        var p=_pending;var c=p.Confirmation;
        if(!success || !p.CredentialValid || integrityFixture!="SIM_OK")
        {InvalidatePending("SIM result rejected · confirmed data unchanged.");Phase="REJECTED";return true;}
        if(c.Kind=="Restore")
        {
            var reason="Missing package";
            if(c.Package==null || !Compatible(c.Package,c.Project,out reason) || !ServiceLedgerMerge.TryMerge(_ledger,c.Package.Ledger,out var merged,out reason))
            {InvalidatePending("Restore rejected atomically · "+reason);return false;}
            if(!merged.SequenceEqual(_ledger)){_ledger.Clear();foreach(var row in merged)_ledger.Add(row);_ledgerRevision++;}
            StagedDraft=new(c.Package.Id,c.Package.Snapshot);
        }
        else if(c.Kind=="Maintenance")
        {
            var row=c.Record! with{SourceSession=source,Sequence=sourceSequence};
            if(!ServiceLedgerMerge.TryMerge(_ledger,[row],out var merged,out var reason)){InvalidatePending(reason);return false;}
            _ledger.Clear();foreach(var r in merged)_ledger.Add(r);_ledgerRevision++;
        }
        else if(c.Kind=="Backup")_packages.Add(new($"B{_packages.Count+1:000}",c.Project,_ledger,"SIM_OK"));
        else if(c.Kind=="Login")Role="Expert";
        else if(c.Kind=="Password")
        {if(_nextDigest==null)return false;_credential.SetDigest(_nextDigest);CredentialRevision++;Role="Operator";_epoch++;ClearDigest();}
        SourceSequence=sourceSequence;_pending=null;Busy=false;Dialog="";Phase="COMPLETE";ClearPreview();Touch();Notice=c.Kind=="Restore"?"SIM draft staged · activated:false / persisted:false; ledger merge atomic.":c.Kind=="Password"?"SIM credential change confirmed · Operator; relogin required.":"Matching final SIM readback confirmed · RAM only / persisted:false.";Notify();return true;
    }
    private bool ValidDraft(out ServiceLedgerRecord record)
    {
        record=null!;
        if(!MaintenanceTypes.Contains(MaintenanceType) || new[]{Person,OrderReference,Comment}.Any(s=>string.IsNullOrWhiteSpace(s) || s.Length>240) || !DateOnly.TryParseExact(ServiceDay,"yyyy-MM-dd",CultureInfo.InvariantCulture,DateTimeStyles.None,out var day) || day>_today())
        {Notice="Required type/person/date/order/comment · max 240 chars · valid nonfuture yyyy-MM-dd.";return false;}
        if(_ledger.Any(r=>r.Kind==MaintenanceType && r.Day==day)){Notice="Duplicate maintenance type/service day · record not requested.";return false;}
        record=new(Guid.NewGuid().ToString("N"),MaintenanceType,day,Person.Trim(),OrderReference.Trim(),Comment.Trim(),ServiceSource,SourceSequence+1);return true;
    }
    private void Prepare(string kind,ServiceLedgerRecord? record=null,ServicePackage? package=null)
    {
        Refresh();if(!CanMutate || Context is not {} context || !TryProject(out var project))return;
        _confirmation=new(kind,context,_ledgerRevision,project,record,package);Dialog="Confirm";Touch();Notify();
    }
        private static bool ValidProjectData(ServiceProjectSnapshot snapshot)
    {
        if(string.IsNullOrWhiteSpace(snapshot.ProjectRevision))return false;
        try{using var document=JsonDocument.Parse(snapshot.ProjectJson);return document.RootElement.ValueKind==JsonValueKind.Object;}
        catch(JsonException){return false;}
    }
    private bool Compatible(ServicePackage package,ServiceProjectSnapshot current,out string reason)
    {
        var p=package.Snapshot;
        reason=!ValidProjectData(p)?"Malformed project snapshot":package.Ledger.Any(r=>r.Day==default || r.Day>_today() || !MaintenanceTypes.Contains(r.Kind))?"Invalid/future maintenance record":p.Schema!=1?"Schema mismatch":p.RobotId!=current.RobotId?"Robot mismatch":p.ModelId!=current.ModelId?"Model mismatch":p.FrameConvention!=current.FrameConvention?"Frame convention mismatch":package.IntegrityFixture!="SIM_OK"?"Integrity fixture mismatch":"";
        return reason.Length==0;
    }
    private bool PreviewCurrent=>RestorePreview && SelectedPackage!=null && ReferenceEquals(SelectedPackage,_previewPackage) && _previewContext==Context && _previewLedger==_ledgerRevision && CoreReady && Role=="Expert" && TryProject(out var current) && current==_previewProject;
    partial void OnSelectedPackageChanged(ServicePackage? value)
    {if(_previewPackage!=null && !ReferenceEquals(value,_previewPackage)){ClearPreview();if(Busy && TransactionKind=="Restore")InvalidatePending("Restore package changed · outcome UNKNOWN.");}Notify();}
    [RelayCommand] private void Login(){Refresh();if(CanAuth){Dialog=CredentialConfigured?"Login":"Setup";Touch();Notify();}}
    [RelayCommand] private void Password(){Refresh();if(CanPassword){Dialog="Password";Touch();Notify();}}
    [RelayCommand] private void Default()=>Revoke("Default · local Operator; all pending correlations invalidated.");
    [RelayCommand] private void ExpireIdle()=>Revoke("Injected idle300s · local Operator; no physical mode change.");
    [RelayCommand] private void Activity(){Refresh();Touch();Notify();}
    [RelayCommand] private void SaveMaintenance(){Refresh();if(CanSaveMaintenance && ValidDraft(out var record))Prepare("Maintenance",record);Notify();}
    [RelayCommand] private void Backup()=>Prepare("Backup");
    [RelayCommand] private void ValidateRestore()
    {
        Refresh();ClearPreview();if(!CanMutate || SelectedPackage is not {} package || !TryProject(out var project))return;
        if(!Compatible(package,project,out var reason) || !ServiceLedgerMerge.TryMerge(_ledger,package.Ledger,out _,out reason)){Notice="Restore blocked · "+reason;Notify();return;}
        _previewPackage=package;_previewContext=Context;_previewProject=project;_previewLedger=_ledgerRevision;RestorePreview=true;Touch();Notice="Compatibility fixture validated · inspect diff before staging.";Notify();
    }
    [RelayCommand] private void StageRestore(){Refresh();if(CanStageRestore)Prepare("Restore",package:SelectedPackage);}
    [RelayCommand] private void Confirm()
    {
        Refresh();if(Dialog!="Confirm" || _confirmation is not {} c || !PinsCurrent(c)){Dialog="";_confirmation=null;Notice="Confirmation invalidated · context/revisions changed.";Notify();return;}
        if(c.Kind=="Maintenance" && (!ValidDraft(out var current) || c.Record! with{Id=current.Id}!=current)){Dialog="";_confirmation=null;Notice="Maintenance form changed · review confirmation again.";Notify();return;}
        Begin(c.Kind,c.Record,c.Package,frozen:c);
    }
    [RelayCommand] private void Cancel()
    {
        if(Busy){if(TransactionKind is "Login" or "Password")Revoke("Authentication cancelled · outcome UNKNOWN, no rollback claim.");else InvalidatePending("Cancelled local correlation · outcome UNKNOWN; no rollback claim.");}
        else {Dialog="";_confirmation=null;ClearPreview();Notice="No / Cancel · RAM records, packages and staged draft unchanged.";}
        Touch();Notify();
    }
    [RelayCommand] private void Hide()
    {
        if(Busy && TransactionKind is "Login" or "Password"){Revoke("Authentication closed · outcome UNKNOWN; no late elevation.");ClearTransientInputs();return;}
        if(!Busy){_confirmation=null;ClearPreview();}
        Hidden=true;Dialog="";ClearTransientInputs();Notify();
    }
    [RelayCommand] private void Close(){Hide();NavigationRequested?.Invoke("close");}
    [RelayCommand] private void Recent(){Hidden=false;if(Busy)Dialog="Transaction";Notify();}
    [RelayCommand] private async Task Readback(){await _session.Runtime.SyncAsync();Refresh();}
    [RelayCommand] private void SimNext()
    {
        var id=TransactionId;
        if(Phase=="REQUESTED")AcceptSimResponse(id,ServiceSource);
        else if(TransactionKind=="Backup" && Phase=="ACCEPTED")AdvanceSimPhase(id,"COPYING");
        else if(Phase=="COPYING")AdvanceSimPhase(id,"VERIFYING");
        else CompleteSimResult(id,ServiceSource,SourceSequence+1,true);
    }
    [RelayCommand] private void SimReject()=>CompleteSimResult(TransactionId,ServiceSource,SourceSequence+1,false);
    [RelayCommand] private void Navigate(string id)
    {
        if(Busy || DialogOpen)return;
        if(NavigationRequested is {} navigate)navigate(id);else OpenPage(id);
    }
    public event Action<string>? NavigationRequested;
    private void Notify()
    {
        foreach(var p in new[]{nameof(FooterActions),nameof(DialogTitle),nameof(OwnerTitle),nameof(DialogOpen),nameof(ShowUsers),nameof(ShowMaintenance),nameof(ShowBackup),nameof(ShowRestore),nameof(ShowLogin),nameof(ShowSetup),nameof(ShowPassword),nameof(ShowConfirmation),nameof(ShowTransaction),nameof(Title),nameof(ContextText),nameof(CredentialConfigured),nameof(CredentialRevision),nameof(CanSaveMaintenance),nameof(CanMutate),nameof(CanAuth),nameof(CanPassword),nameof(CanValidateRestore),nameof(CanStageRestore),nameof(ConfirmationRows),nameof(ShowMaintenanceConfirmation),nameof(ShowGeneralConfirmation),nameof(RestoreComparisonRows),nameof(ConfirmationText),nameof(TransactionText),nameof(NextSimCaption),nameof(RestoreDiff),nameof(StagedText),nameof(SourceSequence),nameof(ServiceSource),nameof(LedgerGroups)})OnPropertyChanged(p);
    }
    public void Dispose()
    {
        if(_disposed)return;_disposed=true;_session.Changed-=Refresh;_session.State.Changed-=Refresh;_session.Runtime.Changed-=Refresh;_epoch++;_pending=null;ClearDigest();_credential.Dispose();Role="Operator";Busy=false;Dialog="";
    }
}




