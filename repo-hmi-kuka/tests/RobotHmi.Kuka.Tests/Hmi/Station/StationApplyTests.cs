using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Station;
using RobotController.UI.Hmi.Programs;
using CommunityToolkit.Mvvm.Input;
namespace RobotController.Tests.Hmi.Station;
public partial class StationApplyTests
{
    private sealed class Fixture : IDisposable
    {
        public readonly Mock<IIpcClientService> Ipc=new();
        public readonly HmiSessionContext Session;
        public readonly JsonNode Facts;
        public readonly List<string> Operations=[];
        public TaskCompletionSource<IpcMessage?>? Pending;
        private long _seq=1;
        public Fixture()
        {
            var frame=new{root_parent="WORLD",root=new double[6],root_revision="root1",offset_parent="EXTERNAL_FLANGE",offset=(double[]?)null,offset_valid=false};
            var saved=new{schema=1,station_id="CELL_SIM_01",version=1,catalog_revision="catalog",included=Array.Empty<string>(),policy="INDEPENDENT",unit_id="",frames=new Dictionary<string,object>{{"positioner_d500",frame}}};
            Facts=JsonNode.Parse(JsonSerializer.Serialize(new{success=true,hmi_api=1,workspace=RobotController.Tests.Hmi.Workspace.WorkspaceTestData.Json,hmi_meta=Meta(),driver_name="FirmwareSimulator",role="Expert",sim_mode="T1",loaded=(object?)null,loaded_usable=false,worker_active=false,jog_moving=false,pose_valid=true,virtual_enable=false,execution_state="IDLE",run_token="",hold_token="",jog_error="",phase="NONE",sample_frame="TCP_IN_BASE",stop_fence=0,jog_fence=0,current_line=0,model_id="ma2010",active_tool_id="tool_default",active_base_id="world",active_tool_revision="tool",active_base_revision="base",joints=new double[8],tcp_in_base=new double[6],tools=Array.Empty<object>(),bases=Array.Empty<object>(),
                station=new{adapter="CONFIG_SIM",catalog_revision="catalog",error="",saved_revision="saved1",applied_revision="saved1",saved,applied=saved,last_selected_binding=(object?)null,execution_ready=true,units=new[]{new{id="positioner_d500",name="D500",type="positioner_2axis",registry_active=false,config_supported=true,axes=new[]{new{slot=6,name="E1",type="rotary",unit="deg",min=-135,max=135},new{slot=7,name="E2",type="rotary",unit="deg",min=-360,max=360}}}}}}))!;
            Ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns((string _,object payload,CancellationToken ct)=>{
                var op=JsonSerializer.SerializeToElement(payload).GetProperty("op").GetString()!;Operations.Add(op);
                if(op=="STATION_SAVE" && Pending!=null)return Pending.Task;
                Facts["hmi_meta"]!["source_seq"]=(long)++_seq;
                return Task.FromResult<IpcMessage?>(new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(Facts)});
            });
            // Unit scenarios control source validity explicitly; filesystem/JIT time
            // must not consume the production 500ms telemetry freshness budget.
            Session=new(Ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"),a=>a(),new ControllerStateStore(()=>0));
            Session.State.BeginConnection();Session.State.Accept("status",Meta(),JsonSerializer.SerializeToElement(new{ready=true}),true);Accept();
        }
        private HmiMetadata Meta()=>new(){Schema=1,SourceSession="SIM",SourceSequence=_seq,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
        public void Accept(){++_seq;Facts["hmi_meta"]!["source_seq"]=(long)_seq;Session.State.Accept("hmi",Meta(),JsonSerializer.SerializeToElement(Facts));}
        public void Dispose()=>Session.Dispose();
    }
    [Fact] public void InclusionIsDraftOnlyAndCancelNoYesPreserveConfirmed()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);
        Assert.True(vm.CanBegin);vm.ToggleIncludeCommand.Execute(null);Assert.True(vm.Editing);Assert.True(vm.CanSave);Assert.Equal("saved1",vm.SavedRevision);Assert.Equal("saved1",vm.AppliedRevision);
        vm.CancelCommand.Execute(null);vm.KeepCommand.Execute(null);Assert.True(vm.Editing);
        vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);Assert.False(vm.Editing);Assert.Equal("saved1",vm.SavedRevision);Assert.Empty(f.Operations);
    }
    [Fact] public void MissingContextRetainsLockedDraftAndFreshnessNeverUnlocks()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.ToggleIncludeCommand.Execute(null);
        f.Session.State.Invalidate("hmi");vm.Refresh();Assert.True(vm.Editing);Assert.True(vm.DraftInvalidated);Assert.False(vm.CanSave);
        f.Accept();vm.Refresh();Assert.True(f.Session.Runtime.Fresh);Assert.False(vm.CanSave);Assert.True(vm.DraftInvalidated);
        vm.CancelCommand.Execute(null);vm.KeepCommand.Execute(null);Assert.True(vm.Editing);vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);Assert.True(vm.CanBegin);
    }
    [Theory][InlineData(false)][InlineData(true)]
    public async Task LostOrMismatchedSaveAckGivesUnknownWithoutReplay(bool mismatched)
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.ToggleIncludeCommand.Execute(null);f.Pending=new();
        var save=vm.SaveCommand.ExecuteAsync(null);Assert.True(vm.Busy);Assert.False(vm.CanSave);vm.CancelCommand.Execute(null);Assert.False(vm.DiscardPending);
        f.Facts["station"]!["saved_revision"]="remote-committed";f.Accept();vm.Refresh();Assert.Equal("saved1",vm.SavedRevision);
        f.Pending.SetResult(mismatched?new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=true,saved_revision="other"})}:null);
        await save;Assert.True(vm.NeedsReadback);Assert.True(vm.Editing);Assert.True(vm.DraftInvalidated);Assert.Equal("saved1",vm.SavedRevision);Assert.False(vm.CanApply);
        vm.SaveCommand.Execute(null);Assert.Single(f.Operations.Where(o=>o=="STATION_SAVE"));
        await vm.ReadbackCommand.ExecuteAsync(null);Assert.False(vm.NeedsReadback);Assert.True(vm.DraftInvalidated);Assert.False(vm.CanSave);Assert.Equal("remote-committed",vm.SavedRevision);
    }
    [Fact] public void OpeningProgramLocksAnExistingStationDraft()
    {
        using var f=new Fixture();bool open=false;using var vm=new StationWorkspaceViewModel(f.Session.Runtime,()=>open);vm.ToggleIncludeCommand.Execute(null);open=true;vm.Refresh();Assert.True(vm.DraftInvalidated);Assert.False(vm.CanSave);open=false;vm.Refresh();Assert.False(vm.CanSave);
    }
    [Fact] public void UnavailableGroupNeverFallsBackToRobotOrChangesPolicy()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.SelectedGroup="positioner_d500";vm.Refresh();Assert.False(vm.GroupAvailable);Assert.False(vm.RobotGroup);Assert.Equal("positioner_d500",vm.SelectedGroup);Assert.Equal("INDEPENDENT",vm.Policy);Assert.Empty(f.Operations);
    }
    [Fact] public void EditingNumericAfterPreviewRequiresReviewAgain()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.OpenPage("Root");vm.NextCommand.Execute(null);Assert.True(vm.CanSave);vm.X="123";Assert.False(vm.CanSave);Assert.False(vm.Preview);
    }
    [Fact] public void ExternalGroupRailUsesAppliedGroupMappingRatherThanInspectedUnit()
    {
        using var f=new Fixture();f.Facts["station"]!["applied"]!["included"]=new JsonArray("positioner_d500");f.Accept();
        using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.SelectedGroup="positioner_d500";
        vm.SelectedUnit=new StationUnit("turntable_1","Turntable","turntable",false,true,[new(6,"E1","rotary","deg",-180,180)]);
        var property=vm.GetType().GetProperty("GroupAxes");Assert.NotNull(property);
        var axes=Assert.IsAssignableFrom<IEnumerable<StationAxis>>(property!.GetValue(vm));Assert.Equal(new[]{6,7},axes.Select(a=>a.Slot));
        vm.SelectedGroup="Robot";Assert.Empty(Assert.IsAssignableFrom<IEnumerable<StationAxis>>(property.GetValue(vm)));
        vm.SelectedGroup="turntable_1";Assert.Empty(Assert.IsAssignableFrom<IEnumerable<StationAxis>>(property.GetValue(vm)));
    }
    [Fact] public void CloseCleanDeselectedProgramReleasesStationOpenGate()
    {
        using var f=new Fixture();var root=Path.Combine(AppContext.BaseDirectory,"station-close-"+Guid.NewGuid().ToString("N"));var store=new ProgramPairStore(root);
        var pair=store.Create("Demo","DEF Demo()\nEND","DEFDAT Demo\nENDDAT");var programs=new ProgramWorkspaceViewModel(root,f.Session.Runtime){Document=new(pair)};
        using var vm=new StationWorkspaceViewModel(f.Session.Runtime,()=>programs.Document!=null);Assert.False(vm.CanBegin);
        var property=programs.GetType().GetProperty("CloseCommand");Assert.NotNull(property);var command=(IRelayCommand)property!.GetValue(programs)!;
        Assert.True(command.CanExecute(null));command.Execute(null);Assert.Null(programs.Document);vm.Refresh();Assert.True(vm.CanBegin);Assert.Equal(pair,store.Read(pair.ModuleId));
    }
    [Fact] public void DirtyCloseCancelRetainsDraftAndDiscardKeepsSavedPair()
    {
        using var f=new Fixture();var root=Path.Combine(AppContext.BaseDirectory,"station-close-"+Guid.NewGuid().ToString("N"));var store=new ProgramPairStore(root);
        var pair=store.Create("Demo","DEF Demo()\nEND","DEFDAT Demo\nENDDAT");var programs=new ProgramWorkspaceViewModel(root,f.Session.Runtime){Document=new(pair)};programs.Document.EditSource("raw draft");
        var property=programs.GetType().GetProperty("CloseCommand");Assert.NotNull(property);var command=(IRelayCommand)property!.GetValue(programs)!;
        command.Execute(null);Assert.Equal("Dirty",programs.NavigatorPopup);programs.ResolveDirtyCommand.Execute("Cancel");Assert.Equal("raw draft",programs.Document!.Source);
        command.Execute(null);programs.ResolveDirtyCommand.Execute("Discard");Assert.Null(programs.Document);Assert.Equal(pair,store.Read(pair.ModuleId));
    }
    [Theory][InlineData(false)][InlineData(true)]
    public async Task DiscardAfterContextLossOrReadbackClearsObsoleteDraftNotice(bool readback)
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);
        vm.ToggleIncludeCommand.Execute(null);f.Session.State.Invalidate("hmi");vm.Refresh();
        f.Accept();vm.Refresh();Assert.True(vm.DraftInvalidated);
        if(readback)await vm.ReadbackCommand.ExecuteAsync(null);
        var lockedNotice=vm.DisplayNotice;vm.CancelCommand.Execute(null);vm.KeepCommand.Execute(null);
        Assert.True(vm.Editing);Assert.Equal(lockedNotice,vm.DisplayNotice);
        vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);
        Assert.False(vm.Editing);Assert.False(vm.DraftInvalidated);Assert.True(vm.CanBegin);
        Assert.Contains("Discarded local draft",vm.DisplayNotice);
        Assert.Equal("saved1",vm.SavedRevision);Assert.Equal("saved1",vm.AppliedRevision);
        Assert.DoesNotContain(f.Operations,x=>x.StartsWith("STATION_"));
    }
    [Fact] public async Task OfflineAndReadbackWithoutDraftDoNotClaimLockedDraft()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);
        f.Session.State.Invalidate("hmi");vm.Refresh();Assert.Contains("UNKNOWN",vm.DisplayNotice);
        Assert.DoesNotContain("draft",vm.DisplayNotice,StringComparison.OrdinalIgnoreCase);
        f.Accept();await vm.ReadbackCommand.ExecuteAsync(null);
        Assert.DoesNotContain("Draft đã khóa",vm.DisplayNotice);Assert.False(vm.Editing);
    }
    [Theory][InlineData("Root","WORLD")][InlineData("Offset","external FLANGE")]
    public void NumericEnterAndReviewShowExactSavedAndPinnedRoot(string page,string parent)
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.OpenPage(page);
        Assert.Contains("positioner_d500",vm.NumericReference);Assert.Contains(parent,vm.NumericReference);Assert.Contains("root1",vm.NumericReference);
        if(page=="Offset"){vm.X="0";vm.Y="0";vm.Z="120";vm.A="0";vm.B="0";vm.C="0";}
        vm.NextCommand.Execute(null);Assert.True(vm.Preview);Assert.Contains("root1",vm.NumericReference);
        f.Facts["station"]!["saved"]!["frames"]!["positioner_d500"]!["root_revision"]="root2";
        f.Facts["station"]!["saved_revision"]="saved2";f.Accept();vm.Refresh();
        Assert.True(vm.DraftInvalidated);Assert.Contains("root1",vm.NumericReference);Assert.Contains("root2",vm.NumericReference);
    }
    [Theory][InlineData("RootProcedure")][InlineData("OffsetProcedure")][InlineData("RailProcedure")]
    public void ProcedureUsesCalibrationTitleAndBreadcrumb(string page)
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.OpenPage(page);
        Assert.Equal("External kinematic system",vm.Title);
        Assert.Equal("Start-up  ▸  Calibrate  ▸  External kinematic system",vm.Breadcrumb);
    }
    [Fact] public void FriendlyGroupsRetainExplicitIdAcrossRefresh()
    {
        using var f=new Fixture();f.Facts["station"]!["applied"]!["included"]=new JsonArray("positioner_d500");f.Accept();
        using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.SelectedGroup="positioner_d500";vm.OpenPage("Jog");
        Assert.Equal("Options  ▸  Jog  ▸  Keys",vm.Breadcrumb);
        var group=Assert.Single(vm.GroupOptions.Where(x=>x.Id=="positioner_d500"));Assert.Equal("D500",group.Name);
        vm.Refresh();Assert.Equal("positioner_d500",vm.SelectedGroup);Assert.Same(group,vm.GroupOptions.Single(x=>x.Id==group.Id));
        f.Facts["station"]!["applied"]!["included"]=new JsonArray();f.Accept();vm.Refresh();
        Assert.Equal("positioner_d500",vm.SelectedGroup);Assert.False(vm.GroupAvailable);Assert.Contains(vm.GroupOptions,x=>x.Id==group.Id);
    }
    [Fact] public void UnitStateLineReflectsDraftAndAppliedIndependently()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);var row=vm.SelectedUnit!;
        Assert.Equal("Draft excluded · applied excluded",row.StateLine);
        vm.ToggleIncludeCommand.Execute(null);Assert.Equal("Draft included · applied excluded",row.StateLine);
        vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);Assert.Equal("Draft excluded · applied excluded",row.StateLine);
    }
    [Fact] public void InclusionNotificationsPreserveWpfItemIdentityAndSelection()
    {
        Exception? failure=null;
        var thread=new Thread(()=>
        {
            try
            {
                using var f=new Fixture();
                f.Facts["station"]!["units"]!.AsArray().Add(JsonNode.Parse("""{"id":"turntable_1","name":"Turntable","type":"turntable","registry_active":false,"config_supported":true,"axes":[{"slot":6,"name":"E1","type":"rotary","unit":"deg","min":-180,"max":180}]}"""));f.Accept();
                using var vm=new StationWorkspaceViewModel(f.Session.Runtime);var d500=vm.SelectedUnit!;
                var keys=new HashSet<StationUnit>{d500};
                var list=new System.Windows.Controls.ListBox{ItemsSource=vm.Units};
                list.SetBinding(System.Windows.Controls.Primitives.Selector.SelectedItemProperty,new System.Windows.Data.Binding(nameof(vm.SelectedUnit)){Source=vm,Mode=System.Windows.Data.BindingMode.TwoWay});
                vm.ToggleIncludeCommand.Execute(null);
                Assert.Contains(d500,keys); // WPF Items also index objects by identity/hash.
                list.SelectedItem=vm.Units.Single(u=>u.Id=="turntable_1");
                Assert.Same(list.SelectedItem,vm.SelectedUnit);Assert.Equal("Turntable",vm.UnitHeading);
            }
            catch(Exception ex){failure=ex;}
        });
        thread.SetApartmentState(ApartmentState.STA);thread.Start();Assert.True(thread.Join(TimeSpan.FromSeconds(10)));
        if(failure!=null)System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(failure).Throw();
    }
}
