using System.IO;
using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Programs;
using RobotController.UI.Hmi.Station;

namespace RobotController.Tests.Hmi.Station;

public partial class StationApplyTests
{
    [Theory]
    [InlineData("Root","")][InlineData("Root","1,5")][InlineData("Root","NaN")]
    [InlineData("Root","Infinity")][InlineData("Root","-Infinity")][InlineData("Root","1e999")]
    [InlineData("Offset","")][InlineData("Offset","1,5")][InlineData("Offset","NaN")]
    [InlineData("Offset","Infinity")][InlineData("Offset","-Infinity")][InlineData("Offset","1e999")]
    public void InvalidNumericDisablesNextAndSave(string page,string invalid)
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.OpenPage(page);
        vm.X=vm.Y=vm.Z=vm.A=vm.B=vm.C="0";vm.NextCommand.Execute(null);Assert.True(vm.Preview);
        vm.C=invalid;
        Assert.False(vm.NextCommand.CanExecute(null));Assert.False(vm.CanSave);Assert.False(vm.Preview);
        Assert.Empty(f.Operations);
        vm.C="-1.25e1";Assert.True(vm.NextCommand.CanExecute(null));vm.NextCommand.Execute(null);Assert.True(vm.CanSave);
    }

    [Theory]
    [InlineData("role","Operator")][InlineData("sim_mode","AUT")]
    [InlineData("execution_state","RUNNING")][InlineData("execution_state","PAUSED")]
    [InlineData("execution_state","STOPPING")][InlineData("execution_state","STEPPING")]
    public void ContextGateLocksRetainedDraftUntilDiscard(string key,string value)
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.ToggleIncludeCommand.Execute(null);
        var original=f.Facts[key]!.GetValue<string>();f.Facts[key]=value;f.Accept();vm.Refresh();
        Assert.True(vm.Editing);Assert.True(vm.DraftInvalidated);Assert.False(vm.CanSave);Assert.False(vm.CanApply);
        f.Facts[key]=original;f.Accept();vm.Refresh();Assert.False(vm.CanSave);
        vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);Assert.True(vm.CanBegin);Assert.Empty(f.Operations);
    }

    [Theory][InlineData("worker_active")][InlineData("jog_moving")][InlineData("virtual_enable")]
    public void ActiveWorkerJogOrEnableRejectStationWrites(string key)
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);
        f.Facts[key]=true;f.Accept();vm.Refresh();
        Assert.False(vm.CanBegin);Assert.False(vm.CanApply);Assert.False(vm.CanNumeric);Assert.Empty(f.Operations);
    }

    [Fact] public async Task PendingSaveBlocksCancelNavigationAndHeartbeatDoesNotConfirm()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);string? route=null;
        vm.NavigationRequested+=id=>route=id;vm.ToggleIncludeCommand.Execute(null);f.Pending=new();
        var save=vm.SaveCommand.ExecuteAsync(null);Assert.True(vm.Busy);
        vm.CancelCommand.Execute(null);vm.DiscardCommand.Execute(null);vm.NavigateCommand.Execute("UI03-NAVIGATOR-R05");vm.OpenPage("Coupling");
        Assert.False(vm.DiscardPending);Assert.Null(route);Assert.Equal("Station",vm.Page);
        f.Facts["station"]!["saved_revision"]="committed2";f.Accept();vm.Refresh();
        Assert.Equal("saved1",vm.SavedRevision);Assert.Equal("saved1",vm.AppliedRevision);Assert.True(vm.Editing);
        f.Pending.SetResult(new IpcMessage{Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=true,saved_revision="committed2"})});await save;
        Assert.False(vm.Busy);Assert.False(vm.Editing);Assert.Equal("committed2",vm.SavedRevision);Assert.Equal("saved1",vm.AppliedRevision);
        Assert.Single(f.Operations.Where(o=>o=="STATION_SAVE"));
    }

    [Fact] public async Task ReconnectGenerationRejectsLateSaveAckWithoutReplay()
    {
        using var f=new Fixture();using var vm=new StationWorkspaceViewModel(f.Session.Runtime);vm.ToggleIncludeCommand.Execute(null);f.Pending=new();
        var save=vm.SaveCommand.ExecuteAsync(null);f.Session.State.BeginConnection();vm.Refresh();
        f.Pending.SetResult(new IpcMessage{Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=true,saved_revision="committed2"})});await save;
        Assert.True(vm.NeedsReadback);Assert.True(vm.DraftInvalidated);Assert.True(vm.Editing);
        Assert.Equal("saved1",vm.SavedRevision);Assert.Equal("saved1",vm.AppliedRevision);Assert.Single(f.Operations.Where(o=>o=="STATION_SAVE"));
    }

    [Theory][InlineData("Save")][InlineData("Discard")][InlineData("Cancel")]
    public void DirtyCloseResolvesSavedPairAndStationGate(string choice)
    {
        using var f=new Fixture();var root=Path.Combine(AppContext.BaseDirectory,"station-close-accept-"+Guid.NewGuid().ToString("N"));
        var store=new ProgramPairStore(Path.Combine(root,"HmiPrograms"));var pair=store.Create("Gate","DEF Gate()\nEND","DEFDAT Gate\nENDDAT");
        var programs=new ProgramWorkspaceViewModel(root,f.Session.Runtime){Document=new(pair)};programs.Source="DEF Gate()\n; SYNTHETIC dirty\nEND";
        using var vm=new StationWorkspaceViewModel(f.Session.Runtime,()=>programs.Document!=null);
        programs.CloseCommand.Execute(null);Assert.Equal("Dirty",programs.NavigatorPopup);programs.ResolveDirtyCommand.Execute(choice);vm.Refresh();
        Assert.Equal(choice=="Cancel",programs.Document!=null);Assert.Equal(choice!="Cancel",vm.CanBegin);
        Assert.Equal(choice=="Save"?2:1,store.Read(pair.ModuleId).Revision);
        Assert.Equal(choice=="Save"?"DEF Gate()\n; SYNTHETIC dirty\nEND":pair.Source,store.Read(pair.ModuleId).Source);
        Assert.Empty(f.Operations);
    }
}
