using System.Collections.ObjectModel;

namespace RobotController.UI.Hmi.Station;

public sealed record StationGroupOption(string Id,string Name);

public sealed partial class StationWorkspaceViewModel
{
    public ObservableCollection<StationGroupOption> GroupOptions {get;}=[];
    public string UnitHeading=>SelectedUnit?.Name??"Chọn unit";
    public string UnitRegistry=>SelectedUnit is {} u?$"{u.Id}\nRegistry: {(u.RegistryActive?"active":"inactive")} · {(u.Supported?"CONFIG_SIM supported":"UNSUPPORTED · inspection only")}":"—";
    public string ToggleCaption=>SelectedUnit is {} u && _included.Contains(u.Id)?"Exclude from draft":"Include in draft";
    public string NumericReference
    {
        get
        {
            var id=Editing && _editKind is "root" or "offset"?_draftUnit:SelectedUnit?.Id;
            var root="UNKNOWN";
            if(id!=null && Saved is {} saved && saved.GetProperty("frames").TryGetProperty(id,out var frame))
                root=frame.GetProperty("root_revision").GetString()??"UNKNOWN";
            var parent=Page=="Root"?"WORLD":"external FLANGE";
            var pinned=Editing && _draftRoot!=null && _draftRoot!=root?$"\nDraft pinned ROOT: {_draftRoot}":"";
            return $"Unit: {id??"—"} · parent: {parent}\nSaved ROOT revision: {root}{pinned}";
        }
    }
    private bool _presenting;
    private void RefreshPresentation()
    {
        if(_presenting)return;_presenting=true;
        var refreshing=_refreshing;_refreshing=true;
        try
        {
            var applied=Applied is {} a?a.GetProperty("included").EnumerateArray().Select(x=>x.GetString()).ToHashSet():[];
            foreach(var unit in Units)unit.UpdateInclusion(_included.Contains(unit.Id),applied.Contains(unit.Id));
            var options=Groups.Select(id=>new StationGroupOption(id,id is "Robot" or "External axes"?id:Units.FirstOrDefault(u=>u.Id==id)?.Name??$"{id} · unavailable")).ToArray();
            if(!options.SequenceEqual(GroupOptions))
            {
                var selected=SelectedGroup;
                GroupOptions.Clear();foreach(var option in options)GroupOptions.Add(option);
                SelectedGroup=selected;
            }
        }
        finally{_refreshing=refreshing;_presenting=false;}
    }
}
