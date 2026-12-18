using System.Collections.Immutable;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;

namespace RobotController.UI.Hmi.Workspace;

public sealed class WorkspaceAxisEditor : ObservableObject
{
    private readonly Action _changed;
    private readonly Func<bool> _writable;
    internal bool Included;
    private string _min="0",_max="0";
    internal WorkspaceAxisEditor(string name,WorkspaceAxisCapability? capability,WorkspaceAxis? value,bool included,Action changed,Func<bool> writable)
    {Name=name;Capability=capability;Included=included;_changed=changed;_writable=writable;_min=WorkspaceRegionEditor.Format(value?.Min??0);_max=WorkspaceRegionEditor.Format(value?.Max??0);}
    public string Name {get;}
    public WorkspaceAxisCapability? Capability {get;}
    public bool Supported=>Capability!=null;
    public bool CanEdit=>Supported&&_writable();
    public int? Slot=>Capability?.Slot;
    public string Type=>Capability?.Type??"Unsupported";
    public string Unit=>Capability?.Unit??"—";
    public string Reason=>Supported?"Confirmed CONFIG_SIM metadata":Name is "E3" or "E4" or "E5" or "E6"?"E3–E6 unsupported; no controller capability":"No confirmed external-axis metadata";
    public string Min {get=>_min;set {if(CanEdit && SetProperty(ref _min,value)){Included=true;_changed();OnPropertyChanged(nameof(Excluded));}}}
    public string Max {get=>_max;set {if(CanEdit && SetProperty(ref _max,value)){Included=true;_changed();OnPropertyChanged(nameof(Excluded));}}}
    public bool Excluded=>WorkspaceRegionEditor.Number(Min)==0 && WorkspaceRegionEditor.Number(Max)==0;
    internal WorkspaceAxis ToAxis()=>new(Name,Capability!.Slot,Type,Unit,WorkspaceRegionEditor.Number(Min),WorkspaceRegionEditor.Number(Max),Excluded);
    internal void Refresh()=>OnPropertyChanged(nameof(CanEdit));
}

public sealed class ReteachExternalAxisEditor : ObservableObject
{
    private readonly Action _changed;
    private readonly Func<bool> _writable;
    private string _limit="0";
    internal ReteachExternalAxisEditor(string name,int slot,WorkspaceAxisCapability? capability,ReteachExternalAxisLimit? value,Action changed,Func<bool> writable)
    {Name=name;Slot=slot;Capability=capability;_changed=changed;_writable=writable;_limit=WorkspaceRegionEditor.Format(value?.Limit??0);}
    public string Name {get;}
    public int Slot {get;}
    public WorkspaceAxisCapability? Capability {get;}
    public bool Supported=>Capability!=null;
    public bool CanEdit=>Supported&&_writable();
    public string Type=>Capability?.Type??"Unsupported";
    public string Unit=>Capability?.Unit??"—";
    public string Provenance=>Supported?$"Station applied: {Type} ({Unit}) · 0..100 (0=forbid)":"DISABLED — No confirmed Station external-axis metadata";
    public string Limit {get=>_limit;set {if(CanEdit && SetProperty(ref _limit,value))_changed();}}
    internal ReteachExternalAxisLimit ToLimit()=>new(Name,Slot,Type,Unit,WorkspaceRegionEditor.Number(Limit));
    internal void Refresh()=>OnPropertyChanged(nameof(CanEdit));
}

internal sealed class WorkspaceRegionEditor
{
    internal bool Active;
    internal readonly int Id;
    internal readonly WorkspaceVariant Variant;
    internal readonly Dictionary<string,string> Fields=new();
    internal readonly IReadOnlyList<WorkspaceAxisEditor> Axes;
    internal WorkspaceRegionEditor(WorkspaceRegion region,WorkspaceCapabilities caps,bool active,Action changed,Func<bool> writable)
    {
        Id=region.Id;Variant=region.Variant;Active=active;
        Fields["Name"]=region.Name;Fields["Mode"]=region.Mode;
        for(int i=0;i<6;i++)Fields["XYZABC"[i].ToString()]=Format(region.Pose.Length==6?region.Pose[i]:0);
        foreach(var (key,b) in new[]{("X",region.X),("Y",region.Y),("Z",region.Z)}){Fields[key+"Min"]=Format(b.Min);Fields[key+"Max"]=Format(b.Max);}
        Axes=Enumerable.Range(1,6).Select(i=>"A"+i).Concat(Enumerable.Range(1,6).Select(i=>"E"+i)).Select(name=>new WorkspaceAxisEditor(name,caps.Axes.FirstOrDefault(a=>a.Name==name),region.Axes.FirstOrDefault(a=>a.Name==name),region.Axes.IsEmpty||region.Axes.Any(a=>a.Name==name),()=>{Active=true;changed();},writable)).ToArray();
    }
    internal WorkspaceRegion ToRegion()=>new(Id,Fields["Name"],Variant,Fields["Mode"],"WORLD","XYZABC".Select(c=>Number(Fields[c.ToString()])).ToImmutableArray(),new(Number(Fields["XMin"]),Number(Fields["XMax"])),new(Number(Fields["YMin"]),Number(Fields["YMax"])),new(Number(Fields["ZMin"]),Number(Fields["ZMax"])),Axes.Where(a=>a.Supported&&a.Included).Select(a=>a.ToAxis()).ToImmutableArray());
    internal static string Format(double value)=>value.ToString("R",CultureInfo.InvariantCulture);
    internal static double Number(string value)=>double.TryParse(value,NumberStyles.Float,CultureInfo.InvariantCulture,out var result)&&double.IsFinite(result)?result:double.NaN;
}
