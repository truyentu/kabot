using System.Collections.Immutable;
using System.Text.Json;

namespace RobotController.UI.Hmi.Workspace;

public enum WorkspaceVariant { Cartesian, AxisSpecific, Signals, Reteach }
public enum WorkspaceQuality { Valid, Unknown }
public enum WorkspaceEditState { Draft, Validated, Requested, Accepted, Complete, Unknown, Rejected }
public sealed record WorkspaceBounds(double Min,double Max);
public sealed record WorkspaceAxisCapability(string Name,int Slot,string Type,string Unit);
public sealed record WorkspaceAxis(string Name,int Slot,string Type,string Unit,double Min,double Max,bool Excluded);
public sealed record WorkspaceSignalIdentity(string Adapter,string Kind,string? Id=null)
{
    public static WorkspaceSignalIdentity Unassigned {get;}=new("CONFIG_SIM","UNASSIGNED");
    public string Caption=>Kind=="UNASSIGNED"?"UNASSIGNED":$"{Adapter} · {Kind} · {Id}";
}
public sealed record WorkspaceSignal(string WorkspaceType,int WorkspaceId,WorkspaceSignalIdentity Identity);
public sealed record ReteachExternalAxisLimit(string Name,int Slot,string Type,string Unit,double Limit);
public sealed record ReteachPolicy(bool Enabled,double XyzRadiusMm,double AbcLimitDeg,ImmutableArray<ReteachExternalAxisLimit> ExternalAxes=default)
{
    public ImmutableArray<ReteachExternalAxisLimit> NormalizedExternalAxes=>ExternalAxes.IsDefault?[]:ExternalAxes;
}
public sealed record WorkspaceCapabilities(ImmutableArray<WorkspaceAxisCapability> Axes,
    ImmutableArray<WorkspaceSignalIdentity> Signals,ImmutableArray<string> Modes);
public sealed record WorkspaceRegion(int Id,string Name,WorkspaceVariant Variant,string Mode,string Frame,
    ImmutableArray<double> Pose,WorkspaceBounds X,WorkspaceBounds Y,WorkspaceBounds Z,ImmutableArray<WorkspaceAxis> Axes)
{
    // These are new, visibly unsaved editor values, never fallback confirmed data.
    public static WorkspaceRegion Cartesian(int id)=>new(id,"",WorkspaceVariant.Cartesian,"OFF","WORLD",[0,0,0,0,0,0],new(0,0),new(0,0),new(0,0),[]);
    public static WorkspaceRegion AxisSpecific(int id)=>new(id,"",WorkspaceVariant.AxisSpecific,"OFF","WORLD",[],new(0,0),new(0,0),new(0,0),[]);
}
public sealed record WorkspaceGeometry(ImmutableArray<WorkspaceRegion> Cartesian,ImmutableArray<WorkspaceRegion> AxisSpecific);
public sealed record WorkspaceSignals(ImmutableArray<WorkspaceSignal> Bindings);
public sealed record WorkspaceSnapshot(WorkspaceCapabilities Capabilities,string CatalogRevision,WorkspaceGeometry Geometry,
    WorkspaceSignals Signals,ReteachPolicy Reteach,string GeometryRevision,string SignalsRevision,string ReteachRevision,
    WorkspaceQuality Quality,string Error)
{
    public string Revision(string domain)=>domain switch {"geometry"=>GeometryRevision,"signals"=>SignalsRevision,"reteach"=>ReteachRevision,_=>throw new ArgumentException("Unknown workspace domain")};
    public JsonElement Document(string domain)=>domain switch {"geometry"=>WorkspaceDocuments.Geometry(Geometry),"signals"=>WorkspaceDocuments.Signals(Signals),"reteach"=>WorkspaceDocuments.Policy(Reteach),_=>throw new ArgumentException("Unknown workspace domain")};
}
public sealed record WorkspaceValidationError(string Field,string Message);

/// <summary>Explicit wire documents keep presentation names and wire identity separate.</summary>
public static class WorkspaceDocuments
{
    public static JsonElement Geometry(WorkspaceGeometry value)=>JsonSerializer.SerializeToElement(new {
        cartesian=value.Cartesian.Select(r=>new {id=r.Id,name=r.Name,mode=r.Mode,frame=r.Frame,pose=r.Pose,units=new{xyz="mm",abc="deg"},bounds=new{x=new{min=r.X.Min,max=r.X.Max},y=new{min=r.Y.Min,max=r.Y.Max},z=new{min=r.Z.Min,max=r.Z.Max}}}),
        axis_specific=value.AxisSpecific.Select(r=>new{id=r.Id,name=r.Name,mode=r.Mode,axes=r.Axes.Select(a=>new{name=a.Name,slot=a.Slot,type=a.Type,unit=a.Unit,min=a.Min,max=a.Max,excluded=a.Excluded})})});
    public static JsonElement Signals(WorkspaceSignals value)=>JsonSerializer.SerializeToElement(new{bindings=value.Bindings.Select(b=>new{workspace_type=b.WorkspaceType,workspace_id=b.WorkspaceId,identity=Identity(b.Identity)})});
    public static Dictionary<string,object?> Identity(WorkspaceSignalIdentity value)
    {
        var result=new Dictionary<string,object?> { ["adapter"]=value.Adapter,["kind"]=value.Kind };
        if(value.Id!=null)result["id"]=value.Id;return result;
    }
    public static JsonElement Policy(ReteachPolicy value)
    {
        var ext=value.NormalizedExternalAxes;
        if(ext.IsEmpty)return JsonSerializer.SerializeToElement(new{enabled=value.Enabled,xyz_radius_mm=value.XyzRadiusMm,abc_limit_deg=value.AbcLimitDeg});
        return JsonSerializer.SerializeToElement(new{enabled=value.Enabled,xyz_radius_mm=value.XyzRadiusMm,abc_limit_deg=value.AbcLimitDeg,
            external_axes=ext.OrderBy(a=>a.Slot).Select(a=>new{name=a.Name,slot=a.Slot,type=a.Type,unit=a.Unit,limit=a.Limit})});
    }
}
