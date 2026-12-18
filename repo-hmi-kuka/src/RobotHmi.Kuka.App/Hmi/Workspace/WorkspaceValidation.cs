using System.Collections.Immutable;
using System.Text.Json;

namespace RobotController.UI.Hmi.Workspace;

public static class WorkspaceValidation
{
    private static readonly string[] Modes=["OFF","INSIDE","OUTSIDE","INSIDE_STOP","OUTSIDE_STOP"];
    public static bool IsRevision(string? value)=>value?.Length==64 && value.All(Uri.IsHexDigit);
    public static IReadOnlyList<WorkspaceValidationError> Region(WorkspaceRegion r,WorkspaceCapabilities caps)
    {
        var errors=new List<WorkspaceValidationError>();
        void Error(string field,string message)=>errors.Add(new(field,message));
        if(r.Id is <1 or >8)Error("id","Region ID must be 1..8");
        if(string.IsNullOrWhiteSpace(r.Name))Error("name","Name is required");
        if(!caps.Modes.Contains(r.Mode))Error("mode","Unknown confirmed mode");
        if(r.Variant==WorkspaceVariant.Cartesian)
        {
            if(r.Frame!="WORLD")Error("frame","Only confirmed WORLD is supported");
            if(r.Pose.Length!=6)Error("pose","Six finite XYZ mm / ABC deg values required");
            else for(int i=0;i<6;i++)if(!double.IsFinite(r.Pose[i]))Error("pose."+"XYZABC"[i],$"Finite value required ({(i<3?"mm":"deg")})");
            foreach(var (field,bounds) in new[]{("x",r.X),("y",r.Y),("z",r.Z)})
                if(!double.IsFinite(bounds.Min)||!double.IsFinite(bounds.Max)||bounds.Min>=bounds.Max)Error("bounds."+field,"Finite min < max required (mm)");
        }
        else if(r.Variant==WorkspaceVariant.AxisSpecific)
        {
            var slots=new HashSet<int>();
            foreach(var a in r.Axes)
            {
                if(!slots.Add(a.Slot)||!caps.Axes.Contains(new(a.Name,a.Slot,a.Type,a.Unit)))Error("axes."+a.Name,"Axis capability metadata is not confirmed");
                // Exact zero is the documented exclusion sentinel, not a floating-point comparison of measured values.
                var excluded=a.Min==0 && a.Max==0;
                if(!double.IsFinite(a.Min)||!double.IsFinite(a.Max)||(!excluded && a.Min>=a.Max)||a.Excluded!=excluded)
                    Error("axes."+a.Name,$"Both zero excludes; otherwise finite min < max required ({a.Unit})");
            }
            if(r.Axes.Length==0)Error("axes","At least one confirmed axis is required");
        }
        else Error("variant","Geometry variant required");
        return errors;
    }
    public static IReadOnlyList<WorkspaceValidationError> Policy(ReteachPolicy p)=>Policy(p,null);
    public static IReadOnlyList<WorkspaceValidationError> Policy(ReteachPolicy p,WorkspaceCapabilities? caps)
    {
        var errors=new List<WorkspaceValidationError>();
        if(!double.IsFinite(p.XyzRadiusMm)||p.XyzRadiusMm<1||p.XyzRadiusMm>100)errors.Add(new("xyz_radius_mm","Sphere radius must be finite, 1..100 mm"));
        if(!double.IsFinite(p.AbcLimitDeg)||p.AbcLimitDeg<0||p.AbcLimitDeg>20)errors.Add(new("abc_limit_deg","Angle must be finite, 0..20 deg; zero means no ABC change"));
        var ext=p.NormalizedExternalAxes;
        if(ext.Length>2)errors.Add(new("external_axes","At most two external axes (E1/E2) are supported"));
        var slots=new HashSet<int>();
        foreach(var a in ext)
        {
            if(a.Slot is <6 or >7 || !slots.Add(a.Slot))errors.Add(new("external_axes."+a.Name,"Only unique confirmed E1/E2 slots 6/7 are supported; E3-E6 unsupported"));
            else if(a.Type is not ("rotary" or "linear") || a.Unit!=(a.Type=="rotary"?"deg":"mm") || a.Name!="E"+(a.Slot-5))
                errors.Add(new("external_axes."+a.Name,"External axis metadata requires rotary deg or linear mm"));
            else if(caps!=null && !caps.Axes.Contains(new(a.Name,a.Slot,a.Type,a.Unit)))
                errors.Add(new("external_axes."+a.Name,"External axis unit/type does not match confirmed Station metadata"));
            if(!double.IsFinite(a.Limit)||a.Limit<0||a.Limit>100)
                errors.Add(new("external_axes."+a.Name,$"External limit must be finite, 0..100 {a.Unit}; 0 means no change"));
        }
        return errors;
    }
    public static IReadOnlyList<WorkspaceValidationError> Signals(WorkspaceSignals value,WorkspaceCapabilities caps)
    {
        var errors=new List<WorkspaceValidationError>();var ids=new HashSet<(string,int)>();
        foreach(var b in value.Bindings)
            if(b.WorkspaceType is not ("CARTESIAN" or "AXIS_SPECIFIC")||b.WorkspaceId is <1 or >8||!ids.Add((b.WorkspaceType,b.WorkspaceId))||
                b.Identity!=WorkspaceSignalIdentity.Unassigned && !caps.Signals.Contains(b.Identity))
                errors.Add(new("signals","Only explicit UNASSIGNED or a confirmed CONFIG_SIM output capability is supported"));
        return errors;
    }
    public static IReadOnlyList<WorkspaceValidationError> Geometry(WorkspaceGeometry value,WorkspaceCapabilities caps)
    {
        var errors=new List<WorkspaceValidationError>();
        foreach(var list in new[]{value.Cartesian,value.AxisSpecific})
        {
            if(list.Length>8||list.Select(r=>r.Id).Distinct().Count()!=list.Length)errors.Add(new("geometry","Up to eight unique region IDs per variant required"));
            foreach(var r in list)errors.AddRange(Region(r,caps));
        }
        return errors;
    }

    /// <summary>Parses only complete controller evidence; UNKNOWN is valid evidence of a domain error.</summary>
    public static bool TryParse(JsonElement data,out WorkspaceSnapshot? snapshot,out string error)
    {
        snapshot=null;error="Malformed workspace snapshot";
        try
        {
            if(data.ValueKind!=JsonValueKind.Object||data.GetProperty("schema").GetInt32()!=1||Text(data,"adapter")!="CONFIG_SIM")return false;
            var quality=Text(data,"quality") switch {"VALID"=>WorkspaceQuality.Valid,"UNKNOWN"=>WorkspaceQuality.Unknown,_=>throw new FormatException("Unknown workspace quality")};
            var message=Text(data,"error");if(quality==WorkspaceQuality.Valid && message!="" || quality==WorkspaceQuality.Unknown && string.IsNullOrWhiteSpace(message))return false;
            var c=data.GetProperty("capabilities");
            if(c.GetProperty("max_records_each").GetInt32()!=8 || Text(c.GetProperty("units"),"xyz")!="mm" || Text(c.GetProperty("units"),"abc")!="deg" ||
                !c.GetProperty("frames").EnumerateArray().Select(v=>v.GetString()).SequenceEqual(new[]{"WORLD"}) ||
                c.GetProperty("runtime_monitoring").GetBoolean() || c.GetProperty("safety_rated").GetBoolean())return false;
            var reteachExtSupported=c.GetProperty("reteach_external_supported").GetBoolean();
            var axes=c.GetProperty("axes").EnumerateArray().Select(a=>new WorkspaceAxisCapability(Text(a,"name"),a.GetProperty("slot").GetInt32(),Text(a,"type"),Text(a,"unit"))).ToImmutableArray();
            if(axes.Length is <6 or >8 || axes.Select(a=>a.Slot).Distinct().Count()!=axes.Length)return false;
            for(int i=0;i<6;i++)if(!axes.Contains(new("A"+(i+1),i,"rotary","deg")))return false;
            if(axes.Any(a=>a.Slot is <0 or >7 || a.Slot>=6 && (a.Name!="E"+(a.Slot-5) || a.Type is not ("rotary" or "linear")||a.Unit!=(a.Type=="rotary"?"deg":"mm"))))return false;
            if(reteachExtSupported!=axes.Any(a=>a.Slot>=6))return false;
            var modes=c.GetProperty("modes").EnumerateArray().Select(v=>v.GetString()??throw new FormatException()).ToImmutableArray();
            if(modes.Length!=Modes.Length||!modes.ToHashSet().SetEquals(Modes))return false;
            var signalCapabilities=c.GetProperty("signals").EnumerateArray().Select(ParseIdentity).ToImmutableArray();
            if(signalCapabilities.Any(s=>s.Adapter!="CONFIG_SIM"||s.Kind!="OUTPUT"||string.IsNullOrWhiteSpace(s.Id))||signalCapabilities.Distinct().Count()!=signalCapabilities.Length)return false;
            var capabilities=new WorkspaceCapabilities(axes,signalCapabilities,modes);
            var catalog=Text(data,"catalog_revision");var gr=Text(data,"geometry_revision");var sr=Text(data,"signals_revision");var rr=Text(data,"reteach_revision");
            if(!new[]{catalog,gr,sr,rr}.All(IsRevision)||new[]{gr,sr,rr}.Distinct().Count()!=3)return false;
            var g=data.GetProperty("geometry");
            var geometry=new WorkspaceGeometry(g.GetProperty("cartesian").EnumerateArray().Select(ParseCartesian).ToImmutableArray(),g.GetProperty("axis_specific").EnumerateArray().Select(ParseAxisRegion).ToImmutableArray());
            var signals=new WorkspaceSignals(data.GetProperty("signals").GetProperty("bindings").EnumerateArray().Select(b=>new WorkspaceSignal(Text(b,"workspace_type"),b.GetProperty("workspace_id").GetInt32(),ParseIdentity(b.GetProperty("identity")))).ToImmutableArray());
            var p=data.GetProperty("reteach");
            var extAxes=p.TryGetProperty("external_axes",out var extProp)
                ? extProp.EnumerateArray().Select(a=>new ReteachExternalAxisLimit(Text(a,"name"),a.GetProperty("slot").GetInt32(),Text(a,"type"),Text(a,"unit"),a.GetProperty("limit").GetDouble())).ToImmutableArray()
                : ImmutableArray<ReteachExternalAxisLimit>.Empty;
            var policy=new ReteachPolicy(p.GetProperty("enabled").GetBoolean(),p.GetProperty("xyz_radius_mm").GetDouble(),p.GetProperty("abc_limit_deg").GetDouble(),extAxes);
            var errors=Geometry(geometry,capabilities).Concat(Signals(signals,capabilities)).Concat(Policy(policy,capabilities)).ToArray();
            if(errors.Length!=0){error=string.Join("; ",errors.Select(e=>e.Field+": "+e.Message));return false;}
            snapshot=new(capabilities,catalog,geometry,signals,policy,gr,sr,rr,quality,message);error="";return true;
        }
        catch(Exception ex) when(ex is JsonException or InvalidOperationException or KeyNotFoundException or FormatException or OverflowException or ArgumentException)
        {error="Malformed workspace snapshot: "+ex.Message;return false;}
    }
    private static string Text(JsonElement data,string key)=>data.GetProperty(key).GetString()??throw new FormatException(key+" must be a string");
    private static WorkspaceSignalIdentity ParseIdentity(JsonElement value)
    {
        var kind=Text(value,"kind");var id=value.TryGetProperty("id",out var v)?v.GetString():null;
        if(kind=="UNASSIGNED" && id!=null || kind is not ("UNASSIGNED" or "OUTPUT"))throw new FormatException("Malformed typed signal identity");
        return new(Text(value,"adapter"),kind,id);
    }
    private static WorkspaceRegion ParseCartesian(JsonElement r)
    {
        var units=r.GetProperty("units");if(Text(units,"xyz")!="mm"||Text(units,"abc")!="deg")throw new FormatException("Workspace XYZ mm / ABC deg required");
        WorkspaceBounds Bounds(string axis){var b=r.GetProperty("bounds").GetProperty(axis);return new(b.GetProperty("min").GetDouble(),b.GetProperty("max").GetDouble());}
        return new(r.GetProperty("id").GetInt32(),Text(r,"name"),WorkspaceVariant.Cartesian,Text(r,"mode"),Text(r,"frame"),r.GetProperty("pose").EnumerateArray().Select(v=>v.GetDouble()).ToImmutableArray(),Bounds("x"),Bounds("y"),Bounds("z"),[]);
    }
    private static WorkspaceRegion ParseAxisRegion(JsonElement r)=>new(r.GetProperty("id").GetInt32(),Text(r,"name"),WorkspaceVariant.AxisSpecific,Text(r,"mode"),"WORLD",[],new(0,0),new(0,0),new(0,0),r.GetProperty("axes").EnumerateArray().Select(a=>new WorkspaceAxis(Text(a,"name"),a.GetProperty("slot").GetInt32(),Text(a,"type"),Text(a,"unit"),a.GetProperty("min").GetDouble(),a.GetProperty("max").GetDouble(),a.GetProperty("excluded").GetBoolean())).ToImmutableArray());
}
