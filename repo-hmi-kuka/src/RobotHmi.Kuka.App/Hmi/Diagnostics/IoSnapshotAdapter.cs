using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;
using System.Text.Json;

namespace RobotController.UI.Hmi.Diagnostics;

public sealed class IoSnapshotAdapter(ControllerStateStore state)
{
    public HmiIoSnapshot? Cached {get;private set;}
    private long? CurrentContext=>new[]{state.Snapshot("status"),state.Snapshot("hmi")}
        .Where(s=>s!=null && s.Generation==state.Generation && s.Metadata.SourceSession==state.SourceSession)
        .Select(s=>(long?)s!.Metadata.ContextRevision).Max();
    public HmiSourceQuality Quality=>state.IsConnected && Cached!=null && Cached.Metadata?.ContextRevision!=CurrentContext
        ? HmiSourceQuality.Unknown : state.Quality("io",2000);
    public bool Accept(HmiIoSnapshot? snapshot)
    {
        if(!Valid(snapshot)) {state.Invalidate("io");return false;}
        var s=snapshot!;
        if(s.Metadata!.ContextRevision!=CurrentContext || s.Metadata.SourceSession!=state.SourceSession ||
            Cached?.Metadata?.SourceSession==s.Metadata.SourceSession && s.Sequence<=Cached.Sequence)return false;
        if(!state.Accept("io",s.Metadata,JsonSerializer.SerializeToElement(s)))return false;
        Cached=s;return true;
    }
    public bool? Bit(bool output,int index)=>Quality==HmiSourceQuality.Valid && index is >=0 and <16 && Cached is {} s
        ? (((output?s.Outputs:s.Inputs)!.Value & (1<<index))!=0) : null;
    private static bool Valid(HmiIoSnapshot? s)
    {
        if(s is not {Success:true,Api:1,MapValid:true,MapRevision:"SIM-map-r1",PhysicalState:"UNKNOWN"} ||
            KukaBackendAndAxisProjection.ResolveBackendKind(s.Driver) is null ||
            s.Sequence<1 || s.Inputs is not (>=0 and <=65535) || s.Outputs is not (>=0 and <=65535) || s.Metadata?.IsValid!=true ||
            s.ProgramState is not ("IDLE" or "NOT_IDLE") || s.ProcessState is not ("IDLE" or "NOT_IDLE"))return false;
        bool Channels(HmiIoChannel[]? rows,bool output)=>rows?.Length==16 && rows.Select((c,i)=>c!=null && c.Index==i &&
            !string.IsNullOrWhiteSpace(c.Name) && c.Owner==(output?(i<3?"SYS":i<13?"PROCESS":"SPARE"):(i<4?"SYS":"INPUT"))).All(v=>v);
        return Channels(s.InputChannels,false) && Channels(s.OutputChannels,true);
    }
}
