using RobotController.UI.Hmi.Foundation;
namespace RobotController.UI.Hmi.Jog;

public sealed class JogHoldController(HmiSimRuntimeClient runtime,Func<bool>? isBlocked=null)
{
    private long _generation;
    private string? _token,_context;
    private string _heldFrame="";
    private bool _intent,_renewing;
    private int _heldAxis=-1,_heldDirection;
    public bool HasIntent=>_intent;
    public int HeldAxis=>_intent?_heldAxis:-1;
    public int HeldDirection=>_intent?_heldDirection:0;
    public string HeldFrame=>_intent?_heldFrame:"";
    public bool IsCartesianHold=>_intent && _heldFrame is "WORLD" or "BASE" or "TOOL";
    public string? Error {get;private set;}
    public Task BeginAsync(int axis,int direction)=>BeginCoreAsync("JOINT",axis,direction,25.0,0.20);
    public Task BeginCartesianAsync(string frame,int axis,int direction,double stepMm=25.0,double speedScale=0.20)=>BeginCoreAsync(frame,axis,direction,stepMm,speedScale);
    private async Task BeginCoreAsync(string frame,int axis,int direction,double stepMm,double speedScale)
    {
        if(_intent) return;
        if(isBlocked?.Invoke()==true) {Error="Jog locked on Cell Setup screen";return;}
        string normFrame=frame?.Trim().ToUpperInvariant()??"";
        if(normFrame is not ("JOINT" or "WORLD" or "BASE" or "TOOL")) {Error=$"Unsupported Jog frame: {frame}";return;}
        bool cartesian=normFrame!="JOINT";
        if(cartesian)
        {
            if(axis is 3 or 4 or 5) {Error="ORI LOCK: Cartesian A/B/C orientation jog is unsupported";return;}
            if(axis is <0 or >2 || direction is not (-1 or 1) || !double.IsFinite(stepMm) || stepMm is <=0.0 or >200.0 || !double.IsFinite(speedScale) || speedScale is <=0.0 or >0.25)
            {Error="Invalid Cartesian jog parameters";return;}
        }
        if(!runtime.Fresh || runtime.Facts is not {} facts || !Enabled(facts) || !KukaBackendAndAxisProjection.IsSupportedRole(facts.GetProperty("role").GetString()) || facts.GetProperty("sim_mode").GetString()!="T1" || !facts.GetProperty("pose_valid").GetBoolean() || facts.GetProperty("execution_state").GetString()!="IDLE" || facts.GetProperty("worker_active").GetBoolean())
        {Error="Jog requires fresh SIM T1 and virtual Enable";return;}
        var generation=++_generation;_intent=true;_heldAxis=axis;_heldDirection=direction;_heldFrame=normFrame;Error=null;_context=runtime.CaptureContext;
        try
        {
            var payload=cartesian
                ? new Dictionary<string,object?> { ["frame"]=normFrame,["axis"]=axis,["direction"]=direction,["step_mm"]=stepMm,["speed_scale"]=speedScale,["jog_fence"]=facts.GetProperty("jog_fence").GetUInt64() }
                : new Dictionary<string,object?> { ["axis"]=axis,["direction"]=direction,["speed"]=1.0,["jog_fence"]=facts.GetProperty("jog_fence").GetUInt64() };
            var result=await runtime.SendAsync(cartesian?"JOG_CARTESIAN":"JOG_BEGIN",payload);
            if(generation!=_generation || !_intent)
            {
                try {await runtime.SendAsync("JOG_STOP",syncAfter:false);}catch {}
                return;
            }
            if(!runtime.Fresh || _context!=runtime.CaptureContext) {Error=!runtime.Fresh?"Jog aborted: telemetry stale":"Jog aborted: context changed";await StopAsync();return;}
            _token=result.GetProperty("hold_token").GetString();
        }
        catch(Exception ex) {Error=ex.Message;await StopAsync();}
    }
    public async Task TickAsync()
    {
        if(!_intent || _renewing || (_token==null && runtime.IsSyncInFlight)) return;
        if(isBlocked?.Invoke()==true || !runtime.Fresh || _context!=runtime.CaptureContext || runtime.Facts is not {} f || !Enabled(f)) {await StopAsync();return;}
        if(_token==null) return;
        _renewing=true;
        try {await runtime.SendAsync("JOG_RENEW",new() { ["hold_token"]=_token,["jog_fence"]=runtime.Facts!.Value.GetProperty("jog_fence").GetUInt64() });}
        catch(Exception ex) {Error=ex.Message;await StopAsync();}
        finally {_renewing=false;}
    }
    private static bool Enabled(System.Text.Json.JsonElement f)=>f.TryGetProperty("virtual_enable",out var value) && value.ValueKind==System.Text.Json.JsonValueKind.True;
    public async Task StopAsync()
    {
        if(!_intent) return;_intent=false;_heldAxis=-1;_heldDirection=0;_heldFrame="";_token=null;++_generation;
        try {await runtime.SendAsync("JOG_STOP");}catch(Exception ex) {Error="Stop outcome UNKNOWN; core lease expires. "+ex.Message;}
    }
}
