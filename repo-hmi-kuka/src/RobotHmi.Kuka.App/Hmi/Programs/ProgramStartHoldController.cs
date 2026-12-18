using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Programs;

/// <summary>Virtual SIM input only. A held UI input is never a physical enabling device.</summary>
public sealed class ProgramStartHoldController(HmiSimRuntimeClient runtime)
{
    public bool HasIntent {get;private set;}
    public string? Error {get;private set;}
    private string? context,holdToken,runToken;
    private long generation;
    private ulong stopFence;
    private bool renewing;
    public async Task BeginAsync(string loadedToken)
    {
        if(HasIntent) return;
        try
        {
            if(!runtime.Fresh || runtime.Facts is not {} f || f.GetProperty("sim_mode").GetString()!="T1" ||
                !f.TryGetProperty("virtual_enable",out var enabled) || enabled.ValueKind!=JsonValueKind.True ||
                f.GetProperty("jog_moving").GetBoolean() || f.GetProperty("execution_state").GetString() is not ("IDLE" or "PAUSED"))
                throw new InvalidOperationException("Fresh T1 with explicit virtual Enable and idle/paused program required");
            var own=++generation;HasIntent=true;Error=null;context=runtime.CaptureContext;
            stopFence=f.GetProperty("stop_fence").GetUInt64();runToken=f.GetProperty("run_token").GetString();
            var result=await runtime.SendAsync("RUN",new(){["loaded_token"]=loadedToken,["run_token"]=runToken,["stop_fence"]=stopFence,["start_held"]=true});
            if(own!=generation || context!=runtime.CaptureContext) {await StopUnknownAsync();return;}
            holdToken=result.GetProperty("start_hold_token").GetString();runToken=result.GetProperty("run_token").GetString();
            if(string.IsNullOrEmpty(holdToken)||string.IsNullOrEmpty(runToken)) throw new InvalidOperationException("Start outcome UNKNOWN");
        }
        catch(Exception ex) {Error=ex.Message;HasIntent=false;}
    }
    public async Task TickAsync()
    {
        if(!HasIntent || renewing) return;
        if(!runtime.Fresh || context!=runtime.CaptureContext) {await ReleaseAsync();return;}
        if(holdToken==null) return;
        if(runtime.Facts is {} f && f.GetProperty("execution_state").GetString() is "COMPLETED" or "ERROR" or "STOPPED" or "STOPPING") {await ReleaseAsync();return;}
        renewing=true;
        try {await runtime.SendAsync("RUN_RENEW",new(){["start_hold_token"]=holdToken,["run_token"]=runToken,["stop_fence"]=stopFence});}
        catch(Exception ex) {Error=ex.Message;await ReleaseAsync();}
        finally {renewing=false;}
    }
    private async Task StopUnknownAsync()
    {
        HasIntent=false;++generation;
        try {await runtime.SendAsync("STOP");}catch(Exception ex) {Error="Stop outcome UNKNOWN: "+ex.Message;}
    }
    public async Task ReleaseAsync()
    {
        var hadIntent=HasIntent;HasIntent=false;++generation;
        if(!hadIntent) return;
        try
        {
            if(holdToken==null) {await StopUnknownAsync();return;}
            await runtime.SendAsync("RUN_RELEASE",new(){["start_hold_token"]=holdToken,["run_token"]=runToken,["stop_fence"]=stopFence});
        }
        catch(Exception ex) {Error="Release outcome UNKNOWN: "+ex.Message;try {await runtime.SendAsync("STOP");}catch { /* Core lease remains the final SIM guard. */ }}
        finally {holdToken=null;runToken=null;}
    }
}
