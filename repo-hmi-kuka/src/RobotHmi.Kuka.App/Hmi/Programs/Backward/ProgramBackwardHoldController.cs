using System.Text.Json;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Programs;

/// <summary>
/// Enforces KSS 8.3 §8.12.1 / §8.12.2 T1 250 ms deadman-leased Start backwards (#BSTEP) hold,
/// renew, expiry-stop, and release-to-stop invariants.
/// </summary>
public sealed class ProgramBackwardHoldController(
    HmiSimRuntimeClient runtime,
    IIpcClientService? ipc = null)
{
    public const int DefaultLeaseMs = 250;

    private readonly HmiSimRuntimeClient _runtime = runtime;
    private readonly IIpcClientService? _ipc = ipc;
    private string? _capturedContext;

    public bool IsHeld { get; private set; }
    public bool NeedsRelease { get; private set; }
    public int LeaseRemainingMs { get; private set; }
    public string? LastError { get; private set; }

    private bool IsT1WithVirtualEnable()
    {
        if (!_runtime.Fresh || _runtime.Facts is not { } f) return false;
        var mode = f.TryGetProperty("sim_mode", out var m) ? m.GetString() : "";
        if (mode != "T1") return false;
        bool vEn = f.TryGetProperty("virtual_enable", out var ve) && ve.ValueKind == JsonValueKind.True;
        bool jog = f.TryGetProperty("jog_moving", out var jm) && jm.ValueKind == JsonValueKind.True;
        return vEn && !jog;
    }

    public Task<bool> BeginHoldAsync(
        bool policyEnable,
        int policyMovements,
        bool policyWarning,
        bool warningAlreadyAcked,
        int availableTraceCount)
    {
        if (IsHeld || NeedsRelease)
        {
            LastError = "Release Start backwards key before starting the next #BSTEP block";
            return Task.FromResult(false);
        }
        if (!IsT1WithVirtualEnable())
        {
            LastError = "Start backwards requires T1 mode with virtual Enabling switch held (KSS 8.3 §8.12.2)";
            return Task.FromResult(false);
        }
        if (!policyEnable || policyMovements <= 0)
        {
            LastError = "Start backwards deactivated by cold-reloaded BACKWARD_STEP policy";
            return Task.FromResult(false);
        }
        if (policyWarning && !warningAlreadyAcked)
        {
            NeedsRelease = true;
            LastError = "Caution! Robot is moving backwards.";
            return Task.FromResult(false);
        }
        if (availableTraceCount <= 0)
        {
            LastError = "BACKWARD_NO_TRACE: Backward motion not possible — no trace available";
            return Task.FromResult(false);
        }

        _capturedContext = _runtime.CaptureContext;
        IsHeld = true;
        NeedsRelease = true;
        LeaseRemainingMs = DefaultLeaseMs;
        LastError = null;
        return Task.FromResult(true);
    }

    public bool RenewLease()
    {
        if (!IsHeld || LeaseRemainingMs <= 0 || !IsT1WithVirtualEnable() ||
            _capturedContext != _runtime.CaptureContext)
        {
            IsHeld = false;
            LeaseRemainingMs = 0;
            LastError = "T1 Start backwards 250 ms deadman lease lost or context drifted";
            return false;
        }
        LeaseRemainingMs = DefaultLeaseMs;
        return true;
    }

    public void CompleteExactStop()
    {
        IsHeld = false;
        LeaseRemainingMs = 0;
        // NeedsRelease stays true until ReleaseHoldAsync so each #BSTEP requires a fresh press
    }

    public async Task ExpireLeaseAsync()
    {
        bool wasHeld = IsHeld;
        IsHeld = false;
        LeaseRemainingMs = 0;
        LastError = "T1 250 ms Start backwards deadman lease expired -> immediate stop!";
        if (wasHeld)
            await SendSafeStopAsync();
    }

    public async Task ReleaseHoldAsync()
    {
        bool wasHeld = IsHeld;
        IsHeld = false;
        NeedsRelease = false;
        LeaseRemainingMs = 0;
        if (wasHeld)
        {
            LastError = "Start backwards key released -> immediate T1 stop on path.";
            await SendSafeStopAsync();
        }
    }

    private async Task SendSafeStopAsync()
    {
        try
        {
            if (_ipc != null)
                await _runtime.SendAsync("STOP", syncAfter: false);
        }
        catch
        {
            // Core 250 ms lease remains final SIM guard on transport fault.
        }
    }
}
