using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using CommunityToolkit.Mvvm.ComponentModel;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.AutExt;

/// <summary>
/// Shared CONFIG_SIM runtime client for Gói B3 (E06-AUTEXT-CONFIG-R01 &amp; E06-AUTEXT-MONITOR-R01).
/// Wraps AUT_EXT_SYNC, AUT_EXT_SAVE, AUT_EXT_DECODE_DRYRUN, and AUT_EXT_HANDSHAKE_SIM.
/// Strictly maintains motion_dispatched == FALSE and leaves UI08-IO-R11 (SIM-map-r1) untouched.
/// </summary>
public sealed class AutExtRuntimeService : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly Dictionary<int, bool> _simInputs = new()
    {
        [33] = true,
        [34] = true,
        [35] = true,
        [38] = true
    };
    private bool _disposed;

    public AutExtRuntimeService(HmiSessionContext session)
    {
        _session = session;
        _session.Changed += OnSessionChanged;
        _session.Runtime.Changed += OnSessionChanged;
        ConfirmedPolicy = AutExtPolicyRecord.Default;
        Handshake = AutExtHandshakeSnapshot.Default;
        LastDecode = AutExtValidation.DecodePgnoLocal(ConfirmedPolicy, _simInputs);
    }

    public bool Fresh { get; private set; }
    public string Revision { get; private set; } = "autext-offline";
    public AutExtPolicyRecord ConfirmedPolicy { get; private set; }
    public AutExtHandshakeSnapshot Handshake { get; private set; }
    public PgnoDecodeSnapshot LastDecode { get; private set; }
    public bool MotionDispatched => false;
    public bool MoveEnable1025Blocked =>
        ConfirmedPolicy.MoveEnableInput == 1025 && ConfirmedPolicy.ChckMovena;
    public ObservableCollection<P00ErrorEntry> ErrFileEntries { get; } = [];
    public IReadOnlyDictionary<int, bool> SimInputs => _simInputs;

    public string RoleText =>
        _session.Runtime.Fresh && _session.Runtime.Facts is { } f && f.TryGetProperty("role", out var r)
            ? r.GetString() ?? "—"
            : "—";

    public string ModeText =>
        _session.Runtime.Fresh && _session.Runtime.Facts is { } f && f.TryGetProperty("sim_mode", out var m)
            ? m.GetString() ?? "—"
            : "—";

    public bool CanWriteConfig =>
        _session.Runtime.Fresh &&
        _session.Quality == HmiSourceQuality.Valid &&
        _session.Runtime.Facts is { } f &&
        f.TryGetProperty("role", out var r) && r.GetString() == "Expert" &&
        f.TryGetProperty("sim_mode", out var m) && m.GetString() is "T1" or "T2" &&
        (!f.TryGetProperty("worker_active", out var wa) || !wa.GetBoolean()) &&
        (!f.TryGetProperty("jog_moving", out var jm) || !jm.GetBoolean()) &&
        (!f.TryGetProperty("execution_state", out var es) || es.GetString() is "IDLE" or "STOPPED" or "COMPLETED");

    private void OnSessionChanged()
    {
        if (!_session.State.IsConnected || !_session.Runtime.Fresh)
        {
            Fresh = false;
            OnPropertyChanged(string.Empty);
        }
        else
        {
            OnPropertyChanged(nameof(RoleText));
            OnPropertyChanged(nameof(ModeText));
            OnPropertyChanged(nameof(CanWriteConfig));
        }
    }

    public void ToggleSimBit(int channel)
    {
        if (channel is 1025 or 1026 or < 1 or > 4096) return;
        _simInputs[channel] = !AutExtValidation.GetSimInputBit(_simInputs, channel);
        LastDecode = AutExtValidation.DecodePgnoLocal(ConfirmedPolicy, _simInputs);
        OnPropertyChanged(string.Empty);
    }

    public void SetSimBit(int channel, bool value)
    {
        if (channel is 1025 or 1026 or < 1 or > 4096) return;
        _simInputs[channel] = value;
        LastDecode = AutExtValidation.DecodePgnoLocal(ConfirmedPolicy, _simInputs);
        OnPropertyChanged(string.Empty);
    }

    private Dictionary<string, object?> BuildSimInputsPayload()
    {
        var map = new Dictionary<string, object?>();
        foreach (var (ch, bit) in _simInputs)
            map[ch.ToString(CultureInfo.InvariantCulture)] = bit;
        map[ConfirmedPolicy.MoveEnableInput.ToString(CultureInfo.InvariantCulture)] =
            AutExtValidation.GetSimInputBit(_simInputs, ConfirmedPolicy.MoveEnableInput);
        map[ConfirmedPolicy.DrivesOffInput.ToString(CultureInfo.InvariantCulture)] =
            AutExtValidation.GetSimInputBit(_simInputs, ConfirmedPolicy.DrivesOffInput);
        map[ConfirmedPolicy.IoActInput.ToString(CultureInfo.InvariantCulture)] =
            AutExtValidation.GetSimInputBit(_simInputs, ConfirmedPolicy.IoActInput);
        return map;
    }

    public async Task SyncAsync()
    {
        if (!_session.State.IsConnected && !_session.Runtime.Fresh) return;
        var res = await _session.Runtime.SendAsync("AUT_EXT_SYNC", syncAfter: false);
        ApplySyncJson(res);
    }

    public async Task<string> SavePolicyAsync(AutExtPolicyRecord candidate, string expectedRevision)
    {
        var check = AutExtValidation.ValidatePolicy(candidate);
        if (!check.IsValid) throw new InvalidOperationException(check.Error);
        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = expectedRevision,
            ["policy"] = candidate.ToDictionary()
        };
        var res = await _session.Runtime.SendAsync("AUT_EXT_SAVE", payload, syncAfter: false);
        if (res.TryGetProperty("motion_dispatched", out var md) && md.ValueKind == JsonValueKind.True)
            throw new InvalidOperationException("Safety invariant violated: AUT_EXT_SAVE reported motion_dispatched=TRUE");
        var rev = res.TryGetProperty("revision", out var rv) ? rv.GetString() ?? "" : "";
        await SyncAsync();
        return string.IsNullOrEmpty(rev) ? Revision : rev;
    }

    public async Task<PgnoDecodeSnapshot> DecodeDryRunAsync()
    {
        if (!_session.State.IsConnected && !_session.Runtime.Fresh)
        {
            var local = AutExtValidation.DecodePgnoLocal(ConfirmedPolicy, _simInputs);
            LastDecode = local;
            if (!local.Valid) PushLocalErr(local.P00ErrorByte, local.ErrorCodeSym, local.Reason);
            OnPropertyChanged(string.Empty);
            return local;
        }

        var res = await _session.Runtime.SendAsync("AUT_EXT_DECODE_DRYRUN",
            new() { ["sim_inputs"] = BuildSimInputsPayload() }, syncAfter: false);
        if (res.TryGetProperty("decode", out var decEl))
            LastDecode = PgnoDecodeSnapshot.FromJson(decEl);
        await SyncAsync();
        return LastDecode;
    }

    public async Task<AutExtHandshakeSnapshot> ResetOrInjectScenarioAsync(string cppScenario, bool reset = false)
    {
        if (!_session.State.IsConnected && !_session.Runtime.Fresh)
        {
            Handshake = AutExtHandshakeSnapshot.Default with { LastScenario = cppScenario };
            OnPropertyChanged(string.Empty);
            return Handshake;
        }
        var payload = reset
            ? new Dictionary<string, object?> { ["reset"] = true }
            : new Dictionary<string, object?> { ["fault_scenario"] = cppScenario };
        var res = await _session.Runtime.SendAsync("AUT_EXT_HANDSHAKE_SIM", payload, syncAfter: false);
        if (res.TryGetProperty("handshake", out var hsEl))
            Handshake = AutExtHandshakeSnapshot.FromJson(hsEl);
        OnPropertyChanged(string.Empty);
        return Handshake;
    }

    public async Task<AutExtHandshakeSnapshot> StepHandshakeAsync(string stepKind)
    {
        if (!_session.State.IsConnected && !_session.Runtime.Fresh) return Handshake;
        var simMap = BuildSimInputsPayload();
        double dtMs = 12.0;
        bool extEdge = false, pgnoEdge = false;

        switch (stepKind)
        {
            case "pulse-drives-on":
                await _session.Runtime.SendAsync("AUT_EXT_HANDSHAKE_SIM",
                    new() { ["fault_scenario"] = "CLEAR_SAFETY_GATES" }, syncAfter: false);
                simMap[ConfirmedPolicy.DrivesOnInput.ToString(CultureInfo.InvariantCulture)] = true;
                simMap[ConfirmedPolicy.MoveEnableInput.ToString(CultureInfo.InvariantCulture)] = true;
                dtMs = 24.0;
                break;
            case "edge-conf-mess":
                simMap[ConfirmedPolicy.MoveEnableInput.ToString(CultureInfo.InvariantCulture)] = true;
                simMap[ConfirmedPolicy.ConfMessInput.ToString(CultureInfo.InvariantCulture)] = false;
                await _session.Runtime.SendAsync("AUT_EXT_HANDSHAKE_SIM",
                    new() { ["sim_inputs"] = new Dictionary<string, object?>(simMap), ["dt_ms"] = 4.0 }, syncAfter: false);
                simMap[ConfirmedPolicy.ConfMessInput.ToString(CultureInfo.InvariantCulture)] = true;
                break;
            case "edge-ext-start":
                simMap[ConfirmedPolicy.MoveEnableInput.ToString(CultureInfo.InvariantCulture)] = true;
                extEdge = true;
                break;
            case "edge-pgno-valid":
                simMap[ConfirmedPolicy.MoveEnableInput.ToString(CultureInfo.InvariantCulture)] = true;
                pgnoEdge = true;
                break;
        }

        var res = await _session.Runtime.SendAsync("AUT_EXT_HANDSHAKE_SIM", new()
        {
            ["sim_inputs"] = simMap,
            ["dt_ms"] = dtMs,
            ["ext_start_edge"] = extEdge,
            ["pgno_valid_edge"] = pgnoEdge
        }, syncAfter: false);

        if (res.TryGetProperty("handshake", out var hsEl))
            Handshake = AutExtHandshakeSnapshot.FromJson(hsEl);
        await SyncAsync();
        return Handshake;
    }

    private void PushLocalErr(int code, string sym, string detail)
    {
        if (ErrFileEntries.Count >= 64) ErrFileEntries.RemoveAt(0);
        ErrFileEntries.Add(new(ErrFileEntries.Count + 1, code, sym, detail));
    }

    private void ApplySyncJson(JsonElement res)
    {
        if (res.ValueKind != JsonValueKind.Object) return;
        if (res.TryGetProperty("revision", out var rev) && rev.ValueKind == JsonValueKind.String)
            Revision = rev.GetString() ?? Revision;
        if (res.TryGetProperty("policy", out var pol))
            ConfirmedPolicy = AutExtPolicyRecord.FromJson(pol);
        if (res.TryGetProperty("handshake", out var hs))
            Handshake = AutExtHandshakeSnapshot.FromJson(hs);
        if (res.TryGetProperty("err_file", out var ef) && ef.ValueKind == JsonValueKind.Array)
        {
            ErrFileEntries.Clear();
            foreach (var item in ef.EnumerateArray())
            {
                long seq = item.TryGetProperty("seq", out var sq) && sq.TryGetInt64(out var n) ? n : 0;
                int code = item.TryGetProperty("code", out var cd) && cd.TryGetInt32(out var c) ? c : 0;
                string sym = item.TryGetProperty("symbol", out var sm) ? sm.GetString() ?? "" : "";
                string det = item.TryGetProperty("detail", out var dt) ? dt.GetString() ?? "" : "";
                ErrFileEntries.Add(new(seq, code, sym, det));
            }
        }
        LastDecode = AutExtValidation.DecodePgnoLocal(ConfirmedPolicy, _simInputs);
        Fresh = true;
        OnPropertyChanged(string.Empty);
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _session.Changed -= OnSessionChanged;
        _session.Runtime.Changed -= OnSessionChanged;
    }
}
