using System.Diagnostics;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.Bridge;

/// <summary>Immutable, token-free snapshot of ICD-07 Exclusive Control Mastership state for Cobot PolyScope X.</summary>
public sealed record CobotControlAuthoritySnapshot(
    bool Connected, bool Supported, bool IdentityAwareTransport, string LocalClientId, ControlAuthorityClientKind LocalClientKind,
    ControlAuthorityPolicyMode PolicyMode, bool StrictMode, bool MastershipActive, bool IsLocalHolder, bool HeldByOther,
    string HolderClientId, string HolderClientKind, ulong LeaseEpoch, uint LeaseTtlMs, ulong RemainingTtlMs,
    string LastTransitionReason, string LastErrorCode, string LastErrorDetail)
{
    public bool CanDispatchMutators => Connected && (!Supported || IsLocalHolder || (!StrictMode && !MastershipActive));
    public static CobotControlAuthoritySnapshot Disconnected(string localClientId, bool identityAwareTransport) =>
        new(false, false, identityAwareTransport, localClientId, ControlAuthorityClientKind.HmiCobot,
            ControlAuthorityPolicyMode.CompatLeaseActivated, false, false, false, false, "", "", 0UL, 0u, 0UL, "disconnected", "", "");
}

internal readonly record struct CobotAuthorityUpdate(CobotControlAuthoritySnapshot Snapshot, bool Changed, bool LostMastership);

/// <summary>Modular ICD-07 mastership coordinator (D1-A). *Io methods run under _ioLock; _sync is a leaf lock with monotonic _epoch.</summary>
internal sealed class CobotMastershipCoordinator
{
    private static readonly HashSet<string> ReadOnlyCommands = new(StringComparer.Ordinal)
    {
        "PING", "HELLO", "GET_CONTROLLER_CAPABILITIES", "GET_CONTROL_AUTHORITY_STATE", "GET_STATUS", "GET_JOINT_POSITIONS",
        "GET_ROBOT_CATALOG", "GET_ACTIVE_ROBOT", "GET_TOOL_LIST", "GET_STAGED_WELD_JOB", "GET_IO_STATE", "GET_WELD_STATE",
        "GET_EXTERNAL_AXES", "GET_CALIBRATION_STATE", "GET_HAND_EYE_STATE", "GET_SCAN_STATE", "GET_SEAM_TRACKING_STATE",
        "GET_WORKCELL_6D_STATE", "GET_MULTISEAM_CAD_ZONE_STATE", "GET_WAVE7_CELL_SPLINE_STATE", "GET_WAVE8_CELL_OPS_STATE",
        "GET_WORKSPACE_ZONES", "GET_DATAPLANE_STATE", "GET_RT_QUALIFICATION_SNAPSHOT", "GET_BACKWARD_TRACE_STATE", "GET_CALLER_STACK",
        "GET_INTERRUPT_TABLE", "GET_DIGITAL_IO_BANK", "GET_SKILL_TEMPLATE_STATE", "GET_VLA_STREAM_STATE", "GET_MODEL_REGISTRY",
        "QUERY_LOGBOOK", "PROGRAM_CATALOG_LIST", "PROGRAM_SOURCE_GET", "WELD_RECIPE_CATALOG_LIST", "WELD_RECIPE_CATALOG_GET",
        "WELD_WEAVE_CATALOG_LIST", "WELD_WEAVE_CATALOG_GET"
    };
    private readonly object _sync = new();
    private readonly ZmtpIpcV11Client _client;
    private readonly bool _supportsClientIdentity;
    private readonly Func<long> _clock;
    private CobotControlAuthoritySnapshot _snapshot;
    private CobotControlAuthoritySnapshot? _pendingNotify;
    private long _lastRenewMs, _epoch;

    public CobotMastershipCoordinator(ZmtpIpcV11Client client, bool supportsClientIdentity, string? clientId = null, Func<long>? clockMs = null)
    {
        _client = client ?? throw new ArgumentNullException(nameof(client));
        _supportsClientIdentity = supportsClientIdentity;
        _clock = clockMs ?? (() => Environment.TickCount64);
        string resolved = string.IsNullOrWhiteSpace(clientId) ? "cobot-hmi-" + Guid.NewGuid().ToString("N")[..8] : clientId.Trim();
        if (!ControlAuthorityCodec.IsSafeClientId(resolved)) throw new ArgumentException("Invalid Cobot client_id.", nameof(clientId));
        LocalClientId = resolved;
        _snapshot = CobotControlAuthoritySnapshot.Disconnected(LocalClientId, _supportsClientIdentity);
    }

    public string LocalClientId { get; }
    public bool HasLocalLease => _client.IsConnected && _client.HasActiveMastershipLease;
    public bool HasPendingNotify { get { lock (_sync) return _pendingNotify is not null; } }
    public CobotControlAuthoritySnapshot Snapshot { get { lock (_sync) return _snapshot; } }
    public CobotControlAuthoritySnapshot? DrainPendingNotify() { lock (_sync) { var p = _pendingNotify; _pendingNotify = null; return p; } }
    public static long ComputeRenewalIntervalMs(uint leaseTtlMs) => Math.Clamp((long)(leaseTtlMs / 3U), 80L, 3000L);
    public static bool IsReadOnlyCommand(string type) => ReadOnlyCommands.Contains(type);
    public static bool IsEmergencyStopCommand(string type, JsonObject? payload = null) =>
        type is "JOG_STOP" or "STOP_JOB" or "STOP_HOMING" or "WELD_ARC_STOP" or "DISARM_VLA_STREAM" or "ESTOP" ||
        (string.Equals(type, "JOG_KEEPALIVE", StringComparison.Ordinal) &&
         payload?["deadman_held"] is JsonValue dv && dv.TryGetValue(out bool held) && !held);
    public bool NeedsLocalLeaseReconciliation() { lock (_sync) return _snapshot.Connected && _snapshot.IsLocalHolder && !_client.HasActiveMastershipLease; }
    public void PrepareClientIdentityForConnectIo() { if (_supportsClientIdentity) _client.ConfigureClientIdentity(LocalClientId, ControlAuthorityClientKind.HmiCobot); else _client.ClearClientIdentity(); }
    public CobotAuthorityUpdate OnConnectedLocked(long sessionEpoch, ControllerAuthorityCapabilitiesDto? authCaps)
    { lock (_sync) { if (sessionEpoch <= _epoch || !_client.IsConnected) return new(_snapshot, false, false); _epoch = sessionEpoch; return CommitLocked(BuildFromCapabilities(authCaps, null, true), resetRenewClock: true); } }
    public CobotAuthorityUpdate OnDisconnectedLocked(long nextEpoch)
    { lock (_sync) { _epoch = Math.Max(_epoch, nextEpoch); return CommitLocked(CobotControlAuthoritySnapshot.Disconnected(LocalClientId, _supportsClientIdentity), resetRenewClock: true); } }
    public CobotAuthorityUpdate ReconcileFromCapabilities(ControllerAuthorityCapabilitiesDto? authCaps)
    { lock (_sync) { if (!_snapshot.Connected || !_client.IsConnected) return new(_snapshot, false, false); var next = BuildFromCapabilities(authCaps, _snapshot, false); return CommitLocked(next, resetRenewClock: !next.IsLocalHolder); } }
    public bool IsBackgroundRenewalDue()
    {
        if (!_supportsClientIdentity || !_client.IsConnected || _client.ActiveMastershipLease is not { } lease) return false;
        long last; lock (_sync) { if (!_snapshot.Connected || !_snapshot.IsLocalHolder) return false; last = _lastRenewMs; }
        return _clock() - last >= ComputeRenewalIntervalMs(lease.LeaseTtlMs);
    }

    public (bool Success, CobotAuthorityUpdate Update) AcquireIo(uint? leaseTtlMs, bool force, string? adminPasscode, int timeoutMs)
    {
        long opEpoch = ReadEpoch();
        if (!_client.IsConnected) return (false, new(Snapshot, false, false));
        if (!_supportsClientIdentity) return (false, CommitError(opEpoch, "IDENTITY_TRANSPORT_UNSUPPORTED", "transport_lacks_identity_extension"));
        if (leaseTtlMs is { } reqTtl && !ControlAuthorityCodec.IsValidLeaseTtlMs(reqTtl))
            return (false, CommitError(opEpoch, "INVALID_LEASE_TTL", "lease_ttl_ms_must_be_250_to_10000"));
        if (force && (string.IsNullOrEmpty(adminPasscode) || Encoding.UTF8.GetByteCount(adminPasscode) > ControlAuthorityConstants.MaxPasscodeBytes || adminPasscode.Contains('\0')))
            return (false, CommitError(opEpoch, "INVALID_ADMIN_PASSCODE", "admin_passcode_required_max_256_bytes"));
        var acq = _client.AcquireControlMastership(LocalClientId, ControlAuthorityClientKind.HmiCobot, leaseTtlMs, force, adminPasscode, timeoutMs);
        if (acq is null) return (false, FailOrRefreshIo(timeoutMs, "ACQUIRE_FAILED", opEpoch));
        return CommitIfEpoch(opEpoch, cur => MakeState(true, cur.PolicyMode, cur.StrictMode, true, true, acq.ClientId,
            ControlAuthorityCodec.ToWireString(acq.ClientKind), acq.LeaseEpoch, acq.LeaseTtlMs, acq.RemainingTtlMs,
            acq.ForceTakeover ? "force_takeover" : "acquired", "", ""), setRenewNow: true);
    }
    public (bool Success, CobotAuthorityUpdate Update) ReleaseIo(int timeoutMs)
    {
        long opEpoch = ReadEpoch();
        if (!_client.IsConnected) return (false, new(Snapshot, false, false));
        if (!_client.HasActiveMastershipLease) return (false, RefreshStateIo(timeoutMs, opEpochOverride: opEpoch));
        var rel = _client.ReleaseControlMastership(timeoutMs);
        if (rel is null) return (false, FailOrRefreshIo(timeoutMs, "RELEASE_FAILED", opEpoch));
        return CommitIfEpoch(opEpoch, cur => MakeState(true, cur.PolicyMode, cur.StrictMode, false, false, "", "", rel.LeaseEpoch, 0u, 0UL, "released", "", ""), resetRenew: true);
    }
    public CobotAuthorityUpdate TryBackgroundRenewIo(int timeoutMs)
    {
        long opEpoch = ReadEpoch();
        if (!IsBackgroundRenewalDue()) return new(Snapshot, false, false);
        var sw = Stopwatch.StartNew();
        int renewBudget = Math.Max(15, timeoutMs);
        var ren = _client.RenewControlMastership(timeoutMs: renewBudget);
        if (ren is not null)
            return CommitIfEpoch(opEpoch, cur => cur with { Supported = true, MastershipActive = true, IsLocalHolder = true, HeldByOther = false,
                HolderClientId = ren.ClientId, HolderClientKind = ControlAuthorityCodec.ToWireString(ren.ClientKind),
                LeaseEpoch = ren.LeaseEpoch, LeaseTtlMs = ren.LeaseTtlMs, RemainingTtlMs = ren.RemainingTtlMs, LastErrorCode = "", LastErrorDetail = "" }, setRenewNow: true).Update;
        int rem = renewBudget - (int)sw.ElapsedMilliseconds;
        var upd = !_client.IsConnected ? new(Snapshot, false, false)
            : rem >= 15 ? FailOrRefreshIo(rem, "RENEW_FAILED", opEpoch)
            : CommitError(opEpoch, string.IsNullOrEmpty(_client.LastAuthorityErrorCode) ? "RENEW_FAILED" : _client.LastAuthorityErrorCode, _client.LastAuthorityErrorDetail);
        if (upd.Snapshot.IsLocalHolder && _client.ActiveMastershipLease is { } curLease)
            lock (_sync) { if (_epoch == opEpoch) _lastRenewMs = _clock() - ComputeRenewalIntervalMs(curLease.LeaseTtlMs) + 40L; }
        return upd;
    }
    public CobotAuthorityUpdate RefreshStateIo(int timeoutMs, string? preserveErrorCode = null, string? preserveErrorDetail = null, long? opEpochOverride = null)
    {
        long opEpoch = opEpochOverride ?? ReadEpoch();
        if (!_client.IsConnected) return new(Snapshot, false, false);
        CobotControlAuthoritySnapshot cur; lock (_sync) { if (_epoch != opEpoch) return new(_snapshot, false, false); cur = _snapshot; }
        if (!cur.Supported && !(_client.LastCapabilities?.ControlAuthority.MastershipLeaseSupported ?? false))
            return string.IsNullOrEmpty(preserveErrorCode) ? new(cur, false, false) : CommitError(opEpoch, preserveErrorCode, preserveErrorDetail ?? "");
        var dto = _client.GetControlAuthorityState(Math.Max(10, timeoutMs));
        if (dto is not null)
            return CommitIfEpoch(opEpoch, _ =>
            {
                var a = dto.Authority; bool isLocal = IsLocalLeaseMatch(a);
                return MakeState(a.MastershipLeaseSupported, dto.PolicyMode, a.MastershipStrictMode, a.MastershipActive, isLocal,
                    a.MastershipActive ? a.MastershipClientId : "", a.MastershipActive ? a.MastershipClientKind : "",
                    a.MastershipEpoch, a.MastershipActive ? a.MastershipLeaseTtlMs : 0u, a.MastershipActive ? dto.RemainingTtlMs : 0UL,
                    dto.LastTransitionReason, preserveErrorCode ?? "", preserveErrorDetail ?? "");
            }, resetRenew: !IsLocalLeaseMatch(dto.Authority)).Update;
        if (!_client.IsConnected) return new(Snapshot, false, false);
        string err = !string.IsNullOrEmpty(preserveErrorCode) ? preserveErrorCode : (string.IsNullOrEmpty(_client.LastAuthorityErrorCode) ? "AUTHORITY_REFRESH_FAILED" : _client.LastAuthorityErrorCode);
        return CommitError(opEpoch, err, !string.IsNullOrEmpty(preserveErrorDetail) ? preserveErrorDetail : _client.LastAuthorityErrorDetail);
    }

    private (bool Committed, CobotAuthorityUpdate Update) CommitIfEpoch(long opEpoch, Func<CobotControlAuthoritySnapshot, CobotControlAuthoritySnapshot> build, bool setRenewNow = false, bool resetRenew = false)
    { lock (_sync) { return (_epoch != opEpoch || !_client.IsConnected) ? (false, new(_snapshot, false, false)) : (true, CommitLocked(build(_snapshot), setRenewNow, resetRenew)); } }
    private CobotAuthorityUpdate FailOrRefreshIo(int timeoutMs, string fallbackErr, long opEpoch) =>
        !_client.IsConnected ? new(Snapshot, false, false)
        : RefreshStateIo(timeoutMs, string.IsNullOrEmpty(_client.LastAuthorityErrorCode) ? fallbackErr : _client.LastAuthorityErrorCode, _client.LastAuthorityErrorDetail, opEpoch);
    private long ReadEpoch() { lock (_sync) return _epoch; }
    private bool IsLocalLeaseMatch(ControllerAuthorityCapabilitiesDto a) =>
        _client.ActiveMastershipLease is { } local && a.MastershipActive &&
        string.Equals(a.MastershipClientId, LocalClientId, StringComparison.Ordinal) && a.MastershipEpoch == local.LeaseEpoch;
    private CobotControlAuthoritySnapshot MakeState(bool sup, ControlAuthorityPolicyMode pol, bool str, bool act, bool loc, string hid, string hkd, ulong ep, uint ttl, ulong rem, string rsn, string ec, string ed) =>
        new(true, sup, _supportsClientIdentity, LocalClientId, ControlAuthorityClientKind.HmiCobot, pol, str, act, loc, act && !loc, hid, hkd, ep, ttl, rem, rsn, ec, ed);
    private CobotControlAuthoritySnapshot BuildFromCapabilities(ControllerAuthorityCapabilitiesDto? a, CobotControlAuthoritySnapshot? cur, bool clearError)
    {
        string ec = clearError ? "" : (cur?.LastErrorCode ?? ""), ed = clearError ? "" : (cur?.LastErrorDetail ?? "");
        if (a is null || !a.MastershipLeaseSupported)
            return MakeState(false, ControlAuthorityPolicyMode.CompatLeaseActivated, false, false, false, "", "", 0UL, 0u, 0UL, "legacy_no_lease", ec, ed);
        bool isLocal = IsLocalLeaseMatch(a);
        var pol = a.MastershipStrictMode ? ControlAuthorityPolicyMode.StrictMastershipRequired : ControlAuthorityPolicyMode.CompatLeaseActivated;
        ulong rem = isLocal && _client.ActiveMastershipLease is { } l ? l.LastKnownRemainingTtlMs : (a.MastershipActive ? a.MastershipLeaseTtlMs : 0UL);
        return MakeState(true, pol, a.MastershipStrictMode, a.MastershipActive, isLocal, a.MastershipActive ? a.MastershipClientId : "",
            a.MastershipActive ? a.MastershipClientKind : "", a.MastershipEpoch, a.MastershipActive ? a.MastershipLeaseTtlMs : 0u, rem, cur is { Connected: true } ? cur.LastTransitionReason : "connected", ec, ed);
    }
    private CobotAuthorityUpdate CommitError(long opEpoch, string errorCode, string errorDetail) =>
        CommitIfEpoch(opEpoch, cur =>
        {
            bool isLocal = _client.HasActiveMastershipLease && cur.IsLocalHolder, clearSelf = !isLocal && string.Equals(cur.HolderClientId, LocalClientId, StringComparison.Ordinal);
            return cur with { MastershipActive = !clearSelf && cur.MastershipActive, IsLocalHolder = isLocal, HeldByOther = !clearSelf && cur.MastershipActive && !isLocal,
                HolderClientId = clearSelf ? "" : cur.HolderClientId, HolderClientKind = clearSelf ? "" : cur.HolderClientKind,
                LeaseTtlMs = clearSelf ? 0u : cur.LeaseTtlMs, RemainingTtlMs = clearSelf ? 0UL : cur.RemainingTtlMs, LastErrorCode = errorCode, LastErrorDetail = errorDetail };
        }, resetRenew: !_client.HasActiveMastershipLease).Update;
    private CobotAuthorityUpdate CommitLocked(CobotControlAuthoritySnapshot next, bool setRenewClockNow = false, bool resetRenewClock = false)
    {
        bool changed = _snapshot != next, lost = (_snapshot.IsLocalHolder && !next.IsLocalHolder) || (_snapshot.CanDispatchMutators && !next.CanDispatchMutators);
        _snapshot = next; if (changed) _pendingNotify = next;
        if (setRenewClockNow) _lastRenewMs = _clock(); else if (resetRenewClock) _lastRenewMs = 0L;
        return new(next, changed, lost);
    }
}
