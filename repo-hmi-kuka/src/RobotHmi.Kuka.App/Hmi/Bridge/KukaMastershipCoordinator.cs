using System.Text;
using RobotHmi.Protocol;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>Immutable, token-free snapshot of ICD-07 Exclusive Control Mastership state for KUKA SmartHMI.</summary>
public sealed record KukaControlAuthoritySnapshot(
    bool Connected, bool Supported, bool IdentityAwareTransport, string LocalClientId, ControlAuthorityClientKind LocalClientKind,
    ControlAuthorityPolicyMode PolicyMode, bool StrictMode, bool MastershipActive, bool IsLocalHolder, bool HeldByOther,
    string HolderClientId, string HolderClientKind, ulong LeaseEpoch, uint LeaseTtlMs, ulong RemainingTtlMs,
    string LastTransitionReason, string LastErrorCode, string LastErrorDetail)
{
    public bool CanDispatchMutators => Connected && (!Supported || IsLocalHolder || (!StrictMode && !MastershipActive));
    public static KukaControlAuthoritySnapshot Disconnected(string localClientId, bool identityAwareTransport) =>
        new(false, false, identityAwareTransport, localClientId, ControlAuthorityClientKind.HmiKuka,
            ControlAuthorityPolicyMode.CompatLeaseActivated, false, false, false, false, "", "", 0UL, 0u, 0UL, "disconnected", "", "");
}

internal readonly record struct KukaAuthorityUpdate(KukaControlAuthoritySnapshot Snapshot, bool Changed, bool LostMastership);

/// <summary>Modular ICD-07 mastership coordinator (D1-A). *Io methods run under _ioLock; _sync is a leaf lock with monotonic _epoch.</summary>
internal sealed class KukaMastershipCoordinator
{
    private readonly object _sync = new();
    private readonly ZmtpIpcV11Client _client;
    private readonly bool _supportsClientIdentity;
    private readonly Func<long> _clock;
    private KukaControlAuthoritySnapshot _snapshot;
    private KukaControlAuthoritySnapshot? _pendingNotify;
    private long _lastRenewMs, _epoch;

    public KukaMastershipCoordinator(ZmtpIpcV11Client client, bool supportsClientIdentity, string? clientId = null, Func<long>? clockMs = null)
    {
        _client = client ?? throw new ArgumentNullException(nameof(client));
        _supportsClientIdentity = supportsClientIdentity;
        _clock = clockMs ?? (() => Environment.TickCount64);
        string resolved = string.IsNullOrWhiteSpace(clientId) ? "kuka-hmi-" + Guid.NewGuid().ToString("N")[..8] : clientId.Trim();
        if (!ControlAuthorityCodec.IsSafeClientId(resolved)) throw new ArgumentException("Invalid KUKA client_id.", nameof(clientId));
        LocalClientId = resolved;
        _snapshot = KukaControlAuthoritySnapshot.Disconnected(LocalClientId, _supportsClientIdentity);
    }

    public string LocalClientId { get; }
    public bool HasLocalLease => _client.IsConnected && _client.HasActiveMastershipLease;
    public KukaControlAuthoritySnapshot Snapshot { get { lock (_sync) return _snapshot; } }
    public KukaControlAuthoritySnapshot? DrainPendingNotify() { lock (_sync) { var p = _pendingNotify; _pendingNotify = null; return p; } }
    public static long ComputeRenewalIntervalMs(uint leaseTtlMs) => Math.Clamp((long)(leaseTtlMs / 3U), 80L, 3000L);
    public bool NeedsLocalLeaseReconciliation() { lock (_sync) return _snapshot.Connected && _snapshot.IsLocalHolder && !_client.HasActiveMastershipLease; }

    public void PrepareClientIdentityForConnectIo()
    {
        if (_supportsClientIdentity) _client.ConfigureClientIdentity(LocalClientId, ControlAuthorityClientKind.HmiKuka);
        else _client.ClearClientIdentity();
    }
    public KukaAuthorityUpdate OnConnectedLocked(long sessionEpoch, ControllerAuthorityCapabilitiesDto? authCaps)
    {
        lock (_sync)
        {
            if (sessionEpoch <= _epoch || !_client.IsConnected) return new(_snapshot, false, false);
            _epoch = sessionEpoch;
            return CommitLocked(BuildFromCapabilities(authCaps, cur: null, clearError: true), resetRenewClock: true);
        }
    }
    public KukaAuthorityUpdate OnDisconnectedLocked(long nextEpoch)
    {
        lock (_sync) { _epoch = Math.Max(_epoch + 1, nextEpoch); return CommitLocked(KukaControlAuthoritySnapshot.Disconnected(LocalClientId, _supportsClientIdentity), resetRenewClock: true); }
    }
    public KukaAuthorityUpdate ReconcileFromCapabilities(ControllerAuthorityCapabilitiesDto? authCaps)
    {
        lock (_sync)
        {
            if (!_snapshot.Connected || !_client.IsConnected) return new(_snapshot, false, false);
            var next = BuildFromCapabilities(authCaps, _snapshot, clearError: false);
            return CommitLocked(next, resetRenewClock: !next.IsLocalHolder);
        }
    }
    public bool IsBackgroundRenewalDue()
    {
        if (!_supportsClientIdentity || !_client.IsConnected || _client.ActiveMastershipLease is not { } lease) return false;
        long last; lock (_sync) { if (!_snapshot.Connected || !_snapshot.IsLocalHolder) return false; last = _lastRenewMs; }
        return _clock() - last >= ComputeRenewalIntervalMs(lease.LeaseTtlMs);
    }

    public (bool Success, KukaAuthorityUpdate Update) AcquireIo(uint? leaseTtlMs, bool force, string? adminPasscode, int timeoutMs)
    {
        long opEpoch = ReadEpoch();
        if (!_client.IsConnected) return (false, new(Snapshot, false, false));
        if (!_supportsClientIdentity) return (false, CommitError(opEpoch, "IDENTITY_TRANSPORT_UNSUPPORTED", "transport_lacks_identity_extension"));
        if (leaseTtlMs is { } reqTtl && !ControlAuthorityCodec.IsValidLeaseTtlMs(reqTtl))
            return (false, CommitError(opEpoch, "INVALID_LEASE_TTL", "lease_ttl_ms_must_be_250_to_10000"));
        if (force && (string.IsNullOrEmpty(adminPasscode) || Encoding.UTF8.GetByteCount(adminPasscode) > ControlAuthorityConstants.MaxPasscodeBytes || adminPasscode.Contains('\0')))
            return (false, CommitError(opEpoch, "INVALID_ADMIN_PASSCODE", "admin_passcode_required_max_256_bytes"));
        var acq = _client.AcquireControlMastership(LocalClientId, ControlAuthorityClientKind.HmiKuka, leaseTtlMs, force, adminPasscode, timeoutMs);
        if (acq is null) return (false, FailOrRefreshIo(timeoutMs, "ACQUIRE_FAILED", opEpoch));
        return CommitIfEpoch(opEpoch, cur => MakeState(true, cur.PolicyMode, cur.StrictMode, true, true, acq.ClientId,
            ControlAuthorityCodec.ToWireString(acq.ClientKind), acq.LeaseEpoch, acq.LeaseTtlMs, acq.RemainingTtlMs,
            acq.ForceTakeover ? "force_takeover" : "acquired", "", ""), setRenewNow: true);
    }

    public (bool Success, KukaAuthorityUpdate Update) ReleaseIo(int timeoutMs)
    {
        long opEpoch = ReadEpoch();
        if (!_client.IsConnected) return (false, new(Snapshot, false, false));
        if (!_client.HasActiveMastershipLease) return (false, RefreshStateIo(timeoutMs, opEpochOverride: opEpoch));
        var rel = _client.ReleaseControlMastership(timeoutMs);
        if (rel is null) return (false, FailOrRefreshIo(timeoutMs, "RELEASE_FAILED", opEpoch));
        return CommitIfEpoch(opEpoch, cur => MakeState(true, cur.PolicyMode, cur.StrictMode, false, false, "", "", rel.LeaseEpoch, 0u, 0UL, "released", "", ""), resetRenew: true);
    }

    public KukaAuthorityUpdate TryBackgroundRenewIo(int timeoutMs)
    {
        long opEpoch = ReadEpoch();
        if (!IsBackgroundRenewalDue()) return new(Snapshot, false, false);
        var ren = _client.RenewControlMastership(timeoutMs: timeoutMs);
        if (ren is not null)
            return CommitIfEpoch(opEpoch, cur => cur with { Supported = true, MastershipActive = true, IsLocalHolder = true, HeldByOther = false,
                HolderClientId = ren.ClientId, HolderClientKind = ControlAuthorityCodec.ToWireString(ren.ClientKind),
                LeaseEpoch = ren.LeaseEpoch, LeaseTtlMs = ren.LeaseTtlMs, RemainingTtlMs = ren.RemainingTtlMs, LastErrorCode = "", LastErrorDetail = "" }, setRenewNow: true).Update;
        var upd = FailOrRefreshIo(timeoutMs, "RENEW_FAILED", opEpoch);
        if (upd.Snapshot.IsLocalHolder && _client.ActiveMastershipLease is { } curLease)
            lock (_sync) { if (_epoch == opEpoch) _lastRenewMs = _clock() - ComputeRenewalIntervalMs(curLease.LeaseTtlMs) + 40L; }
        return upd;
    }

    public KukaAuthorityUpdate RefreshStateIo(int timeoutMs, string? preserveErrorCode = null, string? preserveErrorDetail = null, long? opEpochOverride = null)
    {
        long opEpoch = opEpochOverride ?? ReadEpoch();
        if (!_client.IsConnected) return new(Snapshot, false, false);
        KukaControlAuthoritySnapshot cur; lock (_sync) { if (_epoch != opEpoch) return new(_snapshot, false, false); cur = _snapshot; }
        if (!cur.Supported && !(_client.LastCapabilities?.ControlAuthority.MastershipLeaseSupported ?? false))
            return string.IsNullOrEmpty(preserveErrorCode) ? new(cur, false, false) : CommitError(opEpoch, preserveErrorCode, preserveErrorDetail ?? "");
        var dto = _client.GetControlAuthorityState(timeoutMs);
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

    private (bool Committed, KukaAuthorityUpdate Update) CommitIfEpoch(long opEpoch, Func<KukaControlAuthoritySnapshot, KukaControlAuthoritySnapshot> build, bool setRenewNow = false, bool resetRenew = false)
    {
        lock (_sync) { return (_epoch != opEpoch || !_client.IsConnected) ? (false, new(_snapshot, false, false)) : (true, CommitLocked(build(_snapshot), setRenewNow, resetRenew)); }
    }
    private KukaAuthorityUpdate FailOrRefreshIo(int timeoutMs, string fallbackErr, long opEpoch) =>
        !_client.IsConnected ? new(Snapshot, false, false)
        : RefreshStateIo(timeoutMs, string.IsNullOrEmpty(_client.LastAuthorityErrorCode) ? fallbackErr : _client.LastAuthorityErrorCode, _client.LastAuthorityErrorDetail, opEpoch);
    private long ReadEpoch() { lock (_sync) return _epoch; }
    private bool IsLocalLeaseMatch(ControllerAuthorityCapabilitiesDto a) =>
        _client.ActiveMastershipLease is { } local && a.MastershipActive &&
        string.Equals(a.MastershipClientId, LocalClientId, StringComparison.Ordinal) && a.MastershipEpoch == local.LeaseEpoch;
    private KukaControlAuthoritySnapshot MakeState(
        bool supported, ControlAuthorityPolicyMode policy, bool strict, bool active, bool isLocal,
        string holderId, string holderKind, ulong epoch, uint ttlMs, ulong remMs, string reason, string errCode, string errDetail) =>
        new(true, supported, _supportsClientIdentity, LocalClientId, ControlAuthorityClientKind.HmiKuka,
            policy, strict, active, isLocal, active && !isLocal, holderId, holderKind, epoch, ttlMs, remMs, reason, errCode, errDetail);
    private KukaControlAuthoritySnapshot BuildFromCapabilities(ControllerAuthorityCapabilitiesDto? a, KukaControlAuthoritySnapshot? cur, bool clearError)
    {
        string ec = clearError ? "" : (cur?.LastErrorCode ?? ""), ed = clearError ? "" : (cur?.LastErrorDetail ?? "");
        if (a is null || !a.MastershipLeaseSupported)
            return MakeState(false, ControlAuthorityPolicyMode.CompatLeaseActivated, false, false, false, "", "", 0UL, 0u, 0UL, "legacy_no_lease", ec, ed);
        bool isLocal = IsLocalLeaseMatch(a);
        var pol = a.MastershipStrictMode ? ControlAuthorityPolicyMode.StrictMastershipRequired : ControlAuthorityPolicyMode.CompatLeaseActivated;
        ulong rem = isLocal && _client.ActiveMastershipLease is { } l ? l.LastKnownRemainingTtlMs : (a.MastershipActive ? a.MastershipLeaseTtlMs : 0UL);
        return MakeState(true, pol, a.MastershipStrictMode, a.MastershipActive, isLocal,
            a.MastershipActive ? a.MastershipClientId : "", a.MastershipActive ? a.MastershipClientKind : "",
            a.MastershipEpoch, a.MastershipActive ? a.MastershipLeaseTtlMs : 0u, rem, cur is { Connected: true } ? cur.LastTransitionReason : "connected", ec, ed);
    }
    private KukaAuthorityUpdate CommitError(long opEpoch, string errorCode, string errorDetail) =>
        CommitIfEpoch(opEpoch, cur =>
        {
            bool isLocal = _client.HasActiveMastershipLease && cur.IsLocalHolder;
            bool clearSelf = !isLocal && string.Equals(cur.HolderClientId, LocalClientId, StringComparison.Ordinal);
            return cur with { MastershipActive = !clearSelf && cur.MastershipActive, IsLocalHolder = isLocal,
                HeldByOther = !clearSelf && cur.MastershipActive && !isLocal,
                HolderClientId = clearSelf ? "" : cur.HolderClientId, HolderClientKind = clearSelf ? "" : cur.HolderClientKind,
                LeaseTtlMs = clearSelf ? 0u : cur.LeaseTtlMs, RemainingTtlMs = clearSelf ? 0UL : cur.RemainingTtlMs,
                LastErrorCode = errorCode, LastErrorDetail = errorDetail };
        }, resetRenew: !_client.HasActiveMastershipLease).Update;
    private KukaAuthorityUpdate CommitLocked(KukaControlAuthoritySnapshot next, bool setRenewClockNow = false, bool resetRenewClock = false)
    {
        bool changed = _snapshot != next;
        bool lost = (_snapshot.IsLocalHolder && !next.IsLocalHolder) || (_snapshot.CanDispatchMutators && !next.CanDispatchMutators);
        _snapshot = next;
        if (changed) _pendingNotify = next;
        if (setRenewClockNow) _lastRenewMs = _clock(); else if (resetRenewClock) _lastRenewMs = 0L;
        return new(next, changed, lost);
    }
}
