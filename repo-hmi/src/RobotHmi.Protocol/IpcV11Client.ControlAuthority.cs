using System.Text;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed partial class ZmtpIpcV11Client
{
    private string _clientId = "", _activeLeaseToken = "", _lastAuthorityErrorCode = "", _lastAuthorityErrorDetail = "";
    private ControlAuthorityClientKind _clientKind = ControlAuthorityClientKind.UnspecifiedLegacy;
    private ControlMastershipLeaseSnapshotDto? _activeLease;
    private ControlAuthorityStateDto? _lastAuthorityState;
    private ulong _leaseMutationSeq, _identityGen;

    public string ClientId { get { lock (_capSync) return _clientId; } }
    public ControlAuthorityClientKind ClientKind { get { lock (_capSync) return _clientKind; } }
    public bool HasActiveMastershipLease => ActiveMastershipLease is not null;
    public string LastAuthorityErrorCode { get { lock (_capSync) return _lastAuthorityErrorCode; } }
    public string LastAuthorityErrorDetail { get { lock (_capSync) return _lastAuthorityErrorDetail; } }
    public ControlMastershipLeaseSnapshotDto? ActiveMastershipLease
    { get { if (!IsConnected) return null; ControlMastershipLeaseSnapshotDto? v; lock (_capSync) v = _activeLease; return IsConnected ? v : null; } }
    public ControlAuthorityStateDto? LastControlAuthorityState
    { get { if (!IsConnected) return null; ControlAuthorityStateDto? v; lock (_capSync) v = _lastAuthorityState; return IsConnected ? v : null; } }

    public void ConfigureClientIdentity(string? clientId, ControlAuthorityClientKind clientKind)
    {
        if (!Enum.IsDefined(clientKind)) throw new ArgumentOutOfRangeException(nameof(clientKind));
        string cid = clientId ?? "";
        if (cid.Length > 0 && !ControlAuthorityCodec.IsSafeClientId(cid)) throw new ArgumentException("Invalid client_id.", nameof(clientId));
        lock (_capSync)
        {
            if (_clientId != cid || _clientKind != clientKind)
            { _clientId = cid; _clientKind = clientKind; _identityGen++; _activeLeaseToken = ""; _activeLease = null; _leaseMutationSeq++; }
        }
    }
    public void ClearClientIdentity() => ConfigureClientIdentity("", ControlAuthorityClientKind.UnspecifiedLegacy);

    public ControlAuthorityStateDto? GetControlAuthorityState(int? timeoutMs = null)
    {
        int to = ValidateTimeout(timeoutMs);
        var (gen, leaseSeq) = ReadSessionAndLeaseSeq();
        var env = SendRaw("GET_CONTROL_AUTHORITY_STATE", null, to);
        if (env is not { Type: "CONTROL_AUTHORITY_STATE", IsOk: true } || ControlAuthorityCodec.TryReadControlAuthorityState(env.Payload) is not { } dto)
        { RecordAuthorityError(env, "MALFORMED_AUTHORITY_STATE", gen); return null; }
        if (IsConnected)
            lock (_capSync)
                if (_sessionGen == gen) { _lastAuthorityState = dto; ClearAuthorityErrorLocked(); ReconcileLeaseFromAuthorityLocked(dto.Authority, leaseSeq, dto.RemainingTtlMs); }
        return dto;
    }

    public ControlMastershipAcquiredDto? AcquireControlMastership(
        string? clientId = null, ControlAuthorityClientKind? clientKind = null,
        uint? leaseTtlMs = null, bool force = false, string? adminPasscode = null, int? timeoutMs = null)
    {
        int to = ValidateTimeout(timeoutMs);
        string cid; ControlAuthorityClientKind ck; long gen; ulong idGen;
        lock (_capSync) { cid = clientId ?? _clientId; ck = clientKind ?? _clientKind; gen = _sessionGen; idGen = _identityGen; }
        if (!ControlAuthorityCodec.IsSafeClientId(cid) || !Enum.IsDefined(ck) ||
            ck is ControlAuthorityClientKind.StudioReadOnly or ControlAuthorityClientKind.DiagnosticReadOnly ||
            (leaseTtlMs is { } reqTtl && !ControlAuthorityCodec.IsValidLeaseTtlMs(reqTtl)) ||
            (force && (string.IsNullOrEmpty(adminPasscode) || Encoding.UTF8.GetByteCount(adminPasscode) > ControlAuthorityConstants.MaxPasscodeBytes || adminPasscode.Contains('\0'))))
            return null;

        var pl = new JsonObject();
        if (leaseTtlMs is { } t) pl["lease_ttl_ms"] = t;
        if (force) { pl["force"] = true; pl["admin_passcode"] = adminPasscode!; }
        var env = SendRawWithExplicitIdentity("ACQUIRE_CONTROL_MASTERSHIP", pl, new IpcRequestIdentity(cid, ControlAuthorityCodec.ToWireString(ck), ""), to, gen);
        if (env is not { Type: "CONTROL_MASTERSHIP_ACQUIRED", IsOk: true } || ControlAuthorityCodec.TryReadMastershipAcquired(env.Payload) is not { } dto ||
            dto.ClientId != cid || (ck == ControlAuthorityClientKind.UnspecifiedLegacy ? dto.ClientKind != ControlAuthorityClientKind.HmiPendant : dto.ClientKind != ck) ||
            (leaseTtlMs is { } expTtl && dto.LeaseTtlMs != expTtl) || (!force && dto.ForceTakeover))
        { RecordAuthorityError(env, "ACQUIRE_FAILED", gen); return null; }
        if (!IsConnected) { DisconnectIfSession(gen); return null; }
        lock (_capSync)
        {
            if (_sessionGen != gen || _identityGen != idGen || (_activeLease is { } cur && dto.LeaseEpoch <= cur.LeaseEpoch)) return null;
            _activeLeaseToken = dto.LeaseToken;
            _activeLease = new(dto.LeaseEpoch, dto.ClientId, dto.ClientKind, dto.LeaseTtlMs, dto.RemainingTtlMs);
            _leaseMutationSeq++; ClearAuthorityErrorLocked();
        }
        if (!IsConnected) { DisconnectIfSession(gen); return null; }
        return dto;
    }

    public ControlMastershipRenewedDto? RenewControlMastership(uint? leaseTtlMs = null, int? timeoutMs = null)
    {
        int to = ValidateTimeout(timeoutMs);
        if (leaseTtlMs is { } reqTtl && !ControlAuthorityCodec.IsValidLeaseTtlMs(reqTtl)) return null;
        if (!IsConnected) return null;
        long gen; string tok; ControlMastershipLeaseSnapshotDto? cur;
        lock (_capSync) { gen = _sessionGen; tok = _activeLeaseToken; cur = _activeLease; }
        if (string.IsNullOrEmpty(tok) || cur is null) return null;

        var pl = leaseTtlMs is { } t ? new JsonObject { ["lease_ttl_ms"] = t } : null;
        var env = SendRawWithExplicitIdentity("RENEW_CONTROL_MASTERSHIP", pl, new IpcRequestIdentity(cur.ClientId, ControlAuthorityCodec.ToWireString(cur.ClientKind), tok), to, gen);
        if (env is not { Type: "CONTROL_MASTERSHIP_RENEWED", IsOk: true } || ControlAuthorityCodec.TryReadMastershipRenewed(env.Payload) is not { } dto ||
            dto.ClientId != cur.ClientId || dto.ClientKind != cur.ClientKind || dto.LeaseEpoch != cur.LeaseEpoch || (leaseTtlMs is { } expTtl && dto.LeaseTtlMs != expTtl))
        { RecordAuthorityError(env, "RENEW_FAILED", gen); return null; }
        if (!IsConnected) { DisconnectIfSession(gen); return null; }
        lock (_capSync)
        {
            if (_sessionGen != gen || _activeLeaseToken != tok) return null;
            _activeLease = new(dto.LeaseEpoch, dto.ClientId, dto.ClientKind, dto.LeaseTtlMs, dto.RemainingTtlMs);
            _leaseMutationSeq++; ClearAuthorityErrorLocked();
        }
        if (!IsConnected) { DisconnectIfSession(gen); return null; }
        return dto;
    }

    public ControlMastershipReleasedDto? ReleaseControlMastership(int? timeoutMs = null)
    {
        int to = ValidateTimeout(timeoutMs);
        if (!IsConnected) return null;
        long gen; string tok; ControlMastershipLeaseSnapshotDto? cur;
        lock (_capSync) { gen = _sessionGen; tok = _activeLeaseToken; cur = _activeLease; }
        if (string.IsNullOrEmpty(tok) || cur is null) return null;

        var env = SendRawWithExplicitIdentity("RELEASE_CONTROL_MASTERSHIP", null, new IpcRequestIdentity(cur.ClientId, ControlAuthorityCodec.ToWireString(cur.ClientKind), tok), to, gen);
        if (env is not { Type: "CONTROL_MASTERSHIP_RELEASED", IsOk: true } || ControlAuthorityCodec.TryReadMastershipReleased(env.Payload) is not { } dto ||
            dto.PreviousClientId != cur.ClientId || dto.LeaseEpoch <= cur.LeaseEpoch)
        { RecordAuthorityError(env, "RELEASE_FAILED", gen); return null; }
        lock (_capSync) if (_sessionGen == gen && _activeLeaseToken == tok) { _activeLeaseToken = ""; _activeLease = null; _leaseMutationSeq++; ClearAuthorityErrorLocked(); }
        return dto;
    }

    private int ValidateTimeout(int? timeoutMs) { int to = timeoutMs ?? _defaultRequestTimeoutMs; return to > 0 ? to : throw new ArgumentOutOfRangeException(nameof(timeoutMs)); }
    private (long SessionGen, ulong LeaseSeq) ReadSessionAndLeaseSeq() { lock (_capSync) return (_sessionGen, _leaseMutationSeq); }
    private void ClearAuthorityErrorLocked() { _lastAuthorityErrorCode = ""; _lastAuthorityErrorDetail = ""; }
    private void ClearAuthoritySessionStateLocked() { _activeLeaseToken = ""; _activeLease = null; _lastAuthorityState = null; _leaseMutationSeq++; ClearAuthorityErrorLocked(); }
    private void RecordAuthorityError(IpcEnvelopeDto env, string fallback, long gen)
    { lock (_capSync) if (_sessionGen == gen) { _lastAuthorityErrorCode = !string.IsNullOrEmpty(env.ErrorCode) ? env.ErrorCode : fallback; _lastAuthorityErrorDetail = env.ErrorDetail; } }

    private void ReconcileLeaseFromAuthorityLocked(ControllerAuthorityCapabilitiesDto auth, ulong expectedLeaseSeq, ulong? remainingTtlMs)
    {
        if (_leaseMutationSeq != expectedLeaseSeq || _activeLease is not { } cur || !auth.MastershipLeaseSupported) return;
        if (!auth.MastershipActive || auth.MastershipEpoch != cur.LeaseEpoch || auth.MastershipClientId != cur.ClientId || auth.MastershipClientKind != ControlAuthorityCodec.ToWireString(cur.ClientKind))
        { _activeLeaseToken = ""; _activeLease = null; _leaseMutationSeq++; }
        else if (remainingTtlMs is { } rem) _activeLease = cur with { LeaseTtlMs = auth.MastershipLeaseTtlMs, LastKnownRemainingTtlMs = rem };
    }

    private IpcRequestIdentity? BuildConnectHelloIdentity()
    { lock (_capSync) { string ck = ControlAuthorityCodec.ToWireString(_clientKind); return (_clientId.Length == 0 && ck.Length == 0) ? null : new(_clientId, ck, ""); } }

    private IpcRequestIdentity? BuildRequestIdentityFor(string type, JsonObject? payload, out long gen)
    {
        bool omitTok = ControlAuthorityCodec.ShouldOmitMastershipToken(type, payload);
        lock (_capSync)
        {
            gen = _sessionGen;
            if (_activeLease is { } lease && _activeLeaseToken.Length > 0)
                return new(lease.ClientId, ControlAuthorityCodec.ToWireString(lease.ClientKind), omitTok ? "" : _activeLeaseToken);
            string ck = ControlAuthorityCodec.ToWireString(_clientKind);
            return (_clientId.Length == 0 && ck.Length == 0) ? null : new(_clientId, ck, "");
        }
    }

    private IpcEnvelopeDto SendRawWithExplicitIdentity(string type, JsonObject? payload, IpcRequestIdentity? identity, int timeoutMs, long gen)
    {
        string cid = NextCid("v11"); IpcEnvelopeDto env;
        try
        {
            if (_injected is not null)
            {
                if (_injected is IIdentityAwareIpcTransport idTr) env = idTr.SendRequest(type, cid, payload, identity, timeoutMs);
                else if (identity is { IsEmpty: false } && !ControlAuthorityCodec.IsEmergencyStopCommand(type, payload))
                    throw new NotSupportedException("Injected transport must implement IIdentityAwareIpcTransport to transmit client identity or mastership_token.");
                else env = _injected.SendRequest(type, cid, payload, timeoutMs);
            }
            else env = _req!.Request(type, cid, payload, identity, timeoutMs);
        }
        catch (Exception ex) when (ex is not ArgumentException and not NotSupportedException) { DisconnectIfSession(gen); throw; }

        if (identity is { MastershipToken.Length: > 0 } id &&
            env is { Type: "ERROR", ErrorCode: ControlAuthorityConstants.ErrorControlAuthorityDenied } &&
            ControlAuthorityCodec.IsLeaseInvalidationErrorDetail(env.ErrorDetail))
            lock (_capSync) if (_sessionGen == gen && _activeLeaseToken == id.MastershipToken) { _activeLeaseToken = ""; _activeLease = null; _leaseMutationSeq++; }
        return env;
    }
}
