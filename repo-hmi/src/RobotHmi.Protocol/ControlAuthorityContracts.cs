using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

/// <summary>Canonical wire constants for Exclusive Control Mastership Lease &amp; Server-Side Studio Allowlist (ICD-07 / SDK v0.1.6).</summary>
public static class ControlAuthorityConstants
{
    public const uint MinLeaseTtlMs = 250u, DefaultLeaseTtlMs = 2000u, MaxLeaseTtlMs = 10000u;
    public const int MaxPasscodeBytes = 256;
    public const string PolicyCompatLeaseActivated = "COMPAT_LEASE_ACTIVATED", PolicyStrictMastershipRequired = "STRICT_MASTERSHIP_REQUIRED";
    public const string RoleModelDaemonGlobal = ControllerCapabilityConstants.RoleModelDaemonGlobal, RoleModelLeaseScoped = ControllerCapabilityConstants.RoleModelLeaseScoped;
    public const string ClientKindUnspecifiedLegacy = "UNSPECIFIED_LEGACY", ClientKindHmiPendant = "HMI_PENDANT", ClientKindHmiKuka = "HMI_KUKA";
    public const string ClientKindHmiCobot = "HMI_COBOT", ClientKindStudioReadOnly = "STUDIO_READONLY", ClientKindDiagnosticReadOnly = "DIAGNOSTIC_READONLY";
    public const string ErrorControlAuthorityDenied = "CONTROL_AUTHORITY_DENIED";
}

public enum ControlAuthorityPolicyMode { CompatLeaseActivated = 0, StrictMastershipRequired = 1 }
public enum ControlAuthorityClientKind { UnspecifiedLegacy = 0, HmiPendant = 1, HmiKuka = 2, HmiCobot = 3, StudioReadOnly = 4, DiagnosticReadOnly = 5 }

/// <summary>Optional top-level IPC client identity metadata (D1-A). Redacts MastershipToken in ToString().</summary>
public readonly record struct IpcRequestIdentity(string ClientId = "", string ClientKind = "", string MastershipToken = "")
{
    public bool IsEmpty => string.IsNullOrEmpty(ClientId) && string.IsNullOrEmpty(ClientKind) && string.IsNullOrEmpty(MastershipToken);
    public override string ToString()
        => $"IpcRequestIdentity {{ ClientId = {ClientId}, ClientKind = {ClientKind}, HasMastershipToken = {!string.IsNullOrEmpty(MastershipToken)} }}";
}

/// <summary>Optional extension transport preserving IHmiIpcTransport unchanged while forwarding top-level identity metadata (D1-A).</summary>
public interface IIdentityAwareIpcTransport : IHmiIpcTransport
{
    IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload, IpcRequestIdentity? identity, int timeoutMs = 1500);
}

public sealed record ControlMastershipLeaseSnapshotDto(
    ulong LeaseEpoch, string ClientId, ControlAuthorityClientKind ClientKind, uint LeaseTtlMs, ulong LastKnownRemainingTtlMs);
public sealed record ControlAuthorityStateDto(
    ControlAuthorityPolicyMode PolicyMode, ControllerAuthorityCapabilitiesDto Authority,
    ulong RemainingTtlMs, ulong ExpiryCount, ulong TakeoverCount, string LastTransitionReason);
public sealed record ControlMastershipAcquiredDto(
    string LeaseToken, ulong LeaseEpoch, string ClientId, ControlAuthorityClientKind ClientKind,
    uint LeaseTtlMs, ulong RemainingTtlMs, bool ForceTakeover, string PreviousClientId)
{
    public override string ToString()
        => $"ControlMastershipAcquiredDto {{ LeaseToken = [REDACTED], LeaseEpoch = {LeaseEpoch}, ClientId = {ClientId}, ClientKind = {ClientKind}, LeaseTtlMs = {LeaseTtlMs}, RemainingTtlMs = {RemainingTtlMs}, ForceTakeover = {ForceTakeover}, PreviousClientId = {PreviousClientId} }}";
}
public sealed record ControlMastershipRenewedDto(
    ulong LeaseEpoch, string ClientId, ControlAuthorityClientKind ClientKind, uint LeaseTtlMs, ulong RemainingTtlMs);
public sealed record ControlMastershipReleasedDto(
    bool Released, ulong LeaseEpoch, string PreviousClientId, bool MotionCut, HmiUserRoleWire RoleResetTo);

/// <summary>Fail-closed codec &amp; command classifier matching C++ ControlAuthorityManager (KABOT-CONTROL-AUTH-U1).</summary>
public static class ControlAuthorityCodec
{
    public static string ToWireString(ControlAuthorityPolicyMode mode) => mode switch
    {
        ControlAuthorityPolicyMode.CompatLeaseActivated => ControlAuthorityConstants.PolicyCompatLeaseActivated,
        ControlAuthorityPolicyMode.StrictMastershipRequired => ControlAuthorityConstants.PolicyStrictMastershipRequired,
        _ => throw new ArgumentOutOfRangeException(nameof(mode))
    };

    public static bool TryParsePolicyMode(string? wire, out ControlAuthorityPolicyMode mode)
    {
        mode = wire switch { ControlAuthorityConstants.PolicyCompatLeaseActivated => ControlAuthorityPolicyMode.CompatLeaseActivated, ControlAuthorityConstants.PolicyStrictMastershipRequired => ControlAuthorityPolicyMode.StrictMastershipRequired, _ => (ControlAuthorityPolicyMode)(-1) };
        if (mode >= 0) return true; mode = ControlAuthorityPolicyMode.CompatLeaseActivated; return false;
    }

    public static string ToWireString(ControlAuthorityClientKind kind) => kind switch
    {
        ControlAuthorityClientKind.UnspecifiedLegacy => "",
        ControlAuthorityClientKind.HmiPendant => ControlAuthorityConstants.ClientKindHmiPendant,
        ControlAuthorityClientKind.HmiKuka => ControlAuthorityConstants.ClientKindHmiKuka,
        ControlAuthorityClientKind.HmiCobot => ControlAuthorityConstants.ClientKindHmiCobot,
        ControlAuthorityClientKind.StudioReadOnly => ControlAuthorityConstants.ClientKindStudioReadOnly,
        ControlAuthorityClientKind.DiagnosticReadOnly => ControlAuthorityConstants.ClientKindDiagnosticReadOnly,
        _ => throw new ArgumentOutOfRangeException(nameof(kind))
    };

    public static bool TryParseClientKind(string? wire, out ControlAuthorityClientKind kind, bool allowEmpty = false)
    {
        if (string.IsNullOrEmpty(wire)) { kind = ControlAuthorityClientKind.UnspecifiedLegacy; return allowEmpty; }
        kind = wire switch
        {
            ControlAuthorityConstants.ClientKindHmiPendant => ControlAuthorityClientKind.HmiPendant,
            ControlAuthorityConstants.ClientKindHmiKuka => ControlAuthorityClientKind.HmiKuka,
            ControlAuthorityConstants.ClientKindHmiCobot => ControlAuthorityClientKind.HmiCobot,
            ControlAuthorityConstants.ClientKindStudioReadOnly => ControlAuthorityClientKind.StudioReadOnly,
            ControlAuthorityConstants.ClientKindDiagnosticReadOnly => ControlAuthorityClientKind.DiagnosticReadOnly,
            _ => (ControlAuthorityClientKind)(-1)
        };
        if (kind >= 0) return true; kind = ControlAuthorityClientKind.UnspecifiedLegacy; return false;
    }

    public static bool IsLeaseHolderClientKind(ControlAuthorityClientKind kind)
        => kind is ControlAuthorityClientKind.HmiPendant or ControlAuthorityClientKind.HmiKuka or ControlAuthorityClientKind.HmiCobot;
    public static bool IsSafeClientId(string? id) => ScanSupervisionFormatter.IsSafeNonBaseId(id, allowBase: true);
    public static bool IsPrintableAsciiToken(string? s, int maxLen)
        => !string.IsNullOrEmpty(s) && s.Length <= maxLen && s.All(static c => c is >= (char)0x21 and <= (char)0x7E);
    public static bool IsValidLeaseTokenHex32(string? token)
        => token is { Length: 32 } && token.All(static c => c is (>= '0' and <= '9') or (>= 'a' and <= 'f'));
    public static bool IsValidLeaseTtlMs(uint ttlMs)
        => ttlMs is >= ControlAuthorityConstants.MinLeaseTtlMs and <= ControlAuthorityConstants.MaxLeaseTtlMs;

    public static bool IsEmergencyStopCommand(string? type, JsonObject? payload)
        => type is "JOG_STOP" or "STOP_JOB" or "STOP_HOMING" or "WELD_ARC_STOP" or "DISARM_VLA_STREAM" ||
           (type == "JOG_KEEPALIVE" && payload is not null && payload["deadman_held"] is JsonValue jv && jv.TryGetValue(out bool held) && !held);

    public static bool ShouldOmitMastershipToken(string? type, JsonObject? payload)
        => IsEmergencyStopCommand(type, payload) || type is "HELLO" or "PING" or "ACQUIRE_CONTROL_MASTERSHIP";

    public static bool IsControlAuthorityEventEnvelope(IpcEnvelopeDto? env)
        => env is { Type: "STATUS" } && env.CorrelationId.StartsWith("evt-auth-", StringComparison.Ordinal);

    internal static bool IsLeaseInvalidationErrorDetail(string? detail)
        => detail is "invalid_mastership_token" or "no_active_mastership_lease" or "mastership_required" or "mastership_client_id_mismatch";

    public static ControlAuthorityStateDto? TryReadControlAuthorityState(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && ControllerCapabilitiesCodec.TryReadAuthorityPayload(p, requireLeaseFields: true) is { } auth &&
            TryNonEmptyStr(p, "policy_mode", out var pmStr) && TryParsePolicyMode(pmStr, out var pm) &&
            (pm == ControlAuthorityPolicyMode.StrictMastershipRequired) == auth.MastershipStrictMode &&
            IpcCodec.TryUlong(p["mastership_remaining_ttl_ms"], out ulong rem) && (auth.MastershipActive ? rem <= auth.MastershipLeaseTtlMs : rem == 0UL) &&
            IpcCodec.TryUlong(p["expiry_count"], out ulong expCnt) && IpcCodec.TryUlong(p["takeover_count"], out ulong toCnt) &&
            TryNonEmptyStr(p, "last_transition_reason", out var reason) && Wave8SupervisionFormatter.IsSafeText(reason, 64))
            ? new ControlAuthorityStateDto(pm, auth, rem, expCnt, toCnt, reason) : null;

    public static ControlMastershipAcquiredDto? TryReadMastershipAcquired(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "lease_token", out var tok) && IsValidLeaseTokenHex32(tok) &&
            IpcCodec.TryUlong(p["lease_epoch"], out ulong ep) && ep > 0UL && TryNonEmptyStr(p, "client_id", out var cid) && IsSafeClientId(cid) &&
            TryNonEmptyStr(p, "client_kind", out var ckStr) && TryParseClientKind(ckStr, out var ck) && IsLeaseHolderClientKind(ck) &&
            IpcCodec.TryUlong(p["lease_ttl_ms"], out ulong ttlUl) && ttlUl <= uint.MaxValue && IsValidLeaseTtlMs((uint)ttlUl) &&
            IpcCodec.TryUlong(p["remaining_ttl_ms"], out ulong rem) && rem <= ttlUl &&
            TryBool(p, "force_takeover", out bool ft) && TryStr(p, "previous_client_id", out var prev) && (ft ? IsSafeClientId(prev) : prev.Length == 0))
            ? new ControlMastershipAcquiredDto(tok, ep, cid, ck, (uint)ttlUl, rem, ft, prev) : null;

    public static ControlMastershipRenewedDto? TryReadMastershipRenewed(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && IpcCodec.TryUlong(p["lease_epoch"], out ulong ep) && ep > 0UL &&
            TryNonEmptyStr(p, "client_id", out var cid) && IsSafeClientId(cid) &&
            TryNonEmptyStr(p, "client_kind", out var ckStr) && TryParseClientKind(ckStr, out var ck) && IsLeaseHolderClientKind(ck) &&
            IpcCodec.TryUlong(p["lease_ttl_ms"], out ulong ttlUl) && ttlUl <= uint.MaxValue && IsValidLeaseTtlMs((uint)ttlUl) &&
            IpcCodec.TryUlong(p["remaining_ttl_ms"], out ulong rem) && rem <= ttlUl)
            ? new ControlMastershipRenewedDto(ep, cid, ck, (uint)ttlUl, rem) : null;

    public static ControlMastershipReleasedDto? TryReadMastershipReleased(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryBool(p, "released", out bool rel) && rel &&
            IpcCodec.TryUlong(p["lease_epoch"], out ulong ep) && ep > 0UL &&
            TryNonEmptyStr(p, "previous_client_id", out var prev) && IsSafeClientId(prev) && TryBool(p, "motion_cut", out bool mcut) && mcut &&
            TryNonEmptyStr(p, "role_reset_to", out var rrStr) && IpcCodec.TryParseUserRole(rrStr, out var rr) && rr == HmiUserRoleWire.Operator)
            ? new ControlMastershipReleasedDto(rel, ep, prev, mcut, rr) : null;

    private static bool IsPayloadOk(JsonObject p) => !p.ContainsKey("ok") || (TryBool(p, "ok", out bool ok) && ok);
    private static bool TryBool(JsonObject p, string k, out bool v) { v = false; return p[k] is JsonValue jv && jv.TryGetValue(out v); }
    private static bool TryStr(JsonObject p, string k, out string v) { v = ""; return p[k] is JsonValue jv && jv.TryGetValue<string>(out var s) && (v = s) is not null; }
    private static bool TryNonEmptyStr(JsonObject p, string k, out string v) => TryStr(p, k, out v) && v.Length > 0;
}
