using System.Diagnostics;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public enum ConnectionFreshnessState { Disconnected = 0, ConnectedFresh = 1, StaleTelemetry = 2 }

public static class HmiUnits
{
    private const double RadToDegFactor = 180.0 / Math.PI, DegToRadFactor = Math.PI / 180.0;

    public static double RadToDeg(double rad)
    {
        if (!double.IsFinite(rad)) throw new ArgumentOutOfRangeException(nameof(rad), "Angle (rad) must be finite.");
        double deg = rad * RadToDegFactor;
        if (!double.IsFinite(deg)) throw new ArgumentOutOfRangeException(nameof(rad), "Converted angle (deg) overflowed.");
        return deg == 0.0 ? 0.0 : deg;
    }

    public static double DegToRad(double deg)
    {
        if (!double.IsFinite(deg)) throw new ArgumentOutOfRangeException(nameof(deg), "Angle (deg) must be finite.");
        double rad = deg * DegToRadFactor;
        return rad == 0.0 ? 0.0 : rad;
    }

    public static double MetersToMm(double meters)
    {
        if (!double.IsFinite(meters)) throw new ArgumentOutOfRangeException(nameof(meters), "Position (m) must be finite.");
        double mm = meters * 1000.0;
        if (!double.IsFinite(mm)) throw new ArgumentOutOfRangeException(nameof(meters), "Converted position (mm) overflowed.");
        return mm == 0.0 ? 0.0 : mm;
    }

    public static double MmToMeters(double mm)
    {
        if (!double.IsFinite(mm)) throw new ArgumentOutOfRangeException(nameof(mm), "Position (mm) must be finite.");
        double m = mm * 1.0e-3;
        return m == 0.0 ? 0.0 : m;
    }

    public static double[] RpyDegToQuatWxyz(ReadOnlySpan<double> rpyDeg)
    {
        if (rpyDeg.Length != 3) throw new ArgumentOutOfRangeException(nameof(rpyDeg), "RPY must have 3 elements.");
        double r = DegToRad(rpyDeg[0]) * 0.5, p = DegToRad(rpyDeg[1]) * 0.5, y = DegToRad(rpyDeg[2]) * 0.5;
        double cr = Math.Cos(r), sr = Math.Sin(r), cp = Math.Cos(p), sp = Math.Sin(p), cy = Math.Cos(y), sy = Math.Sin(y);
        double w = cy * cp * cr + sy * sp * sr, x = cy * cp * sr - sy * sp * cr;
        double qy = cy * sp * cr + sy * cp * sr, z = sy * cp * cr - cy * sp * sr;
        double n = Math.Sqrt(w * w + x * x + qy * qy + z * z);
        if (!double.IsFinite(n) || n <= 1e-12) throw new ArgumentOutOfRangeException(nameof(rpyDeg), "Invalid RPY quaternion norm.");
        return [w / n, x / n, qy / n, z / n];
    }
}

public sealed class MonotonicClock
{
    private long _lastMs;
    public long NextMillis()
    {
        long raw = (long)(((Int128)Math.Max(0L, Stopwatch.GetTimestamp()) * 1000) / Stopwatch.Frequency);
        while (true)
        {
            long prev = Interlocked.Read(ref _lastMs), next = Math.Max(prev, raw);
            if (Interlocked.CompareExchange(ref _lastMs, next, prev) == prev) return next;
        }
    }
}

public sealed record IpcEnvelopeDto(string SchemaVersion, string Type, string CorrelationId, long TsMs, JsonObject Payload)
{
    public string ClientId { get; init; } = "";
    public string ClientKind { get; init; } = "";
    public string MastershipToken { get; init; } = "";
    public bool IdentityMetadataInvalid { get; init; }
    public bool IsOk => Type != "ERROR" && (!Payload.ContainsKey("ok") || (Payload["ok"] is JsonValue v && v.TryGetValue<bool>(out bool b) && b));
    public string ErrorCode => Payload["error_code"] is JsonValue v && v.TryGetValue<string>(out var s) ? s : "";
    public string ErrorDetail => Payload["detail"] is JsonValue v && v.TryGetValue<string>(out var s) ? s : "";
    public override string ToString()
        => $"IpcEnvelopeDto {{ SchemaVersion = {SchemaVersion}, Type = {Type}, CorrelationId = {CorrelationId}, TsMs = {TsMs}, ClientId = {ClientId}, ClientKind = {ClientKind}, HasMastershipToken = {!string.IsNullOrEmpty(MastershipToken)}, IdentityMetadataInvalid = {IdentityMetadataInvalid} }}";
}

public sealed record StatusSnapshotDto(
    bool Configured, bool IsHomed, double SpeedOverride, string RunnerState, string OperationMode,
    string JobState, string JobId, int CurrentSegment, int TotalSegments, int RecordedWaypoints, int LastViolationCode,
    string BackendKind = "", string DriverFamily = "", string ExecutionModel = "", bool HardwareValidated = false)
{
    public bool HasBackendIdentity => !string.IsNullOrEmpty(BackendKind);
}

public sealed record IoStateSnapshotDto(
    bool Configured, bool IsHomed, bool EstopActive, bool DriveFaultActive,
    bool DriveRunning, ulong LastFeedbackSeq, string SafetyVerdict, int ViolationCode,
    bool DriveFaultPinActive = false, bool DriveFaultLatched = false);

public sealed record JointPositionsDto(
    double[] QRad, double[] QdRadS, string TcpId, string FrameId, double[] TcpXyzMm, double[] TcpRpyRad,
    int ActiveJoints = 6, int ArmDof = 6, ushort JointKindMask11 = 0,
    double[]? Q11 = null, double[]? Qd11 = null, double[]? QMin11 = null, double[]? QMax11 = null);

public sealed record WeldStateSnapshotDto(
    bool Configured, bool RecipeConfigured, string RecipeId, string WeldState, string FaultCode,
    string WeavePattern, double WeaveAmplitudeMm, double WeaveWavelengthMm,
    bool ArcCmd, bool ArcOn, bool GasValveCmd, bool GasPressureOk, bool PowerSourceFault, bool DryRun,
    bool HasWeldJob, string JobId, string ProvenanceHash, ulong LastFeedbackTsNs,
    double RequestedWireFeedMmMin, double RequestedVoltageV, double RequestedCurrentA, double RequestedTravelSpeedMmS,
    double MeasuredWireFeedMmMin, double MeasuredVoltageV, double MeasuredCurrentA,
    double WeaveFigure8Ratio = 0.5);

public sealed record ScanStateSnapshotDto(
    bool Configured, bool PerceptionConfigured, bool PerceptionOnline, bool HasProposal, string ReviewStatus,
    string ProposalId, string WorkpieceFrameId, double Confidence, double RmsResidualMm, ulong SceneRevision,
    int SeamPointCount, string LastCollisionVerdict, string LastCollidingId);

public sealed record CalibrationStateSnapshotDto(
    bool Configured, bool TcpActive, string TcpId, int TcpPointsRecorded, bool LastTcpValid,
    double[] LastTcpXyzMm, double LastTcpRmsMm, bool BaseActive, string BaseFrameId, int BasePointsRecorded, ulong FrameRevision);

public sealed record DataPlaneStateDto(
    bool Configured, bool SessionOpen, string SessionId, ulong D1RecordsWritten, ulong DroppedD1Records,
    ulong D1RecordsDecimated, ulong LastD1TsNs, ulong OperatorEvents, ulong UiEvents, ulong SafetyEvents,
    ulong Interventions, bool DiskProbeValid, double DiskUsagePct, bool DiskWarningActive, bool D1SheddingActive,
    string DiskAlert, bool SafetyLoggingProtected, bool PerceptionConfigured, bool PerceptionOnline,
    bool RegistrySynced, ulong RegistryRevision, string ActiveModelId, string ActiveModelVersion,
    string ActiveModelSha256, bool HasCanaryModel, string CanaryModelVersion, bool HasPreviousModel);

public sealed record ModelRegistryStateDto(
    ulong Revision, string ActiveModelId, string ActiveModelVersion, string ActiveSha256,
    bool HasCanary, string CanaryModelId, string CanaryModelVersion, string CanarySha256,
    bool HasPrevious, string PreviousModelVersion, string PreviousSha256);

public static partial class IpcCodec
{
    public const int MaxMessageBytes = 65536;
    public const string SchemaV10 = "ipc/1.0", SchemaV11 = "ipc/1.1", SchemaV12 = "ipc/1.2";

    public static bool IsValidMessageType(string? s)
    {
        if (string.IsNullOrEmpty(s) || s.Length > 64 || s[0] is < 'A' or > 'Z') return false;
        foreach (char c in s) if (!(c is (>= 'A' and <= 'Z') or (>= '0' and <= '9') or '_')) return false;
        return true;
    }

    public static bool IsPrintableCorrelationId(string? s, bool allowEmpty)
    {
        if (s is null) return false;
        if (s.Length == 0) return allowEmpty;
        if (s.Length > 128) return false;
        foreach (char c in s) if (c < 0x21 || c > 0x7E) return false;
        return true;
    }

    public static bool TryParseSchemaV1Minor(string? ver, out int minor)
    {
        minor = -1;
        if (string.IsNullOrEmpty(ver) || !ver.StartsWith("ipc/1.", StringComparison.Ordinal)) return false;
        ReadOnlySpan<char> m = ver.AsSpan(6);
        if (m.Length is 0 or > 6 || (m.Length > 1 && m[0] == '0')) return false;
        int v = 0;
        foreach (char c in m) { if (c is < '0' or > '9') return false; v = v * 10 + (c - '0'); }
        minor = v; return true;
    }

    public static bool IsSupportedSchemaVersion(string? ver) => TryParseSchemaV1Minor(ver, out _);

    public static byte[] BuildRequestUtf8(string type, string correlationId, long tsMs, JsonObject? payload = null)
        => BuildRequestUtf8(type, correlationId, tsMs, payload, SchemaV10);

    public static byte[] BuildRequestUtf8(string type, string correlationId, long tsMs, JsonObject? payload, string schemaVersion)
        => BuildRequestUtf8(type, correlationId, tsMs, payload, schemaVersion, identity: null);

    public static byte[] BuildRequestUtf8(string type, string correlationId, long tsMs, JsonObject? payload, string schemaVersion, IpcRequestIdentity? identity)
    {
        if (!IsSupportedSchemaVersion(schemaVersion)) throw new ArgumentException("Unsupported IPC schema version.", nameof(schemaVersion));
        if (!IsValidMessageType(type)) throw new ArgumentException("Invalid IPC message type.", nameof(type));
        if (!IsPrintableCorrelationId(correlationId, allowEmpty: false)) throw new ArgumentException("Invalid correlation_id.", nameof(correlationId));
        if (tsMs < 0) throw new ArgumentOutOfRangeException(nameof(tsMs), "ts_ms must be non-negative.");
        var root = new JsonObject
        {
            ["schema_version"] = schemaVersion, ["type"] = type, ["correlation_id"] = correlationId,
            ["ts_ms"] = tsMs, ["payload"] = payload?.DeepClone() as JsonObject ?? new JsonObject()
        };
        if (identity is { IsEmpty: false } id)
        {
            if (!string.IsNullOrEmpty(id.ClientId)) root["client_id"] = ControlAuthorityCodec.IsSafeClientId(id.ClientId) ? id.ClientId : throw new ArgumentException("Invalid client_id.", nameof(identity));
            if (!string.IsNullOrEmpty(id.ClientKind)) root["client_kind"] = ControlAuthorityCodec.TryParseClientKind(id.ClientKind, out _) ? id.ClientKind : throw new ArgumentException("Invalid client_kind.", nameof(identity));
            if (!string.IsNullOrEmpty(id.MastershipToken) && !ControlAuthorityCodec.ShouldOmitMastershipToken(type, payload))
                root["mastership_token"] = ControlAuthorityCodec.IsPrintableAsciiToken(id.MastershipToken, 128) ? id.MastershipToken : throw new ArgumentException("Invalid mastership_token.", nameof(identity));
        }
        byte[] bytes = Encoding.UTF8.GetBytes(root.ToJsonString());
        if (bytes.Length > MaxMessageBytes) throw new InvalidOperationException("IPC request exceeds 64 KiB cap.");
        return bytes;
    }

    public static string BuildRequestJson(string type, string correlationId, long tsMs, JsonObject? payload = null)
        => Encoding.UTF8.GetString(BuildRequestUtf8(type, correlationId, tsMs, payload, SchemaV10, identity: null));

    public static string BuildRequestJson(string type, string correlationId, long tsMs, JsonObject? payload, string schemaVersion)
        => Encoding.UTF8.GetString(BuildRequestUtf8(type, correlationId, tsMs, payload, schemaVersion, identity: null));

    public static string BuildRequestJson(string type, string correlationId, long tsMs, JsonObject? payload, string schemaVersion, IpcRequestIdentity? identity)
        => Encoding.UTF8.GetString(BuildRequestUtf8(type, correlationId, tsMs, payload, schemaVersion, identity));

    public static bool TryParseEnvelopeUtf8(ReadOnlySpan<byte> utf8, out IpcEnvelopeDto? envelope, out string error)
    {
        envelope = null;
        if (utf8.Length == 0 || utf8.Length > MaxMessageBytes) { error = "PAYLOAD_SIZE"; return false; }
        try
        {
            if (JsonNode.Parse(utf8) is not JsonObject obj) { error = "NOT_OBJECT"; return false; }
            string? sv = TryStr(obj, "schema_version", out var svs) ? svs : null;
            if (!IsSupportedSchemaVersion(sv)) { error = "UNSUPPORTED_SCHEMA"; return false; }
            string? type = TryStr(obj, "type", out var ts) ? ts : null;
            if (!IsValidMessageType(type)) { error = "INVALID_TYPE"; return false; }
            string cid = "";
            if (obj.ContainsKey("correlation_id"))
            {
                if (!TryStr(obj, "correlation_id", out cid) || !IsPrintableCorrelationId(cid, allowEmpty: type is "ERROR" or "SAFETY_EVENT" or "WELD_STATE"))
                { error = "INVALID_CORRELATION_ID"; return false; }
            }
            else if (type is not ("SAFETY_EVENT" or "WELD_STATE")) { error = "MISSING_CORRELATION_ID"; return false; }
            if (!TryLong(obj["ts_ms"], out long tsMs) || tsMs < 0) { error = "INVALID_TS_MS"; return false; }
            if (obj["payload"] is not JsonObject pl) { error = "INVALID_PAYLOAD"; return false; }
            string clientId = "", clientKind = "", mastershipTok = "";
            bool idInvalid = false;
            if (!ControlAuthorityCodec.IsEmergencyStopCommand(type!, pl) &&
                (!TryReadOptIdentityField(obj, "client_id", out clientId, safeId: true, 128) ||
                 !TryReadOptIdentityField(obj, "client_kind", out clientKind, safeId: false, 64) ||
                 !TryReadOptIdentityField(obj, "mastership_token", out mastershipTok, safeId: false, 128)))
            {
                clientId = clientKind = mastershipTok = ""; idInvalid = true;
            }
            envelope = new IpcEnvelopeDto(sv!, type!, cid, tsMs, (JsonObject)pl.DeepClone())
            {
                ClientId = clientId, ClientKind = clientKind, MastershipToken = mastershipTok, IdentityMetadataInvalid = idInvalid
            };
            error = ""; return true;
        }
        catch (Exception ex) when (ex is JsonException or ArgumentException or InvalidOperationException or FormatException)
        { error = "MALFORMED_JSON"; return false; }
    }

    public static bool TryParseEnvelope(string rawJson, out IpcEnvelopeDto? envelope, out string error)
    {
        envelope = null;
        return rawJson is null ? (error = "NULL_JSON") == "" : TryParseEnvelopeUtf8(Encoding.UTF8.GetBytes(rawJson), out envelope, out error);
    }

    public static StatusSnapshotDto? TryReadStatus(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) || !TryBool(p, "is_homed", out bool homed) ||
            !TryNum(p["speed_override"], out double spd) || spd < 0.0 || spd > 1.0 || !TryNonEmptyStr(p, "runner_state", out var rs) ||
            !TryNonEmptyStr(p, "operation_mode", out var om) || !TryNonEmptyStr(p, "job_state", out var js)) return null;
        string jid = p.ContainsKey("job_id") ? (TryStr(p, "job_id", out var j) ? j : null!) : "";
        if (jid is null || !OptNonNegInt(p, "current_segment", out int cs) || !OptNonNegInt(p, "total_segments", out int ts) ||
            !OptNonNegInt(p, "recorded_waypoints", out int rw) || !OptNonNegInt(p, "last_violation_code", out int vc) ||
            !ControllerCapabilitiesCodec.TryReadOptionalStatusBackendIdentity(p, out var backend)) return null;
        return new StatusSnapshotDto(
            cfg, homed, spd, rs, om, js, jid, cs, ts, rw, vc,
            backend?.BackendKind ?? "", backend?.DriverFamily ?? "", backend?.ExecutionModel ?? "", backend?.HardwareValidated ?? false);
    }

    public static IoStateSnapshotDto? TryReadIoState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) || !TryBool(p, "is_homed", out bool homed) ||
            !TryBool(p, "estop_active", out bool estop) || !TryBool(p, "drive_fault_active", out bool df) ||
            !TryBool(p, "drive_running", out bool dr) || !TryUlong(p["last_feedback_seq"], out ulong seq) ||
            !TryVerdict(p["safety_verdict"], out string verdict) || !TryNonNegInt(p, "violation_code", out int vc)) return null;
        bool dfPin = df, dfLat = df;
        if (p.ContainsKey("drive_fault_pin_active") && !TryBool(p, "drive_fault_pin_active", out dfPin)) return null;
        if (p.ContainsKey("drive_fault_latched") && !TryBool(p, "drive_fault_latched", out dfLat)) return null;
        return new IoStateSnapshotDto(cfg, homed, estop, df, dr, seq, verdict, vc, dfPin, dfLat);
    }

    public static JointPositionsDto? TryReadJointPositions(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryNonEmptyStr(p, "tcp_id", out var tcp) || !TryNonEmptyStr(p, "frame_id", out var frm) ||
            !TryArr(p["q_rad"], 6, out var q) || !TryArr(p["qd_rad_s"], 6, out var qd) ||
            !TryArr(p["tcp_xyz_mm"], 3, out var xyz) || !TryArr(p["tcp_rpy_rad"], 3, out var rpy)) return null;
        int actJ = 6;
        if (p.ContainsKey("active_joints") && (!TryNonNegInt(p, "active_joints", out actJ) || actJ is < 3 or > 11)) return null;
        int armDof = Math.Min(6, actJ);
        if (p.ContainsKey("arm_dof") && (!TryNonNegInt(p, "arm_dof", out armDof) || armDof < 3 || armDof > Math.Min(7, actJ))) return null;
        int maskInt = 0;
        if (p.ContainsKey("joint_kind_mask11") && (!TryNonNegInt(p, "joint_kind_mask11", out maskInt) || maskInt >= (1 << actJ))) return null;
        double[] q11 = new double[11], qd11 = new double[11];
        for (int i = 0; i < Math.Min(6, actJ); i++) { q11[i] = q[i]; qd11[i] = qd[i]; }
        if (p.ContainsKey("q11") && (!TryArr(p["q11"], 11, out q11) || !ValidActive11(q11, actJ))) return null;
        if (p.ContainsKey("qd11") && (!TryArr(p["qd11"], 11, out qd11) || !ValidActive11(qd11, actJ))) return null;
        double[]? qMin11 = null, qMax11 = null;
        if (p.ContainsKey("q_min11") && !TryArr(p["q_min11"], 11, out qMin11)) return null;
        if (p.ContainsKey("q_max11") && !TryArr(p["q_max11"], 11, out qMax11)) return null;
        return new JointPositionsDto(q, qd, tcp, frm, xyz, rpy, actJ, armDof, (ushort)maskInt, q11, qd11, qMin11, qMax11);
    }

    private static bool ValidActive11(double[] a, int actJ)
    {
        for (int i = 0; i < 11; i++) if (Math.Abs(a[i]) > 1e6 || (i >= actJ && a[i] != 0.0)) return false;
        return true;
    }

    public static WeldStateSnapshotDto? TryReadWeldState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) || !TryBool(p, "recipe_configured", out bool rcfg) ||
            !TryStr(p, "recipe_id", out var rid) || !TryNonEmptyStr(p, "weld_state", out var wst) ||
            wst is not ("IDLE" or "PREFLOW" or "IGNITING" or "ARC_ACTIVE" or "CRATER_FILL" or "POSTFLOW" or "FAULT_LATCHED") ||
            !TryNonEmptyStr(p, "fault_code", out var fc) || !TryNonEmptyStr(p, "weave_pattern", out var wpat) ||
            wpat is not ("NONE" or "TRIANGULAR" or "SINUSOIDAL" or "LINEAR" or "CIRCULAR" or "FIGURE8" or "CRESCENT") ||
            !TryNum(p["weave_amplitude_mm"], out double wamp) || wamp < 0.0 ||
            !TryNum(p["weave_wavelength_mm"], out double wlen) || wlen < 0.0 ||
            !TryBool(p, "arc_cmd", out bool acmd) || !TryBool(p, "arc_on", out bool aon) ||
            !TryBool(p, "gas_valve_cmd", out bool gcmd) || !TryBool(p, "gas_pressure_ok", out bool gok) ||
            !TryBool(p, "power_source_fault", out bool pf) || !TryBool(p, "dry_run", out bool dry) ||
            !TryBool(p, "has_weld_job", out bool hj) || !TryStr(p, "job_id", out var jid) || !TryStr(p, "provenance_hash", out var ph) ||
            p["requested"] is not JsonObject ro || p["measured"] is not JsonObject mo ||
            !TryNum(ro["wire_feed_mm_min"], out double rwf) || rwf < 0.0 || !TryNum(ro["voltage_v"], out double rv) || rv < 0.0 ||
            !TryNum(ro["current_a"], out double rc) || rc < 0.0 || !TryNum(ro["travel_speed_mm_s"], out double rts) || rts < 0.0 ||
            !TryNum(mo["wire_feed_mm_min"], out double mwf) || mwf < 0.0 || !TryNum(mo["voltage_v"], out double mv) || mv < 0.0 ||
            !TryNum(mo["current_a"], out double mc) || mc < 0.0) return null;
        double wf8 = 0.5;
        if (p.ContainsKey("weave_figure8_ratio") && (!TryNum(p["weave_figure8_ratio"], out wf8) || wf8 < 0.0 || wf8 > 1.0)) return null;
        if (wpat == "FIGURE8" && wf8 <= 0.0) return null;
        ulong fbTs = 0;
        if (p.ContainsKey("last_feedback_ts_ns") && !TryUlong(p["last_feedback_ts_ns"], out fbTs)) return null;
        return new WeldStateSnapshotDto(cfg, rcfg, rid, wst, fc, wpat, wamp, wlen, acmd, aon, gcmd, gok, pf, dry, hj, jid, ph, fbTs, rwf, rv, rc, rts, mwf, mv, mc, wf8);
    }

    public static ScanStateSnapshotDto? TryReadScanState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryBool(p, "perception_configured", out bool pcfg) || !TryBool(p, "perception_online", out bool pon) ||
            !TryBool(p, "has_proposal", out bool hp) || !TryNonEmptyStr(p, "review_status", out var rst) ||
            rst is not ("none" or "proposal" or "accepted" or "rejected") ||
            !TryStr(p, "proposal_id", out var pid) || !TryStr(p, "workpiece_frame_id", out var wpf) ||
            !TryNum(p["confidence"], out double conf) || conf < 0.0 || conf > 1.0 ||
            !TryNum(p["rms_residual_mm"], out double rms) || rms < 0.0 || !TryUlong(p["scene_revision"], out ulong srev) ||
            p["seam_points_wp_mm"] is not JsonArray pts || pts.Count > 128 ||
            !TryNonEmptyStr(p, "last_collision_verdict", out var lcv) ||
            lcv is not ("CLEAR" or "INVALID_INPUT" or "SCENE_PARSE_ERROR" or "SCENE_STALE" or "FLOOR_COLLISION" or "SELF_COLLISION" or "OBB_COLLISION") ||
            !TryStr(p, "last_colliding_id", out var lcid)) return null;
        foreach (var item in pts) if (!TryArr(item, 3, out _)) return null;
        if (hp != (rst == "proposal")) return null;
        if ((pid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(pid, allowBase: true)) ||
            (wpf.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(wpf, allowBase: false))) return null;
        if (hp && (pid.Length == 0 || wpf.Length == 0 || conf <= 0.0 || pts.Count < 2)) return null;
        return new ScanStateSnapshotDto(cfg, pcfg, pon, hp, rst, pid, wpf, conf, rms, srev, pts.Count, lcv, lcid);
    }

    public static CalibrationStateSnapshotDto? TryReadCalibrationState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryBool(p, "tcp_active", out bool ta) || !TryStr(p, "tcp_id", out var tid) ||
            (tid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(tid, allowBase: true)) ||
            !TryNonNegInt(p, "tcp_points_recorded", out int tpr) || !TryBool(p, "last_tcp_valid", out bool ltv) ||
            !TryArr(p["last_tcp_xyz_mm"], 3, out var xyz) || !TryNum(p["last_tcp_rms_mm"], out double lrms) || lrms < 0.0 ||
            !TryBool(p, "base_active", out bool ba) || !TryStr(p, "base_frame_id", out var bfid) ||
            (bfid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(bfid, allowBase: false)) ||
            !TryNonNegInt(p, "base_points_recorded", out int bpr) || !TryUlong(p["frame_revision"], out ulong frev)) return null;
        return new CalibrationStateSnapshotDto(cfg, ta, tid, tpr, ltv, xyz, lrms, ba, bfid, bpr, frev);
    }

    public static DataPlaneStateDto? TryReadDataPlaneState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) || !TryBool(p, "session_open", out bool sopen) ||
            !TryStr(p, "session_id", out var sid) || !TryUlong(p["d1_records_written"], out ulong d1w) ||
            !TryUlong(p["dropped_d1_records"], out ulong d1d) || !TryUlong(p["d1_records_decimated"], out ulong d1dec) ||
            !TryUlong(p["last_d1_ts_ns"], out ulong lastTs) || !TryUlong(p["operator_events"], out ulong opEv) ||
            !TryUlong(p["ui_events"], out ulong uiEv) || !TryUlong(p["safety_events"], out ulong safeEv) ||
            !TryUlong(p["interventions"], out ulong intrv) || !TryBool(p, "disk_probe_valid", out bool dpv) ||
            !TryNum(p["disk_usage_pct"], out double dup) || dup < 0.0 || dup > 100.0 ||
            !TryBool(p, "disk_warning_active", out bool dwa) || !TryBool(p, "d1_shedding_active", out bool dsa) ||
            !TryNonEmptyStr(p, "disk_alert", out var dalert) || dalert is not ("OK" or "DISK_WARNING" or "UNKNOWN") ||
            !TryBool(p, "safety_logging_protected", out bool slp) || !TryBool(p, "perception_configured", out bool pcfg) ||
            !TryBool(p, "perception_online", out bool pon) || !TryBool(p, "registry_synced", out bool rsyn) ||
            !TryUlong(p["registry_revision"], out ulong rrev) || !TryStr(p, "active_model_id", out var amid) ||
            !TryStr(p, "active_model_version", out var amver) || !TryStr(p, "active_model_sha256", out var amsha) ||
            !TryBool(p, "has_canary_model", out bool hcm) || !TryStr(p, "canary_model_version", out var cmver) ||
            !TryBool(p, "has_previous_model", out bool hpm)) return null;
        if ((sopen && (!dpv && (!dsa || !dwa) || sid.Length == 0)) || (dsa && !dwa) || (dwa != (dalert == "DISK_WARNING")) ||
            (!dpv && dalert == "OK") || (dpv && dup > 80.0 && !dwa) || (!pcfg && pon) || (!rsyn && (hcm || hpm))) return null;
        if (rsyn && (amid.Length == 0 || amver.Length == 0 || !DataFlywheelFormatter.IsValidSha256(amsha))) return null;
        if (hcm && cmver.Length == 0) return null;
        return new DataPlaneStateDto(cfg, sopen, sid, d1w, d1d, d1dec, lastTs, opEv, uiEv, safeEv, intrv,
            dpv, dup, dwa, dsa, dalert, slp, pcfg, pon, rsyn, rrev, amid, amver, amsha, hcm, cmver, hpm);
    }

    public static ModelRegistryStateDto? TryReadModelRegistry(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryUlong(p["revision"], out ulong rev) ||
            p["active"] is not JsonObject act || !TryNonEmptyStr(act, "model_id", out var aid) ||
            !TryNonEmptyStr(act, "model_version", out var aver) || !TryStr(act, "manifest_sha256", out var asha) ||
            !DataFlywheelFormatter.IsValidSha256(asha) || !TryBool(p, "has_canary", out bool hc) ||
            !TryBool(p, "has_previous", out bool hp)) return null;
        string cid = "", cver = "", csha = "", pver = "", psha = "";
        if (hc)
        {
            if (p["canary"] is not JsonObject can || !TryNonEmptyStr(can, "model_id", out cid) ||
                !TryNonEmptyStr(can, "model_version", out cver) || !TryStr(can, "manifest_sha256", out csha) ||
                !DataFlywheelFormatter.IsValidSha256(csha)) return null;
        }
        else if (p["canary"] is not null) return null;
        if (hp)
        {
            if (p["previous"] is not JsonObject prev || !TryNonEmptyStr(prev, "model_version", out pver) ||
                !TryStr(prev, "manifest_sha256", out psha) || !DataFlywheelFormatter.IsValidSha256(psha)) return null;
        }
        else if (p["previous"] is not null) return null;
        return new ModelRegistryStateDto(rev, aid, aver, asha, hc, cid, cver, csha, hp, pver, psha);
    }

    public static ExternalAxesStateDto? TryReadExternalAxesState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryNonNegInt(p, "ext_axis_count", out int cnt) || cnt > 5 || (!cfg && cnt != 0) ||
            p["axes"] is not JsonArray axArr || axArr.Count != cnt ||
            !TryNonEmptyStr(p, "calib_phase", out var cph) || cph is not ("IDLE" or "POSITIONER_BASE" or "WORKPIECE_FRAME" or "VERIFICATION") ||
            !TryNonEmptyStr(p, "calib_state", out var cst) || cst is not ("IDLE" or "IN_PROGRESS" or "COMPLETED" or "CALIB_ERROR") ||
            !TryNonNegInt(p, "points_recorded", out int pr) || !TryNonNegInt(p, "points_required", out int preq) ||
            !TryBool(p, "base_calibrated", out bool bc) || !TryBool(p, "workpiece_calibrated", out bool wc) || !TryBool(p, "verified", out bool ver) ||
            !TryNum(p["max_verify_deviation_mm"], out double maxDev) || maxDev < 0.0 || !TryUlong(p["calib_revision"], out ulong crev) ||
            !TryNonEmptyStr(p, "rtcp_job_state", out var rjs) || rjs is not ("EMPTY" or "PREFLIGHT_OK" or "RUNNING" or "PAUSED" or "COMPLETED" or "STOPPED" or "ABORTED") ||
            !TryStr(p, "rtcp_job_id", out var rjid) || (rjid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(rjid, allowBase: true)) ||
            !TryNum(p["max_gravity_residual_deg"], out double maxGrav) || maxGrav < 0.0 || maxGrav > 180.0 ||
            !TryNonEmptyStr(p, "last_collision_verdict", out var lcv) ||
            lcv is not ("CLEAR" or "INVALID_INPUT" or "SCENE_PARSE_ERROR" or "SCENE_STALE" or "FLOOR_COLLISION" or "SELF_COLLISION" or "OBB_COLLISION") ||
            !TryStr(p, "last_colliding_id", out var lcid)) return null;
        bool corrupt = false;
        if (p.ContainsKey("calib_corrupt") && !TryBool(p, "calib_corrupt", out corrupt)) return null;
        if (corrupt && cst != "CALIB_ERROR") return null;
        var items = new List<ExternalAxisItemDto>(cnt);
        int prevIdx = 2;
        for (int k = 0; k < cnt; k++)
        {
            if (axArr[k] is not JsonObject ao || !TryNonNegInt(ao, "index", out int idx) || idx <= prevIdx || idx > 10 ||
                !TryNonEmptyStr(ao, "name", out var nm) || !ScanSupervisionFormatter.IsSafeNonBaseId(nm, allowBase: true) ||
                !TryNonEmptyStr(ao, "type", out var tp) || tp is not ("rotary" or "prismatic") ||
                !TryNum(ao["q_rad"], out double qRad) || Math.Abs(qRad) > 1e4 ||
                !TryNum(ao["qd_rad_s"], out double qdRad) || Math.Abs(qdRad) > 1e4 ||
                !TryNum(ao["q_min_rad"], out double qMin) || !TryNum(ao["q_max_rad"], out double qMax) ||
                Math.Abs(qMin) > 1e4 || Math.Abs(qMax) > 1e4 || qMin >= qMax) return null;
            prevIdx = idx;
            double qDeg = tp == "rotary" ? HmiUnits.RadToDeg(qRad) : 0.0;
            double qMm = tp == "prismatic" ? HmiUnits.MetersToMm(qRad) : 0.0;
            if (tp == "rotary" && ao.ContainsKey("q_deg"))
            {
                if (!TryNum(ao["q_deg"], out double wireDeg) || Math.Abs(wireDeg - qDeg) > 1e-2) return null;
                qDeg = wireDeg;
            }
            if (tp == "prismatic" && ao.ContainsKey("q_mm"))
            {
                if (!TryNum(ao["q_mm"], out double wireMm) || Math.Abs(wireMm - qMm) > 1e-2) return null;
                qMm = wireMm;
            }
            items.Add(new ExternalAxisItemDto(idx, nm, tp, qRad, qDeg, qdRad, qMin, qMax, qMm));
        }
        return new ExternalAxesStateDto(cfg, cnt, items, cph, cst, corrupt, pr, preq, bc, wc, ver, maxDev, crev, rjs, rjid, maxGrav, lcv, lcid);
    }

    public static SeamTrackingStateDto? TryReadSeamTrackingState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryBool(p, "allow_seam_offset", out bool allow) || !TryBool(p, "enabled", out bool en) ||
            !TryBool(p, "require_arc_on", out bool reqArc) || !TryNonEmptyStr(p, "tracking_state", out var tst) ||
            tst is not ("OFF" or "ARMED" or "TRACKING" or "LOST_DECAY" or "PERCEPTION_OFFLINE" or "FAULT_ABORTED") ||
            !TryNonEmptyStr(p, "active_ik_solver", out var slv) || slv is not ("ANALYTICAL" or "NUMERICAL" or "UNCONFIGURED") ||
            !TryNonEmptyStr(p, "active_wrist_type", out var wst) || wst is not ("spherical" or "offset" or "non_spherical" or "none") ||
            !TryNonEmptyStr(p, "joint_preset", out var jpr) || jpr is not ("v_groove" or "lap" or "fillet" or "auto") ||
            !TryBool(p, "perception_online", out bool pon) ||
            !TryNum(p["lateral_offset_mm"], out double lat) || Math.Abs(lat) > 1e4 ||
            !TryNum(p["height_offset_mm"], out double hgt) || Math.Abs(hgt) > 1e4 ||
            !TryArr(p["applied_offset_base_mm"], 3, out var app) || app.Any(x => Math.Abs(x) > 1e4) ||
            !TryBool(p, "clamped_envelope", out bool cenv) || !TryBool(p, "clamped_20pct", out bool c20) ||
            !TryNum(p["confidence"], out double conf) || conf is < 0.0 or > 1.0 ||
            !TryUlong(p["lost_frames"], out ulong lfr) || lfr > uint.MaxValue) return null;
        if ((!cfg && (allow || slv != "UNCONFIGURED" || wst != "none")) || (!allow && en)) return null;
        return new SeamTrackingStateDto(cfg, allow, en, reqArc, tst, slv, wst, jpr, pon, lat, hgt, app, cenv, c20, conf, (uint)lfr);
    }

    public static Workcell6dStateDto? TryReadWorkcell6dState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryBool(p, "perception_configured", out bool pcfg) || !TryBool(p, "perception_online", out bool pon) ||
            !TryStr(p, "sensor_id", out var sid) || (sid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(sid, allowBase: true)) ||
            !TryBool(p, "hand_eye_calibrated", out bool heCal) || !TryBool(p, "hand_eye_corrupt", out bool heCor) ||
            !TryBool(p, "hand_eye_synced", out bool heSyn) || !TryUlong(p["hand_eye_revision"], out ulong heRev) ||
            !TryNum(p["hand_eye_rms_mm"], out double heRms) || heRms < 0.0 || !TryNum(p["hand_eye_rot_deg"], out double heRot) || heRot < 0.0 ||
            !TryArr(p["T_flange_sensor"], 16, out var tfs) || !TryBool(p, "last_abc_valid", out bool abcOk) ||
            !TryStr(p, "last_abc_tcp_id", out var abcId) || (abcId.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(abcId, allowBase: false)) ||
            !TryArr(p["last_abc_rpy_rad"], 3, out var abcRpy) || !TryBool(p, "last_base4_valid", out bool b4Ok) ||
            !TryStr(p, "last_base4_frame_id", out var b4Id) || (b4Id.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(b4Id, allowBase: false)) ||
            !TryNum(p["last_base4_rms_mm"], out double b4Rms) || b4Rms < 0.0 ||
            !TryBool(p, "has_pose_proposal", out bool hp) || !TryNonEmptyStr(p, "pose_review_status", out var prs) ||
            prs is not ("none" or "proposal" or "accepted" or "rejected") ||
            !TryStr(p, "pose_proposal_id", out var ppid) || (ppid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(ppid, allowBase: true)) ||
            !TryStr(p, "workpiece_frame_id", out var wpf) || (wpf.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(wpf, allowBase: false)) ||
            !TryNum(p["pose_rms_mm"], out double prms) || prms < 0.0 ||
            !TryNum(p["pose_inlier_ratio"], out double pinl) || pinl is < 0.0 or > 1.0 ||
            !TryNum(p["pose_confidence"], out double pconf) || pconf is < 0.0 or > 1.0 ||
            !TryArr(p["T_base_workpiece"], 16, out var tbw) || !TryBool(p, "dp_armed", out bool dpArm) ||
            !TryNum(p["last_dp_cost"], out double dpCost) || dpCost < 0.0 ||
            !TryNum(p["last_dp_max_gravity_deg"], out double dpGrav) || dpGrav is < 0.0 or > 180.0 ||
            !TryNum(p["last_dp_min_sigma"], out double dpSig) || dpSig < 0.0 ||
            !TryBool(p, "last_dp_used_numerical_ik", out bool dpNum) ||
            !TryNonEmptyStr(p, "last_collision_verdict", out var lcv) ||
            lcv is not ("CLEAR" or "INVALID_INPUT" or "SCENE_PARSE_ERROR" or "SCENE_STALE" or "FLOOR_COLLISION" or "SELF_COLLISION" or "OBB_COLLISION") ||
            !TryStr(p, "last_colliding_id", out var lcid)) return null;
        if ((!cfg && (heCal || hp || dpArm)) || (!pcfg && pon) || (heCor && heCal) || (heSyn && (!pon || !heCal)) || (hp != (prs == "proposal"))) return null;
        if (hp && (ppid.Length == 0 || wpf.Length == 0 || pconf <= 0.0 || pinl <= 0.0)) return null;
        if ((heCal && !Workcell6dSupervisionFormatter.IsValidRigid16(tfs)) || ((hp || prs == "accepted") && !Workcell6dSupervisionFormatter.IsValidRigid16(tbw))) return null;
        return new Workcell6dStateDto(cfg, pcfg, pon, sid, heCal, heCor, heSyn, heRev, heRms, heRot, tfs, abcOk, abcId, abcRpy, b4Ok, b4Id, b4Rms,
            hp, prs, ppid, wpf, prms, pinl, pconf, tbw, dpArm, dpCost, dpGrav, dpSig, dpNum, lcv, lcid);
    }


    public static MultiSeamCadZoneStateDto? TryReadMultiSeamCadZoneState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryBool(p, "perception_configured", out bool pcfg) || !TryBool(p, "perception_online", out bool pon) ||
            !TryUlong(p["zone_revision"], out ulong zrev) || !TryBool(p, "zone_corrupt", out bool zcor) ||
            !TryNonNegInt(p, "cartesian_zone_count", out int czCnt) || czCnt > 8 ||
            !TryNonNegInt(p, "axis_zone_count", out int azCnt) || azCnt > 8 ||
            !TryNonEmptyStr(p, "last_zone_verdict", out var lzv) ||
            lzv is not ("CLEAR" or "CARTESIAN_ZONE_VIOLATION" or "AXIS_ZONE_VIOLATION" or "INVALID_CONFIG" or "INVALID_INPUT") ||
            !TryNonNegInt(p, "last_violated_zone_id", out int lvz) || lvz > 255 ||
            !TryBool(p, "ext_root_4pin_calibrated", out bool ext4) ||
            !TryNum(p["ext_root_rms_mm"], out double erms) || erms < 0.0 ||
            !TryNum(p["ext_root_max_err_mm"], out double emax) || emax < 0.0 ||
            !TryArr(p["ext_root_pin_faceplate_mm"], 3, out var epin) ||
            !TryArr(p["T_base_posroot"], 16, out var tbp) || (ext4 && !Workcell6dSupervisionFormatter.IsValidRigid16(tbp)) ||
            !TryBool(p, "has_cad_proposal", out bool hcad) || !TryNonEmptyStr(p, "cad_review_status", out var crs) ||
            crs is not ("none" or "proposal" or "accepted" or "rejected") ||
            !TryStr(p, "cad_proposal_id", out var cpid) || (cpid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(cpid, allowBase: true)) ||
            !TryStr(p, "cad_assembly_id", out var casm) || (casm.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(casm, allowBase: true)) ||
            !TryStr(p, "cad_workpiece_frame_id", out var cwpf) || (cwpf.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(cwpf, allowBase: false)) ||
            !TryNonNegInt(p, "cad_total_candidates", out int ctot) || !TryNonNegInt(p, "cad_accessible_count", out int cacc) ||
            !TryNonNegInt(p, "cad_occluded_count", out int cocc) || ctot < cacc + cocc ||
            !TryNonNegInt(p, "accepted_seam_count", out int asc) ||
            !TryBool(p, "multiseam_armed", out bool msArm) ||
            !TryStr(p, "multiseam_job_id", out var msJid) || (msJid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(msJid, allowBase: true)) ||
            !TryNonNegInt(p, "multiseam_window_count", out int msWin) ||
            !TryNum(p["multiseam_air_travel_mm"], out double msAir) || msAir < 0.0 ||
            !TryNum(p["multiseam_max_gravity_deg"], out double msGrav) || msGrav is < 0.0 or > 180.0 ||
            !TryNum(p["last_jog_locked_err_mm"], out double jerr) || jerr < 0.0 ||
            !TryNum(p["last_jog_max_tcp_mm_s"], out double jspd) || jspd < 0.0) return null;
        if ((!cfg && (ext4 || hcad || msArm || czCnt > 0 || azCnt > 0)) || (!pcfg && pon) || (zcor && (czCnt > 0 || azCnt > 0)) ||
            (hcad != (crs == "proposal")) || (hcad && (cpid.Length == 0 || casm.Length == 0 || cwpf.Length == 0 || ctot == 0)) ||
            asc > 12 || (msArm && (msJid.Length == 0 || msWin is < 2 or > 12))) return null;
        return new MultiSeamCadZoneStateDto(cfg, pcfg, pon, zrev, zcor, czCnt, azCnt, lzv, lvz, ext4, erms, emax, epin, tbp,
            hcad, crs, cpid, casm, cwpf, ctot, cacc, cocc, asc, msArm, msJid, msWin, msAir, msGrav, jerr, jspd);
    }

    public static Wave7CellSplineStateDto? TryReadWave7CellSplineState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryBool(p, "perception_configured", out bool pcfg) || !TryBool(p, "perception_online", out bool pon) ||
            !TryStr(p, "active_tcp_id", out var tid) || (tid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(tid, allowBase: true)) ||
            !TryBool(p, "payload_staged", out bool pstg) || !TryBool(p, "payload_corrupt", out bool pcor) ||
            !TryBool(p, "payload_verified", out bool pver) || !TryBool(p, "payload_gate_ok", out bool pgate) ||
            !TryNonEmptyStr(p, "payload_status", out var pst) ||
            pst is not ("NOT_FOUND" or "OK" or "UNVERIFIED_LOAD" or "PAYLOAD_OVERLOAD" or "CORRUPT_REGISTRY" or "UNSUPPORTED_VERSION" or "IO_ERROR" or "INVALID_ARGUMENT") ||
            !TryUlong(p["payload_revision"], out ulong prev) || !TryNum(p["payload_mass_kg"], out double pmass) || pmass is < 0.0 or > 1e6 ||
            !TryNum(p["payload_velocity_scale"], out double pvel) || pvel is < 0.0 or > 1.0 ||
            !TryNum(p["payload_accel_jerk_scale"], out double paj) || paj is < 0.0 or > 1.0 ||
            !TryBool(p, "user_saf_closed", out bool usaf) || !TryBool(p, "aut_ext_enabled", out bool aen) || !TryBool(p, "aut_ext_configured", out bool acfg) ||
            !TryNonEmptyStr(p, "aut_ext_fault_code", out var afc) ||
            afc is not ("NONE" or "INVALID_CONFIG" or "SHIPPING_1025_MOVE_ENABLE_BLOCKED" or "NOT_EXT_MODE" or "ESTOP_ACTIVE" or "USER_SAF_OPEN" or "PAYLOAD_FAULT" or "MOVE_ENABLE_LOW" or "DRIVES_OFF_ACTIVE" or "PGNO_PARITY_ERROR" or "PGNO_DECODE_ERROR" or "PGNO_NOT_ALLOWLISTED") ||
            !TryBool(p, "peri_rdy", out bool prdy) || !TryBool(p, "stopmess", out bool smsg) || !TryBool(p, "pro_act", out bool pact) || !TryBool(p, "pgno_req", out bool preq) ||
            !TryNonNegInt(p, "decoded_pgno", out int pgno) || pgno > 65535 ||
            !TryStr(p, "selected_job_id", out var sjid) || (sjid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(sjid, allowBase: true)) ||
            !TryBool(p, "has_groove_proposal", out bool hgrv) || !TryNonEmptyStr(p, "groove_review_status", out var grs) ||
            grs is not ("none" or "proposal" or "accepted" or "rejected") ||
            !TryStr(p, "groove_proposal_id", out var gpid) || (gpid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(gpid, allowBase: true)) ||
            !TryStr(p, "groove_seam_id", out var gsid) || (gsid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(gsid, allowBase: true)) ||
            !TryStr(p, "groove_workpiece_frame_id", out var gwpf) || (gwpf.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(gwpf, allowBase: false)) ||
            !TryNonNegInt(p, "groove_pass_count", out int gpass) || gpass > 8 ||
            !TryNum(p["groove_arc_length_mm"], out double garc) || garc < 0.0 ||
            !TryNum(p["groove_max_root_gap_mm"], out double ggap) || ggap < 0.0 ||
            !TryBool(p, "spline_multipass_armed", out bool spArm) ||
            !TryStr(p, "spline_job_id", out var spJid) || (spJid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(spJid, allowBase: true)) ||
            !TryNonNegInt(p, "spline_window_count", out int spWin) || !TryNum(p["spline_arc_length_mm"], out double spArc) || spArc < 0.0 ||
            !TryBool(p, "can_retrace_or_restart", out bool canRtr) || !TryNonNegInt(p, "halted_step", out int hSt) || !TryNonNegInt(p, "overlap_step", out int ovSt) ||
            !TryBool(p, "backward_warning_acked", out bool bwdAck) || !TryBool(p, "overlap_ready", out bool ovRdy) ||
            !TryNum(p["last_retrace_mm"], out double rtrMm) || rtrMm < 0.0 ||
            !TryStr(p, "last_bundle_id", out var bid) || (bid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(bid, allowBase: true)) ||
            !TryStr(p, "last_bundle_manifest_sha256", out var bsha)) return null;
        if ((!cfg && (pstg || pcor || hgrv || spArm || canRtr || bwdAck || ovRdy)) || (!pcfg && pon) || (pcor && (pgate || pstg)) ||
            (pgate && (pvel < 0.25 || paj < 0.25 || (pstg ? (!pver || pst != "OK") : pst != "NOT_FOUND"))) ||
            (hgrv != (grs == "proposal")) || (hgrv && (gpid.Length == 0 || gsid.Length == 0 || gwpf.Length == 0 || gpass < 1 || garc < 2.0)) ||
            (spArm && (spJid.Length == 0 || spWin > 8)) ||
            ((bsha.Length > 0) != (bid.Length > 0)) || (bsha.Length > 0 && !DataFlywheelFormatter.IsValidSha256(bsha))) return null;
        return new Wave7CellSplineStateDto(cfg, pcfg, pon, tid, pstg, pcor, pver, pgate, pst, prev, pmass, pvel, paj,
            usaf, aen, acfg, afc, prdy, smsg, pact, preq, pgno, sjid, hgrv, grs, gpid, gsid, gwpf, gpass, garc, ggap,
            spArm, spJid, spWin, spArc, canRtr, hSt, ovSt, bwdAck, ovRdy, rtrMm, bid, bsha);
    }

    public static Wave8CellOpsStateDto? TryReadWave8CellOpsState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "configured", out bool cfg) ||
            !TryBool(p, "perception_configured", out bool pcfg) || !TryBool(p, "perception_online", out bool pon) || (!pcfg && pon) ||
            !TryBool(p, "logbook_corrupt", out bool lcor) || !TryNonNegInt(p, "logbook_size", out int lsz) || lsz > 512 ||
            !TryNonNegInt(p, "logbook_protected_count", out int lprot) || lprot > lsz ||
            !TryUlong(p["logbook_evicted_count"], out ulong lev) || !TryUlong(p["logbook_overrun_rejected_count"], out ulong lovr) ||
            !TryUlong(p["logbook_filter_mask"], out ulong lfmk) || lfmk > 0x3FFFFUL || !TryUlong(p["logbook_revision"], out ulong lrev) ||
            !TryStr(p, "last_logbook_code", out var lcode) || (lcode.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(lcode, true)) ||
            !TryStr(p, "last_logbook_message", out var lmsg) || !Wave8SupervisionFormatter.IsSafeText(lmsg, 1024, true) ||
            !TryNonEmptyStr(p, "submit_state", out var sst) || sst is not ("DESELECTED" or "RUNNING" or "STOPPED" or "ERROR_STATE") ||
            !TryNonNegInt(p, "submit_rule_count", out int srules) || srules > 32 ||
            !TryBool(p, "rob_stop_latched", out bool rstop) || !TryNonEmptyStr(p, "latched_stop_mode", out var lsm) ||
            lsm is not ("NONE" or "RAMP_DOWN" or "PATH_MAINTAINING") || (rstop != (lsm != "NONE")) ||
            !TryBool(p, "submit_has_conflict", out bool sconf) || !TryUlong(p["submit_conflict_mask64"], out ulong scmk) || (sconf != (scmk != 0UL)) ||
            !TryUlong(p["submit_out_values_mask64"], out ulong sout) || !TryUlong(p["submit_cycle_count"], out ulong scyc) ||
            !TryBool(p, "cia402_armed", out bool carm) || !TryNonEmptyStr(p, "cia402_state", out var cst) ||
            cst is not ("NOT_READY_TO_SWITCH_ON" or "SWITCH_ON_DISABLED" or "READY_TO_SWITCH_ON" or "SWITCHED_ON" or "OPERATION_ENABLED" or "QUICK_STOP_ACTIVE" or "FAULT_REACTION_ACTIVE" or "FAULT") ||
            !TryNonNegInt(p, "cia402_statusword", out int csw) || csw > 65535 || !TryNonNegInt(p, "cia402_controlword", out int ccw) || ccw > 65535 ||
            !TryBool(p, "cia402_operation_enabled", out bool cop) || (cop != (cst == "OPERATION_ENABLED")) || !TryBool(p, "cia402_fault_latched", out bool cflt) ||
            !TryNonEmptyStr(p, "host_os", out var hos) || !Wave8SupervisionFormatter.IsSafeText(hos, 64) ||
            !TryBool(p, "preempt_rt_detected", out bool prt) || !TryBool(p, "hard_rt_qualified", out bool hrq) || (hrq && !prt) ||
            !TryBool(p, "timing_tier_passed", out bool ttp) || !TryUlong(p["rt_qual_failure_mask"], out ulong rfmk) || rfmk > uint.MaxValue ||
            !TryUlong(p["rt_total_cycles"], out ulong rtcyc) || !TryUlong(p["rt_p99_jitter_ns"], out ulong rj99) || !TryUlong(p["rt_max_jitter_ns"], out ulong rjmx) ||
            !TryBool(p, "has_bead_proposal", out bool hbp) || !TryNonEmptyStr(p, "bead_review_status", out var brs) ||
            brs is not ("none" or "proposal" or "accepted" or "rejected" or "defect_acked") || !TryBool(p, "bead_reject_latched", out bool brj) ||
            !TryStr(p, "bead_proposal_id", out var bpid) || (bpid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(bpid, true)) ||
            !TryStr(p, "bead_seam_id", out var bsid) || (bsid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(bsid, true)) ||
            !TryStr(p, "bead_workpiece_frame_id", out var bwpf) || (bwpf.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(bwpf, false)) ||
            !TryNonEmptyStr(p, "bead_quality_class", out var bqc) || bqc is not ("NONE" or "PASS_QUALITY" or "REWORK_CAP_PROPOSAL" or "REJECT_DEFECT") ||
            !TryBool(p, "bead_rework_permitted", out bool brwk) || !TryNonEmptyStr(p, "bead_defect_reason", out var bdr) || !Wave8SupervisionFormatter.IsSafeText(bdr, 240) ||
            !TryNum(p["bead_travel_trim_ratio"], out double bttr) || Math.Abs(bttr) > 0.20 + 1e-6 ||
            !TryNum(p["bead_wire_trim_ratio"], out double bwtr) || Math.Abs(bwtr) > 0.20 + 1e-6 ||
            !TryNum(p["bead_confidence"], out double bconf) || bconf is < 0.0 or > 1.0 ||
            !TryStr(p, "active_skill_id", out var skid) || (skid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(skid, true)) ||
            !TryNonEmptyStr(p, "active_skill_kind", out var skk) || skk is not ("MACHINE_TEND_PICK_PLACE" or "POSTWELD_LASER_INSPECT_SWEEP" or "APPROVED_CAP_REWORK_PASS") ||
            !TryNonEmptyStr(p, "skill_lifecycle_state", out var sks) || sks is not ("IDLE" or "PREFLIGHTED" or "RUNNING" or "PAUSED_PATH_BRAKE" or "COMPLETED" or "CANCELLED" or "FAULT_RECOVERY") ||
            !TryBool(p, "skill_arc_enabled", out bool skarc) || !TryBool(p, "skill_trim_clamped", out bool skclm) ||
            !TryNonNegInt(p, "skill_total_steps", out int skstp) || skstp > 200000 ||
            !TryNum(p["skill_max_tcp_speed_mm_s"], out double skspd) || skspd is < 0.0 or > 5000.0) return null;
        if ((!cfg && (lcor || hbp || brj || carm)) || (hbp && brj) || ((hbp || brj) != (brs == "proposal")) ||
            ((hbp || brj) && (bpid.Length == 0 || bsid.Length == 0 || bwpf.Length == 0)) ||
            (brj && (brwk || bqc != "REJECT_DEFECT")) || (hbp && bqc != "REWORK_CAP_PROPOSAL")) return null;
        return new Wave8CellOpsStateDto(cfg, pcfg, pon, lcor, lsz, lprot, lev, lovr, (uint)lfmk, lrev, lcode, lmsg,
            sst, srules, rstop, lsm, sconf, scmk, sout, scyc, carm, cst, csw, ccw, cop, cflt,
            hos, prt, hrq, ttp, (uint)rfmk, rtcyc, rj99, rjmx, hbp, brs, brj, bpid, bsid, bwpf, bqc, brwk, bdr, bttr, bwtr, bconf,
            skid, skk, sks, skarc, skclm, skstp, skspd);
    }

    public static IReadOnlyList<LogbookEntryDto>? TryReadLogbookEntries(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || p["entries"] is not JsonArray arr || arr.Count > 256 ||
            !TryNonNegInt(p, "total_size", out int tot) || tot > 512 || !TryNonNegInt(p, "protected_count", out int prot) || prot > tot ||
            !TryUlong(p["filter_mask"], out ulong fm) || fm > 0x3FFFFUL) return null;
        var list = new List<LogbookEntryDto>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonObject o || !TryUlong(o["seq"], out ulong seq) || seq == 0UL || !TryLong(o["epoch_ms"], out long ems) || ems < 0 ||
                !TryNonEmptyStr(o, "kss_timestamp", out var kts) || !Wave8SupervisionFormatter.IsSafeText(kts, 40) ||
                !TryNonEmptyStr(o, "type", out var tp) || tp is not ("STATUS" or "NOTIFICATION" or "ACKNOWLEDGEMENT" or "WAIT" or "DIALOG" or "ERROR_MSG") ||
                !TryNonEmptyStr(o, "user_class", out var uc) || uc is not ("USER" or "EXPERT" or "INTERNAL") ||
                !TryNonEmptyStr(o, "code", out var cd) || !ScanSupervisionFormatter.IsSafeNonBaseId(cd, true) ||
                !TryNonEmptyStr(o, "module_name", out var md) || !ScanSupervisionFormatter.IsSafeNonBaseId(md, true) ||
                !TryNonEmptyStr(o, "message", out var msg) || !Wave8SupervisionFormatter.IsSafeText(msg, 1024) ||
                !TryBool(o, "safety_protected", out bool sp)) return null;
            list.Add(new LogbookEntryDto(seq, ems, kts, tp, uc, cd, md, msg, sp));
        }
        return list;
    }

    public static RtQualificationSnapshotDto? TryReadRtQualificationSnapshot(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryNonEmptyStr(p, "host_os", out var hos) || !Wave8SupervisionFormatter.IsSafeText(hos, 64) ||
            !TryStr(p, "kernel_release", out var krel) || !Wave8SupervisionFormatter.IsSafeText(krel, 128, true) ||
            !TryBool(p, "preempt_rt_detected", out bool prt) || !TryBool(p, "mlockall_active", out bool mlk) || !TryBool(p, "rt_priority_active", out bool rtp) ||
            !TryBool(p, "hard_rt_qualified", out bool hq) || (hq && !prt) || !TryBool(p, "timing_tier_passed", out bool ttp) ||
            !TryUlong(p["failure_mask"], out ulong fmk) || fmk > uint.MaxValue || !TryUlong(p["failure_count"], out ulong fct) || fct > 32UL ||
            !TryUlong(p["total_cycles"], out ulong tcyc) || !TryUlong(p["sample_count"], out ulong scnt) || !TryUlong(p["overrun_cycles"], out ulong ocyc) ||
            !TryUlong(p["p50_period_ns"], out ulong p50) || !TryUlong(p["p99_period_ns"], out ulong p99) ||
            !TryUlong(p["p99_jitter_ns"], out ulong j99) || !TryUlong(p["max_jitter_ns"], out ulong jmx) ||
            !TryUlong(p["p99_work_ns"], out ulong w99) || !TryUlong(p["max_work_ns"], out ulong wmx)) return null;
        return new RtQualificationSnapshotDto(hos, krel, prt, mlk, rtp, hq, ttp, (uint)fmk, (uint)fct, tcyc, scnt, ocyc, p50, p99, j99, jmx, w99, wmx);
    }

    private static bool TryReadOptIdentityField(JsonObject obj, string key, out string val, bool safeId, int maxLen)
    {
        val = "";
        if (!obj.ContainsKey(key) || obj[key] is null) return true;
        if (obj[key] is not JsonValue jv || !jv.TryGetValue<string>(out var s) || s is null) return false;
        if (s.Length == 0) return true;
        if (safeId ? !ControlAuthorityCodec.IsSafeClientId(s) : !ControlAuthorityCodec.IsPrintableAsciiToken(s, maxLen)) return false;
        val = s; return true;
    }

    private static bool IsPayloadOk(JsonObject p) => !p.ContainsKey("ok") || (TryBool(p, "ok", out bool ok) && ok);
    private static bool TryBool(JsonObject p, string k, out bool v) { v = false; return p[k] is JsonValue jv && jv.TryGetValue(out v); }
    private static bool TryStr(JsonObject p, string k, out string v) { v = ""; return p[k] is JsonValue jv && jv.TryGetValue<string>(out var s) && (v = s) is not null; }
    private static bool TryNonEmptyStr(JsonObject p, string k, out string v) => TryStr(p, k, out v) && v.Length > 0;
    private static bool TryLong(JsonNode? n, out long v)
    {
        v = 0; if (n is not JsonValue jv) return false;
        return jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetInt64(out v))
            : (jv.TryGetValue(out v) || (jv.TryGetValue(out int iv) && (v = iv) == iv) || (jv.TryGetValue(out uint uv) && (v = uv) == uv) || (jv.TryGetValue(out short sv) && (v = sv) == sv) || (jv.TryGetValue(out ushort us) && (v = us) == us) || (jv.TryGetValue(out sbyte sb) && (v = sb) == sb) || (jv.TryGetValue(out byte bv) && (v = bv) == bv) || (jv.TryGetValue(out ulong ul) && ul <= long.MaxValue && (v = (long)ul) >= 0));
    }
    internal static bool TryUlong(JsonNode? n, out ulong v)
    {
        v = 0; if (n is not JsonValue jv) return false;
        return jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetUInt64(out v))
            : (jv.TryGetValue(out v) || (jv.TryGetValue(out uint uv) && (v = uv) == uv) || (jv.TryGetValue(out ushort us) && (v = us) == us) || (jv.TryGetValue(out byte bv) && (v = bv) == bv) || (jv.TryGetValue(out long lv) && lv >= 0 && (v = (ulong)lv) == (ulong)lv) || (jv.TryGetValue(out int iv) && iv >= 0 && (v = (ulong)iv) == (ulong)iv) || (jv.TryGetValue(out short sv) && sv >= 0 && (v = (ulong)sv) == (ulong)sv) || (jv.TryGetValue(out sbyte sb) && sb >= 0 && (v = (ulong)sb) == (ulong)sb));
    }
    private static bool TryNum(JsonNode? n, out double v)
    {
        v = 0; if (n is not JsonValue jv) return false;
        bool ok = jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out v))
            : (jv.TryGetValue(out v) || (jv.TryGetValue(out float fv) && double.IsFinite(v = fv)) || (jv.TryGetValue(out decimal dm) && double.IsFinite(v = (double)dm)) || (TryLong(n, out long lv) && double.IsFinite(v = lv)) || (TryUlong(n, out ulong ul) && double.IsFinite(v = ul)));
        return ok && double.IsFinite(v);
    }
    private static bool TryNonNegInt(JsonObject p, string k, out int v) { v = 0; return TryLong(p[k], out long lv) && lv is >= 0 and <= int.MaxValue && (v = (int)lv) >= 0; }
    private static bool OptNonNegInt(JsonObject p, string k, out int v) { v = 0; return !p.ContainsKey(k) || TryNonNegInt(p, k, out v); }
    private static bool TryVerdict(JsonNode? n, out string s)
    {
        s = "";
        if (TryLong(n, out long c)) { s = c switch { 0 => "ACCEPT", 1 => "CLAMP", 2 => "REJECT", 3 => "UNKNOWN", _ => "" }; return s.Length > 0; }
        return n is JsonValue jv && jv.TryGetValue<string>(out var sv) && sv is "ACCEPT" or "CLAMP" or "REJECT" or "UNKNOWN" && (s = sv).Length > 0;
    }
    private static bool TryArr(JsonNode? n, int len, out double[] r)
    {
        r = Array.Empty<double>(); if (n is not JsonArray a || a.Count != len) return false;
        var res = new double[len];
        for (int i = 0; i < len; i++) if (!TryNum(a[i], out res[i])) return false;
        r = res; return true;
    }
}

public sealed class ConnectionFreshnessTracker
{
    private readonly object _sync = new();
    private readonly long _staleTimeoutMs;
    private bool _connected, _hasValidMessage;
    private long _lastValidMs;

    public ConnectionFreshnessTracker(long staleTimeoutMs = 500)
    {
        if (staleTimeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(staleTimeoutMs));
        _staleTimeoutMs = staleTimeoutMs;
    }

    public void MarkConnected(long nowMs) { if (nowMs < 0) throw new ArgumentOutOfRangeException(nameof(nowMs)); lock (_sync) { _connected = true; _hasValidMessage = false; _lastValidMs = nowMs; } }
    public void MarkDisconnected() { lock (_sync) { _connected = false; _hasValidMessage = false; } }
    public void RecordValidMessage(long nowMs) { if (nowMs < 0) throw new ArgumentOutOfRangeException(nameof(nowMs)); lock (_sync) { _connected = true; _hasValidMessage = true; _lastValidMs = nowMs; } }
    public ConnectionFreshnessState Evaluate(long nowMs)
    {
        if (nowMs < 0) throw new ArgumentOutOfRangeException(nameof(nowMs));
        lock (_sync)
            return !_connected ? ConnectionFreshnessState.Disconnected
                : (!_hasValidMessage || nowMs < _lastValidMs || (nowMs - _lastValidMs) > _staleTimeoutMs) ? ConnectionFreshnessState.StaleTelemetry
                : ConnectionFreshnessState.ConnectedFresh;
    }
}
