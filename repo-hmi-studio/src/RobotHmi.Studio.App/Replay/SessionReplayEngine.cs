using System.Text.Json;
using System.Text.Json.Nodes;
using RobotHmi.Scene3D.Core;
using RobotHmi.Scene3D.Avalonia;

namespace RobotHmi.Studio.Replay;

public sealed record D1JointSample(
    ulong TsNs, ulong Seq, int ActiveJoints, ushort JointKindMask11,
    double[] Q11, double[] Qd11, double[] CmdQ11, byte SafetyVerdict, ushort ViolationCode);

public sealed record D3WeldSample(
    ulong TsNs, string State, string FaultCode, bool ArcOn, bool GasValveOn,
    bool WeaveActive, bool DryRun, double WireFeedMmMin, double VoltageV, double CurrentA);

public sealed record D7OperatorEvent(ulong TsNs, string Event, string Action, string Reason, string CorrelationId);
public sealed record D8UiEvent(ulong TsNs, string Event, string Type, string Outcome, string Detail);

public sealed record D9AiPrediction(
    ulong TsNs, string Role, string Model, string ModelVersion, string ModelSha256,
    string ActiveModelId, string ActiveModelVersion, double DeltaMm, double DeltaDeg,
    double CanaryLatencyMs, bool BudgetExceeded, string CanaryStatus,
    double Confidence, double InlierRatio, double IcpRmsMm);

public sealed record D10SafetyEvent(
    ulong TsNs, string Severity, string Violation, ushort ViolationCode, string Action, string RecoveryHint);

public sealed record ReplayFrameSnapshot(
    ulong TargetTsNs, D1JointSample D1, D3WeldSample? D3, D7OperatorEvent? D7,
    D8UiEvent? D8, D9AiPrediction? D9, D10SafetyEvent? D10,
    ulong D1SkewNs, ulong MaxEventSkewNs, bool Within1MsSync);

public sealed record ShadowCanaryDivergenceSummary(
    int TotalD9Count, int ShadowCanaryCount, double MeanDeltaMm, double MaxDeltaMm,
    double MeanDeltaDeg, double MaxDeltaDeg, double MeanLatencyMs, double MaxLatencyMs,
    int BudgetExceededCount, int NonOkCount);

public sealed record ReplayLoadResult(bool Ok, string ErrorCode, string Detail, ulong MaxInterStreamSkewNs);

/// <summary>
/// Sandboxed multimodal D1..D10 session replay engine with binary-search timestamp synchronization (&lt; 1 ms),
/// 11-axis Digital Twin viewport playback, and D9 Active vs Shadow Canary divergence aggregation.
/// </summary>
public sealed class SessionReplayEngine
{
    public const ulong MaxSyncSkewNs = 1_000_000UL; // 1.0 ms

    private readonly List<D1JointSample> _d1 = [];
    private readonly List<D3WeldSample> _d3 = [];
    private readonly List<D7OperatorEvent> _d7 = [];
    private readonly List<D8UiEvent> _d8 = [];
    private readonly List<D9AiPrediction> _d9 = [];
    private readonly List<D9AiPrediction> _d9Session = [];
    private readonly List<D10SafetyEvent> _d10 = [];

    public bool IsLoaded => _d1.Count > 0;
    public ulong StartTsNs => _d1.Count > 0 ? _d1[0].TsNs : 0UL;
    public ulong EndTsNs => _d1.Count > 0 ? _d1[^1].TsNs : 0UL;
    public IReadOnlyList<D1JointSample> D1Samples => _d1;
    public IReadOnlyList<D3WeldSample> D3Samples => _d3;
    public IReadOnlyList<D7OperatorEvent> D7Events => _d7;
    public IReadOnlyList<D8UiEvent> D8Events => _d8;
    public IReadOnlyList<D9AiPrediction> D9Predictions => _d9;
    public IReadOnlyList<D10SafetyEvent> D10SafetyEvents => _d10;

    public ReplayLoadResult LoadSession(string sessionDir, string? perceptionDataDir = null, string? allowedRoot = null)
    {
        Clear();
        if (!TryValidateDirectory(sessionDir, allowedRoot, out var fullSess))
            return new(false, "PATH_DENIED", "invalid_session_dir", ulong.MaxValue);
        string? fullPerc = null;
        if (!string.IsNullOrWhiteSpace(perceptionDataDir))
        {
            if (!TryValidateDirectory(perceptionDataDir, allowedRoot, out fullPerc))
                return new(false, "PATH_DENIED", "invalid_perception_dir", ulong.MaxValue);
        }

        var d1Check = CheckSafeFile(fullSess, "joint_states.jsonl", out var d1Path);
        if (d1Check == SafeFileCheck.Missing) return new(false, "MISSING_D1", "joint_states.jsonl_missing", ulong.MaxValue);
        if (d1Check == SafeFileCheck.Denied) return new(false, "PATH_DENIED", "unsafe_file:joint_states.jsonl", ulong.MaxValue);

        if (!ParseJsonl(d1Path, _d1, TryParseD1, static x => x.TsNs, out var err)) { Clear(); return new(false, "PARSE_ERROR", $"d1:{err}", ulong.MaxValue); }
        if (_d1.Count == 0) { Clear(); return new(false, "EMPTY_D1", "no_d1_samples", ulong.MaxValue); }

        if (!TryLoadOptionalStream(fullSess, "weld_process.jsonl", "d3", _d3, TryParseD3, static x => x.TsNs, out var failRes)) return failRes!;
        if (!TryLoadOptionalStream(fullSess, "operator_events.jsonl", "d7", _d7, TryParseD7, static x => x.TsNs, out failRes)) return failRes!;
        if (!TryLoadOptionalStream(fullSess, "ui_events.jsonl", "d8", _d8, TryParseD8, static x => x.TsNs, out failRes)) return failRes!;
        if (!TryLoadOptionalStream(fullSess, "safety_events.jsonl", "d10", _d10, TryParseD10, static x => x.TsNs, out failRes)) return failRes!;
        if (!TryLoadOptionalStream(fullSess, "ai_predictions.jsonl", "d9_sess", _d9Session, TryParseD9, static x => x.TsNs, out failRes)) return failRes!;
        _d9.AddRange(_d9Session);

        string d9Sess = Path.Combine(fullSess, "ai_predictions.jsonl");
        if (fullPerc is not null)
        {
            var cmp = OperatingSystem.IsWindows() ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal;
            var d9PercCheck = CheckSafeFile(fullPerc, "ai_predictions.jsonl", out var d9Perc);
            if (d9PercCheck == SafeFileCheck.Denied) { Clear(); return new(false, "PATH_DENIED", "unsafe_file:ai_predictions.jsonl", ulong.MaxValue); }
            if (d9PercCheck == SafeFileCheck.Valid && !string.Equals(d9Perc, d9Sess, cmp))
            {
                var extra = new List<D9AiPrediction>();
                if (!ParseJsonl(d9Perc, extra, TryParseD9, static x => x.TsNs, out err)) { Clear(); return new(false, "PARSE_ERROR", $"d9_perc:{err}", ulong.MaxValue); }
                _d9.AddRange(extra);
                _d9.Sort(static (a, b) => a.TsNs.CompareTo(b.TsNs));
            }
        }

        ulong maxSkew = ComputeMaxInterStreamSkewToD1Ns(includeD9: true);
        return new(true, "", "", maxSkew);
    }

    public ulong ComputeMaxInterStreamSkewToD1Ns(bool includeD9 = true)
    {
        if (_d1.Count == 0) return ulong.MaxValue;
        ulong maxSkew = 0UL;
        foreach (var r in _d3) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(r.TsNs));
        foreach (var r in _d7) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(r.TsNs));
        foreach (var r in _d8) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(r.TsNs));
        foreach (var r in _d10) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(r.TsNs));
        if (includeD9) foreach (var r in _d9Session) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(r.TsNs));
        return maxSkew;
    }

    public ReplayFrameSnapshot? SeekNormalized(double normalized01)
    {
        if (!IsLoaded) return null;
        double t = double.IsFinite(normalized01) ? Math.Clamp(normalized01, 0.0, 1.0) : 0.0;
        ulong span = EndTsNs >= StartTsNs ? EndTsNs - StartTsNs : 0UL;
        ulong target = StartTsNs + (ulong)Math.Round(span * t);
        return SeekToTimestampNs(target);
    }

    public ReplayFrameSnapshot? SeekToTimestampNs(ulong targetTsNs)
    {
        if (!IsLoaded) return null;
        ulong clamped = Math.Clamp(targetTsNs, StartTsNs, EndTsNs);
        var (d1, d1Skew) = FindNearest(_d1, clamped, static x => x.TsNs);
        var d3 = FindLastAtOrBefore(_d3, clamped, static x => x.TsNs);
        var d7 = FindLastAtOrBefore(_d7, clamped, static x => x.TsNs);
        var d8 = FindLastAtOrBefore(_d8, clamped, static x => x.TsNs);
        var d9 = FindLastAtOrBefore(_d9, clamped, static x => x.TsNs);
        var d9Sess = FindLastAtOrBefore(_d9Session, clamped, static x => x.TsNs);
        var d10 = FindLastAtOrBefore(_d10, clamped, static x => x.TsNs);
        ulong maxSkew = d1Skew;
        if (d3 is not null) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(d3.TsNs));
        else if (_d3.Count > 0)
        {
            var nearestD3 = FindNearestOrNull(_d3, clamped, static x => x.TsNs, out _);
            if (nearestD3 is not null) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(nearestD3.TsNs));
        }
        if (d7 is not null) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(d7.TsNs));
        if (d8 is not null) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(d8.TsNs));
        if (d9Sess is not null) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(d9Sess.TsNs));
        if (d10 is not null) maxSkew = Math.Max(maxSkew, NearestD1SkewNs(d10.TsNs));
        bool within1Ms = d1Skew < MaxSyncSkewNs && maxSkew < MaxSyncSkewNs;
        return new ReplayFrameSnapshot(clamped, d1, d3, d7, d8, d9, d10, d1Skew, maxSkew, within1Ms);
    }

    public ShadowCanaryDivergenceSummary ComputeShadowCanaryDivergence()
    {
        int shadowCount = 0, overBudget = 0, nonOk = 0;
        double sumMm = 0, maxMm = 0, sumDeg = 0, maxDeg = 0, sumLat = 0, maxLat = 0;
        foreach (var r in _d9)
        {
            if (!string.Equals(r.Role, "shadow_canary", StringComparison.OrdinalIgnoreCase)) continue;
            shadowCount++;
            sumMm += r.DeltaMm; maxMm = Math.Max(maxMm, r.DeltaMm);
            sumDeg += r.DeltaDeg; maxDeg = Math.Max(maxDeg, r.DeltaDeg);
            sumLat += r.CanaryLatencyMs; maxLat = Math.Max(maxLat, r.CanaryLatencyMs);
            if (r.BudgetExceeded) overBudget++;
            if (!string.Equals(r.CanaryStatus, "OK", StringComparison.OrdinalIgnoreCase)) nonOk++;
        }
        return shadowCount == 0
            ? new(_d9.Count, 0, 0, 0, 0, 0, 0, 0, 0, 0)
            : new(_d9.Count, shadowCount, sumMm / shadowCount, maxMm, sumDeg / shadowCount, maxDeg,
                  sumLat / shadowCount, maxLat, overBudget, nonOk);
    }

    public static bool SyncFrameToViewport(
        ReplayFrameSnapshot frame, RobotKinematicsModel3D kinematics,
        Scene3DFrameBuilder builder, AvaloniaScene3DViewportControl viewport, ulong seq = 1)
    {
        if (frame is null || kinematics is null || builder is null || viewport is null) return false;
        int n = kinematics.Joints.Count;
        if (n <= 0 || n > frame.D1.Q11.Length) return false;
        var fk = NdofKinematics3D.ComputeFk(kinematics, frame.D1.Q11.AsSpan(0, n));
        builder.SetRobotState(kinematics, fk);
        var snap = builder.BuildDiffSnapshot(seq, (long)(frame.TargetTsNs / 1_000_000UL));
        viewport.SyncSceneGraph(in snap);
        return true;
    }

    public void Clear() { _d1.Clear(); _d3.Clear(); _d7.Clear(); _d8.Clear(); _d9.Clear(); _d9Session.Clear(); _d10.Clear(); }

    private ulong NearestD1SkewNs(ulong tsNs)
    {
        var (_, skew) = FindNearest(_d1, tsNs, static x => x.TsNs);
        return skew;
    }

    private static (T Item, ulong SkewNs) FindNearest<T>(List<T> list, ulong target, Func<T, ulong> tsOf)
    {
        int idx = LowerBound(list, target, tsOf);
        if (idx <= 0) return (list[0], AbsDiff(tsOf(list[0]), target));
        if (idx >= list.Count) return (list[^1], AbsDiff(tsOf(list[^1]), target));
        ulong diffLo = AbsDiff(tsOf(list[idx - 1]), target);
        ulong diffHi = AbsDiff(tsOf(list[idx]), target);
        return diffLo <= diffHi ? (list[idx - 1], diffLo) : (list[idx], diffHi);
    }

    private static T? FindNearestOrNull<T>(List<T> list, ulong target, Func<T, ulong> tsOf, out ulong skewNs) where T : class
    {
        if (list.Count == 0) { skewNs = 0UL; return null; }
        var r = FindNearest(list, target, tsOf);
        skewNs = r.SkewNs;
        return r.Item;
    }

    private static T? FindLastAtOrBefore<T>(List<T> list, ulong target, Func<T, ulong> tsOf) where T : class
    {
        if (list.Count == 0) return null;
        int idx = UpperBound(list, target, tsOf);
        return idx > 0 ? list[idx - 1] : null;
    }

    private static int LowerBound<T>(List<T> list, ulong target, Func<T, ulong> tsOf)
    {
        int lo = 0, hi = list.Count;
        while (lo < hi) { int mid = lo + ((hi - lo) >> 1); if (tsOf(list[mid]) < target) lo = mid + 1; else hi = mid; }
        return lo;
    }

    private static int UpperBound<T>(List<T> list, ulong target, Func<T, ulong> tsOf)
    {
        int lo = 0, hi = list.Count;
        while (lo < hi) { int mid = lo + ((hi - lo) >> 1); if (tsOf(list[mid]) <= target) lo = mid + 1; else hi = mid; }
        return lo;
    }

    private static ulong AbsDiff(ulong a, ulong b) => a >= b ? a - b : b - a;

    private enum SafeFileCheck { Missing, Valid, Denied }

    private bool TryLoadOptionalStream<T>(
        string fullSess, string fileName, string streamTag, List<T> target,
        RowParser<T> parser, Func<T, ulong> tsOf, out ReplayLoadResult? failure)
    {
        failure = null;
        var chk = CheckSafeFile(fullSess, fileName, out var path);
        if (chk == SafeFileCheck.Missing) return true;
        if (chk == SafeFileCheck.Denied) { Clear(); failure = new(false, "PATH_DENIED", $"unsafe_file:{fileName}", ulong.MaxValue); return false; }
        if (!ParseJsonl(path, target, parser, tsOf, out var err)) { Clear(); failure = new(false, "PARSE_ERROR", $"{streamTag}:{err}", ulong.MaxValue); return false; }
        return true;
    }

    private static bool IsReparseOrLink(string path) =>
        (File.GetAttributes(path) & FileAttributes.ReparsePoint) != 0 ||
        (Directory.Exists(path) ? (FileSystemInfo)new DirectoryInfo(path) : new FileInfo(path)).LinkTarget is not null;

    private static SafeFileCheck CheckSafeFile(string fullDir, string fileName, out string fullPath)
    {
        fullPath = Path.Combine(fullDir, fileName);
        try
        {
            if (new FileInfo(fullPath).LinkTarget is not null || new DirectoryInfo(fullPath).LinkTarget is not null)
                return SafeFileCheck.Denied;
            if (!Path.Exists(fullPath)) return SafeFileCheck.Missing;
            if (Directory.Exists(fullPath) || IsReparseOrLink(fullPath)) return SafeFileCheck.Denied;
            var fi = new FileInfo(fullPath);
            if (!fi.Exists || fi.Length > 256L * 1024 * 1024) return SafeFileCheck.Denied;
            return SafeFileCheck.Valid;
        }
        catch { return SafeFileCheck.Denied; }
    }

    private static bool HasUnsafePathInput(string p) =>
        string.IsNullOrWhiteSpace(p) || p.Any(c => c < 0x20) ||
        p.StartsWith(@"\\", StringComparison.Ordinal) || p.StartsWith("//", StringComparison.Ordinal) ||
        p.Split(['/', '\\']).Any(s => s == "..");

    private static bool TryValidateDirectory(string dir, string? allowedRoot, out string fullDir)
    {
        fullDir = "";
        if (HasUnsafePathInput(dir)) return false;
        try
        {
            string? fullRoot = null;
            if (!string.IsNullOrWhiteSpace(allowedRoot))
            {
                if (HasUnsafePathInput(allowedRoot)) return false;
                fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(allowedRoot));
                if (!Directory.Exists(fullRoot) || IsReparseOrLink(fullRoot)) return false;
            }
            string rawCombined = fullRoot is not null && !Path.IsPathRooted(dir) ? Path.Combine(fullRoot, dir) : dir;
            fullDir = Path.TrimEndingDirectorySeparator(Path.GetFullPath(rawCombined));
            int colonStart = OperatingSystem.IsWindows() && fullDir.Length >= 2 && fullDir[1] == ':' ? 2 : 0;
            if (fullDir.IndexOf(':', colonStart) >= 0) return false;
            if (!Directory.Exists(fullDir) || IsReparseOrLink(fullDir)) return false;
            if (fullRoot is not null)
            {
                var cmp = OperatingSystem.IsWindows() ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal;
                string rootPrefix = fullRoot.EndsWith(Path.DirectorySeparatorChar) ? fullRoot : fullRoot + Path.DirectorySeparatorChar;
                if (!string.Equals(fullDir, fullRoot, cmp))
                {
                    if (!fullDir.StartsWith(rootPrefix, cmp)) return false;
                    string rel = fullDir[rootPrefix.Length..];
                    if (rel.Contains(':')) return false;
                    string cur = fullRoot;
                    foreach (var seg in rel.Split(Path.DirectorySeparatorChar, StringSplitOptions.RemoveEmptyEntries))
                    {
                        cur = Path.Combine(cur, seg);
                        if (!Directory.Exists(cur) || IsReparseOrLink(cur)) return false;
                    }
                }
            }
            return true;
        }
        catch { return false; }
    }

    private delegate bool RowParser<T>(JsonObject obj, out T item);

    private static bool ParseJsonl<T>(string path, List<T> target, RowParser<T> parser, Func<T, ulong> tsOf, out string error)
    {
        error = "";
        ulong prevTs = 0UL;
        bool hasPrev = false;
        try
        {
            foreach (string rawLine in File.ReadLines(path))
            {
                if (string.IsNullOrWhiteSpace(rawLine)) continue;
                if (rawLine.Length > 65536) { error = "line_too_large"; return false; }
                JsonNode? node;
                try { node = JsonNode.Parse(rawLine); } catch (JsonException) { error = "invalid_json"; return false; }
                if (node is not JsonObject obj || !parser(obj, out var item)) { error = "invalid_row"; return false; }
                ulong ts = tsOf(item);
                if (ts == 0UL || (hasPrev && ts < prevTs)) { error = "non_monotonic_ts"; return false; }
                prevTs = ts; hasPrev = true;
                target.Add(item);
            }
            return true;
        }
        catch { error = "io_error"; return false; }
    }

    private static bool TryParseD1(JsonObject o, out D1JointSample s)
    {
        s = default!;
        if (!TryU64(o, "ts_ns", out ulong ts) || !TryU64(o, "seq", out ulong seq)) return false;
        int act = 6;
        if (o.ContainsKey("active_joints"))
        {
            if (!TryU64(o, "active_joints", out ulong au) || au is < 3UL or > 11UL) return false;
            act = (int)au;
        }
        ushort mask = 0;
        if (o.ContainsKey("joint_kind_mask11"))
        {
            if (!TryU64(o, "joint_kind_mask11", out ulong mu) || mu >= (1UL << act)) return false;
            mask = (ushort)mu;
        }
        if (!TryArr11(o, "q11", "q", act, out var q11) || !TryArr11(o, "qd11", "qd", act, out var qd11) || !TryArr11(o, "cmd_q11", "cmd_q", act, out var cmd11)) return false;
        byte verdict = 0;
        if (o.ContainsKey("safety_verdict"))
        {
            if (!TryU64(o, "safety_verdict", out ulong vu) || vu > 3UL) return false;
            verdict = (byte)vu;
        }
        ushort vcode = 0;
        if (o.ContainsKey("violation_code"))
        {
            if (!TryU64(o, "violation_code", out ulong vcu) || vcu > ushort.MaxValue) return false;
            vcode = (ushort)vcu;
        }
        s = new(ts, seq, act, mask, q11, qd11, cmd11, verdict, vcode);
        return true;
    }

    private static bool TryParseD3(JsonObject o, out D3WeldSample s)
    {
        s = default!;
        if (!TryU64(o, "ts_ns", out ulong ts) || !TryStr(o, "state", out var st) || !TryStr(o, "fault_code", out var fc) ||
            !TryBool(o, "arc_on", out bool arc) || !TryBool(o, "gas_valve_on", out bool gas) ||
            !TryBool(o, "weave_active", out bool wv) || !TryBool(o, "dry_run", out bool dry)) return false;
        if ((o.ContainsKey("requested") && o["requested"] is not JsonObject) ||
            (o.ContainsKey("measured") && o["measured"] is not JsonObject))
            return false;
        var req = o["requested"] as JsonObject; var meas = o["measured"] as JsonObject;
        double wf = OptFin(req, "wire_feed_mm_min"), vv = OptFin(meas ?? req, "voltage_v"), ca = OptFin(meas ?? req, "current_a");
        if (!double.IsFinite(wf) || !double.IsFinite(vv) || !double.IsFinite(ca)) return false;
        s = new(ts, st, fc, arc, gas, wv, dry, wf, vv, ca);
        return true;
    }

    private static bool TryParseD7(JsonObject o, out D7OperatorEvent s)
    {
        s = default!;
        if (!TryU64(o, "ts_ns", out ulong ts) || !TryStr(o, "event", out var ev)) return false;
        s = new(ts, ev, OptStr(o, "action"), OptStr(o, "reason"), OptStr(o, "correlation_id"));
        return true;
    }

    private static bool TryParseD8(JsonObject o, out D8UiEvent s)
    {
        s = default!;
        if (!TryU64(o, "ts_ns", out ulong ts) || !TryStr(o, "event", out var ev)) return false;
        s = new(ts, ev, OptStr(o, "type"), OptStr(o, "outcome"), OptStr(o, "detail"));
        return true;
    }

    private static bool TryParseD9(JsonObject o, out D9AiPrediction s)
    {
        s = default!;
        if (!TryU64(o, "ts_ns", out ulong ts)) return false;
        double dmm = OptFin(o, "delta_mm"), ddeg = OptFin(o, "delta_deg"), lat = OptFin(o, "canary_latency_ms");
        double conf = OptFin(o, "confidence"), inl = OptFin(o, "inlier_ratio"), rms = OptFin(o, "icp_rms_mm");
        if (!double.IsFinite(dmm) || !double.IsFinite(ddeg) || !double.IsFinite(lat) ||
            !double.IsFinite(conf) || !double.IsFinite(inl) || !double.IsFinite(rms) || dmm < 0 || ddeg < 0 || lat < 0) return false;
        bool over = false;
        if (o.ContainsKey("budget_exceeded") && !TryBool(o, "budget_exceeded", out over)) return false;
        s = new(ts, OptStr(o, "role"), OptStr(o, "model"), OptStr(o, "model_version"), OptStr(o, "model_sha256"),
                OptStr(o, "active_model_id"), OptStr(o, "active_model_version"), dmm, ddeg, lat, over,
                OptStr(o, "canary_status"), conf, inl, rms);
        return true;
    }

    private static bool TryParseD10(JsonObject o, out D10SafetyEvent s)
    {
        s = default!;
        if (!TryU64(o, "ts_ns", out ulong ts) || !TryStr(o, "severity", out var sev) || !TryStr(o, "violation", out var viol)) return false;
        ushort vc = 0;
        if (o.ContainsKey("violation_code"))
        {
            if (!TryU64(o, "violation_code", out ulong vcu) || vcu > ushort.MaxValue) return false;
            vc = (ushort)vcu;
        }
        s = new(ts, sev, viol, vc, OptStr(o, "action"), OptStr(o, "recovery_hint"));
        return true;
    }

    private static bool TryArr11(JsonObject o, string primary, string fallback, int activeJoints, out double[] arr)
    {
        arr = new double[11];
        JsonArray? ja;
        if (o.ContainsKey(primary))
        {
            ja = o[primary] as JsonArray;
            if (ja is null) return false;
        }
        else
        {
            ja = o[fallback] as JsonArray;
        }
        if (ja is null || (ja.Count != 11 && ja.Count != 6) || ja.Count < activeJoints) return false;
        for (int i = 0; i < ja.Count; i++)
        {
            if (ja[i] is not JsonValue jv || !TryNum(jv, out double v) || !double.IsFinite(v) || Math.Abs(v) > 1e6) return false;
            if (i >= activeJoints && v != 0.0) return false;
            arr[i] = v;
        }
        return true;
    }

    private static bool TryU64(JsonObject o, string k, out ulong v)
    {
        v = 0;
        if (o[k] is not JsonValue jv) return false;
        if (jv.TryGetValue(out ulong u)) { v = u; return true; }
        if (jv.TryGetValue(out long l) && l >= 0) { v = (ulong)l; return true; }
        if (jv.TryGetValue(out int i) && i >= 0) { v = (ulong)i; return true; }
        return false;
    }
    private static bool TryBool(JsonObject o, string k, out bool v) { v = false; return o[k] is JsonValue jv && jv.TryGetValue(out v); }
    private static bool TryStr(JsonObject o, string k, out string v) { v = ""; return o[k] is JsonValue jv && jv.TryGetValue(out string? s) && s is not null && (v = s) is not null; }
    private static string OptStr(JsonObject o, string k) => TryStr(o, k, out var s) ? s : "";
    private static double OptFin(JsonObject? o, string k) =>
        o is null || !o.ContainsKey(k) ? 0.0 : (o[k] is JsonValue jv && TryNum(jv, out double d) ? d : double.NaN);
    private static bool TryNum(JsonValue jv, out double v)
    {
        if (jv.TryGetValue(out double d)) { v = d; return true; }
        if (jv.TryGetValue(out float f)) { v = f; return true; }
        if (jv.TryGetValue(out int i)) { v = i; return true; }
        if (jv.TryGetValue(out long l)) { v = l; return true; }
        if (jv.TryGetValue(out uint ui)) { v = ui; return true; }
        if (jv.TryGetValue(out ulong u)) { v = u; return true; }
        if (jv.TryGetValue(out decimal m)) { v = (double)m; return true; }
        v = double.NaN; return false;
    }
}
