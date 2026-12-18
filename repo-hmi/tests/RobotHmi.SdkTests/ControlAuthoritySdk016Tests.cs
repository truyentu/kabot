using System.Diagnostics;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.MockServer;
using RobotHmi.Protocol;

namespace RobotHmi.SdkTests;

public static class ControlAuthoritySdk016Tests
{
    private const string SampleTok = "0123456789abcdef0123456789abcdef";

    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    {
        if (!cond) throw new InvalidOperationException("SDK-016 AUTH TEST FAILED: " + msg);
    }

    public static void RunAll()
    {
        TestCodecCapabilitiesD2AFailClosedAndLegacyCompat();
        TestMastershipResponseCodecsAndSecretRedaction();
        TestD1AEnvelopeTransportAndOmitMastershipToken();
        TestMockServerLifecycleCompatStrictTakeoverExpiryStudioAndRaces();
        TestLiveCppDaemonMastershipCompatAndStrictIfConfigured();
        Console.WriteLine("[SDK-016-CONTROL-AUTH] ALL PASSED");
    }

    private sealed class PlainLegacyTransport : IHmiIpcTransport
    {
        public readonly List<string> SentTypes = [];
        public bool IsConnected { get; private set; }
        public void Connect(string rep, string pub, int tmo = 2000) => IsConnected = true;
        public void Disconnect() => IsConnected = false;
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl = null, int tmo = 1500)
        {
            SentTypes.Add(type);
            if (type == "HELLO")
                return new("ipc/1.1", "HELLO_ACK", cid, 10, new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1", ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1") });
            if (type == "JOG_STOP")
                return new("ipc/1.1", "JOG_STOP_ACK", cid, 11, new JsonObject { ["ok"] = true, ["runner_state"] = "IDLE" });
            return new("ipc/1.1", "PONG", cid, 12, new JsonObject { ["ok"] = true, ["status"] = "PONG" });
        }
        public bool TryPollEvent(out IpcEnvelopeDto? env, int tmo = 0) { env = null; return false; }
        public void Dispose() => Disconnect();
    }

    private sealed class SpyIdentityTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport, IIdentityAwareIpcTransport
    {
        public readonly List<(string Type, IpcRequestIdentity? Identity, string RawJson)> Calls = [];
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public bool IsConnected => inner.IsConnected;
        public void Connect(string rep, string pub, int tmo = 2000) => inner.Connect(rep, pub, tmo);
        public void Disconnect() => inner.Disconnect();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl = null, int tmo = 1500)
            => SendRequest(type, cid, pl, id: null, tmo);
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl, IpcRequestIdentity? id, int tmo = 1500)
        {
            string wire = IpcCodec.BuildRequestJson(type, cid, 100, pl, inner.SchemaVersion, id);
            Calls.Add((type, id, wire));
            return inner.SendRequest(type, cid, pl, id, tmo);
        }
        public bool TryPollEvent(out IpcEnvelopeDto? env, int tmo = 0) => inner.TryPollEvent(out env, tmo);
        public void Dispose() => inner.Dispose();
    }

    private sealed class RaceCallbackTransport(Func<string, string, JsonObject?, IpcRequestIdentity?, IpcEnvelopeDto> handler)
        : ISchemaNegotiableIpcTransport, IIdentityAwareIpcTransport
    {
        public string SchemaVersion { get; set; } = IpcCodec.SchemaV12;
        public bool IsConnected { get; set; }
        public void Connect(string rep, string pub, int tmo = 2000) => IsConnected = true;
        public void Disconnect() => IsConnected = false;
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl = null, int tmo = 1500)
            => SendRequest(type, cid, pl, null, tmo);
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl, IpcRequestIdentity? id, int tmo = 1500)
            => !IsConnected ? throw new IOException("disconnected") : handler(SchemaVersion, type, pl, id);
        public bool TryPollEvent(out IpcEnvelopeDto? env, int tmo = 0) { env = null; return false; }
        public void Dispose() => Disconnect();
    }

    private static JsonObject MakeCapabilitiesWithAuth(JsonObject auth) => new()
    {
        ["morphology"] = new JsonObject
        {
            ["configured"] = true, ["active_model_id"] = "kuka_kr10r1420", ["robot_name"] = "KUKA_KR10_R1420",
            ["kinematics_family"] = "URDF_NDOF", ["arm_dof"] = 6, ["num_joints"] = 6, ["num_external_axes"] = 0,
            ["joint_kind_mask11"] = 0u, ["supports_5dof_plus_e1"] = false, ["supports_legacy_8dof_positioner_rpc"] = false
        },
        ["process"] = new JsonObject
        {
            ["arc_welding"] = true, ["live_arc_execution_authorized"] = false, ["laser_seam_tracking"] = true,
            ["laser_3d_processing"] = false, ["staged_weld_job"] = true, ["hybrid_burst_ir"] = true, ["bounded_autonomy"] = true
        },
        ["backend"] = new JsonObject
        {
            ["backend_kind"] = "SIMULATED", ["driver_family"] = "SIMULATED_DRIVE", ["execution_model"] = "CYCLIC_SETPOINT",
            ["is_simulation"] = true, ["hardware_validated"] = false, ["cia402_sim_supervision_present"] = true
        },
        ["control_authority"] = auth
    };

    private static JsonObject MakeU1Authority(
        bool leaseSup = true, bool strict = false, bool active = false, string cid = "", string kind = "", uint ttl = 0u, ulong epoch = 0UL) => new()
    {
        ["role_model"] = (strict || active) ? "LEASE_SCOPED_ROLE" : "DAEMON_GLOBAL_ROLE",
        ["current_user_role"] = "OPERATOR",
        ["exclusive_mastership_enforced"] = strict || active,
        ["studio_allowlist_server_enforced"] = true,
        ["hardware_safety_owned"] = true,
        ["operation_mode"] = "MANUAL_T1",
        ["mastership_lease_supported"] = leaseSup,
        ["mastership_strict_mode"] = strict,
        ["mastership_active"] = active,
        ["mastership_client_id"] = cid,
        ["mastership_client_kind"] = kind,
        ["mastership_lease_ttl_ms"] = ttl,
        ["mastership_epoch"] = epoch
    };

    private static void TestCodecCapabilitiesD2AFailClosedAndLegacyCompat()
    {
        // 1. Legacy ipc/1.2 U2 daemon (0 of 7 additive keys) remains 100% compatible with defaults.
        var legacyAuth = new JsonObject
        {
            ["role_model"] = "DAEMON_GLOBAL_ROLE", ["current_user_role"] = "OPERATOR",
            ["exclusive_mastership_enforced"] = false, ["studio_allowlist_server_enforced"] = false,
            ["hardware_safety_owned"] = true, ["operation_mode"] = "MANUAL_T1"
        };
        var legacyCaps = ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(legacyAuth));
        Check(legacyCaps is { ControlAuthority: { MastershipLeaseSupported: false, MastershipStrictMode: false, MastershipActive: false, MastershipClientId: "", MastershipClientKind: "", MastershipLeaseTtlMs: 0u, MastershipEpoch: 0UL } });

        // 2. Valid 13-key U1 states: compat idle, strict idle, active lease, post-release compat (epoch >= 1, inactive).
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(MakeU1Authority())) is { ControlAuthority: { MastershipLeaseSupported: true, MastershipStrictMode: false, MastershipActive: false } });
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(MakeU1Authority(strict: true))) is { ControlAuthority: { RoleModel: "LEASE_SCOPED_ROLE", ExclusiveMastershipEnforced: true, MastershipStrictMode: true, MastershipActive: false } });
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(MakeU1Authority(active: true, cid: "kuka_1", kind: "HMI_KUKA", ttl: 2000u, epoch: 1UL))) is { ControlAuthority: { RoleModel: "LEASE_SCOPED_ROLE", MastershipActive: true, MastershipClientId: "kuka_1", MastershipClientKind: "HMI_KUKA", MastershipLeaseTtlMs: 2000u, MastershipEpoch: 1UL } });
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(MakeU1Authority(active: false, epoch: 3UL))) is { ControlAuthority: { MastershipActive: false, MastershipEpoch: 3UL } });

        // 3. Partial 7-key sets (missing any 1 of 7) MUST fail closed.
        string[] leaseKeys = ["mastership_lease_supported", "mastership_strict_mode", "mastership_active", "mastership_client_id", "mastership_client_kind", "mastership_lease_ttl_ms", "mastership_epoch"];
        foreach (string k in leaseKeys)
        {
            var partial = MakeU1Authority();
            partial.Remove(k);
            Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(partial)) is null, $"Partial missing {k} must fail closed");
        }

        // 4. Contradictory combinations MUST fail closed.
        var bad1 = MakeU1Authority(leaseSup: false); bad1["mastership_strict_mode"] = true; bad1["exclusive_mastership_enforced"] = true; bad1["role_model"] = "LEASE_SCOPED_ROLE";
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad1)) is null, "lease_supported=false + strict=true must fail closed");

        var bad2 = MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 2000u, epoch: 1UL); bad2["exclusive_mastership_enforced"] = false;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad2)) is null, "active=true + exclusive=false must fail closed");

        var bad3 = MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 2000u, epoch: 1UL); bad3["role_model"] = "DAEMON_GLOBAL_ROLE";
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad3)) is null, "active=true + DAEMON_GLOBAL_ROLE must fail closed");

        var bad4 = MakeU1Authority(active: false); bad4["role_model"] = "LEASE_SCOPED_ROLE";
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad4)) is null, "inactive compat + LEASE_SCOPED_ROLE must fail closed");

        var bad5 = MakeU1Authority(active: true, cid: "k1", kind: "STUDIO_READONLY", ttl: 2000u, epoch: 1UL);
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad5)) is null, "STUDIO_READONLY cannot hold active lease");

        var bad6 = MakeU1Authority(active: true, cid: "CON", kind: "HMI_KUKA", ttl: 2000u, epoch: 1UL);
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad6)) is null, "DOS device name client_id must fail closed");

        var bad7 = MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 249u, epoch: 1UL);
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad7)) is null, "ttl < 250 must fail closed");

        var bad8 = MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 10001u, epoch: 1UL);
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad8)) is null, "ttl > 10000 must fail closed");

        var bad9 = MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 2000u, epoch: 0UL);
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad9)) is null, "active with epoch=0 must fail closed");

        var bad10 = MakeU1Authority(active: false); bad10["mastership_client_id"] = "stale";
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad10)) is null, "inactive with non-empty client_id must fail closed");

        var bad11 = MakeU1Authority(active: false); bad11["mastership_lease_ttl_ms"] = 2000u;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeCapabilitiesWithAuth(bad11)) is null, "inactive with ttl != 0 must fail closed");

        var wireFloat = JsonNode.Parse(MakeCapabilitiesWithAuth(MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 2000u, epoch: 1UL)).ToJsonString())!.AsObject();
        ((JsonObject)wireFloat["control_authority"]!)["mastership_lease_ttl_ms"] = JsonNode.Parse("2000.0");
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(wireFloat) is null, "Wire JSON float 2000.0 for ttl must fail closed");
        var wireNegEpoch = JsonNode.Parse(MakeCapabilitiesWithAuth(MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 2000u, epoch: 1UL)).ToJsonString())!.AsObject();
        ((JsonObject)wireNegEpoch["control_authority"]!)["mastership_epoch"] = JsonNode.Parse("-1");
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(wireNegEpoch) is null, "Negative mastership_epoch must fail closed");
        var wireNegTtl = JsonNode.Parse(MakeCapabilitiesWithAuth(MakeU1Authority(active: true, cid: "k1", kind: "HMI_KUKA", ttl: 2000u, epoch: 1UL)).ToJsonString())!.AsObject();
        ((JsonObject)wireNegTtl["control_authority"]!)["mastership_lease_ttl_ms"] = JsonNode.Parse("-1");
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(wireNegTtl) is null, "Negative mastership_lease_ttl_ms must fail closed");
    }

    private static void TestMastershipResponseCodecsAndSecretRedaction()
    {
        // CONTROL_AUTHORITY_STATE valid + contradictory checks
        var stOk = MakeU1Authority(strict: true, active: true, cid: "cobot_1", kind: "HMI_COBOT", ttl: 1500u, epoch: 2UL);
        stOk["ok"] = true; stOk["policy_mode"] = "STRICT_MASTERSHIP_REQUIRED"; stOk["mastership_remaining_ttl_ms"] = 1200UL;
        stOk["expiry_count"] = 1UL; stOk["takeover_count"] = 0UL; stOk["last_transition_reason"] = "acquired";
        Check(ControlAuthorityCodec.TryReadControlAuthorityState(stOk) is { PolicyMode: ControlAuthorityPolicyMode.StrictMastershipRequired, RemainingTtlMs: 1200UL, ExpiryCount: 1UL, LastTransitionReason: "acquired" });

        var stBadPolicy = (JsonObject)stOk.DeepClone(); stBadPolicy["policy_mode"] = "COMPAT_LEASE_ACTIVATED";
        Check(ControlAuthorityCodec.TryReadControlAuthorityState(stBadPolicy) is null, "Mismatched policy_mode vs strict_mode must fail closed");
        var stBadRem = (JsonObject)stOk.DeepClone(); stBadRem["mastership_remaining_ttl_ms"] = 1501UL;
        Check(ControlAuthorityCodec.TryReadControlAuthorityState(stBadRem) is null, "remaining_ttl_ms > lease_ttl_ms must fail closed");

        // ACQUIRED valid + invalid + redaction
        var acqOk = new JsonObject
        {
            ["ok"] = true, ["lease_token"] = SampleTok, ["lease_epoch"] = 1UL, ["client_id"] = "kuka_1", ["client_kind"] = "HMI_KUKA",
            ["lease_ttl_ms"] = 2000u, ["remaining_ttl_ms"] = 2000UL, ["force_takeover"] = false, ["previous_client_id"] = ""
        };
        var acqDto = ControlAuthorityCodec.TryReadMastershipAcquired(acqOk);
        Check(acqDto is { LeaseToken: SampleTok, LeaseEpoch: 1UL, ClientKind: ControlAuthorityClientKind.HmiKuka, ForceTakeover: false });
        Check(!acqDto!.ToString().Contains(SampleTok, StringComparison.Ordinal) && acqDto.ToString().Contains("[REDACTED]", StringComparison.Ordinal), "AcquiredDto.ToString() must redact token");

        var idRec = new IpcRequestIdentity("kuka_1", "HMI_KUKA", SampleTok);
        Check(!idRec.ToString().Contains(SampleTok, StringComparison.Ordinal), "IpcRequestIdentity.ToString() must redact token");
        var envRec = new IpcEnvelopeDto("ipc/1.2", "SET_SPEED_OVERRIDE", "c1", 1, new JsonObject()) { ClientId = "kuka_1", ClientKind = "HMI_KUKA", MastershipToken = SampleTok };
        Check(!envRec.ToString().Contains(SampleTok, StringComparison.Ordinal), "IpcEnvelopeDto.ToString() must redact token");

        var badTokUpper = (JsonObject)acqOk.DeepClone(); badTokUpper["lease_token"] = SampleTok.ToUpperInvariant();
        Check(ControlAuthorityCodec.TryReadMastershipAcquired(badTokUpper) is null, "Uppercase hex token must fail closed");
        var badFtPrev = (JsonObject)acqOk.DeepClone(); badFtPrev["force_takeover"] = true;
        Check(ControlAuthorityCodec.TryReadMastershipAcquired(badFtPrev) is null, "force_takeover=true with empty previous_client_id must fail closed");
        var badNonFtPrev = (JsonObject)acqOk.DeepClone(); badNonFtPrev["previous_client_id"] = "other";
        Check(ControlAuthorityCodec.TryReadMastershipAcquired(badNonFtPrev) is null, "force_takeover=false with non-empty previous_client_id must fail closed");

        // RENEWED & RELEASED
        Check(ControlAuthorityCodec.TryReadMastershipRenewed(new JsonObject { ["ok"] = true, ["lease_epoch"] = 1UL, ["client_id"] = "kuka_1", ["client_kind"] = "HMI_KUKA", ["lease_ttl_ms"] = 1000u, ["remaining_ttl_ms"] = 1000UL }) is not null);
        Check(ControlAuthorityCodec.TryReadMastershipRenewed(new JsonObject { ["ok"] = true, ["lease_epoch"] = 0UL, ["client_id"] = "kuka_1", ["client_kind"] = "HMI_KUKA", ["lease_ttl_ms"] = 1000u, ["remaining_ttl_ms"] = 1000UL }) is null);
        Check(ControlAuthorityCodec.TryReadMastershipReleased(new JsonObject { ["ok"] = true, ["released"] = true, ["lease_epoch"] = 2UL, ["previous_client_id"] = "kuka_1", ["motion_cut"] = true, ["role_reset_to"] = "OPERATOR" }) is { Released: true, MotionCut: true, RoleResetTo: HmiUserRoleWire.Operator });
        Check(ControlAuthorityCodec.TryReadMastershipReleased(new JsonObject { ["ok"] = true, ["released"] = true, ["lease_epoch"] = 2UL, ["previous_client_id"] = "kuka_1", ["motion_cut"] = false, ["role_reset_to"] = "OPERATOR" }) is null);
        Check(ControlAuthorityCodec.TryReadMastershipReleased(new JsonObject { ["ok"] = true, ["released"] = true, ["lease_epoch"] = 2UL, ["previous_client_id"] = "kuka_1", ["motion_cut"] = true, ["role_reset_to"] = "EXPERT" }) is null);
    }

    private static void TestD1AEnvelopeTransportAndOmitMastershipToken()
    {
        // 1. IHmiIpcTransport & IpcEnvelopeDto IL contracts MUST remain untouched (5-arg .ctor & Deconstruct).
        var baseMembers = typeof(IHmiIpcTransport).GetMembers(BindingFlags.Public | BindingFlags.Instance | BindingFlags.DeclaredOnly);
        Check(baseMembers.Length == 6 && typeof(IDisposable).IsAssignableFrom(typeof(IHmiIpcTransport)), $"IHmiIpcTransport modified: {baseMembers.Length}"); // IsConnected + get_IsConnected + Connect + Disconnect + SendRequest + TryPollEvent
        Check(typeof(IHmiIpcTransport).IsAssignableFrom(typeof(IIdentityAwareIpcTransport)));
        Check(typeof(IIdentityAwareIpcTransport).GetMethod("SendRequest", [typeof(string), typeof(string), typeof(JsonObject), typeof(IpcRequestIdentity?), typeof(int)]) is not null);
        Check(typeof(IpcEnvelopeDto).GetConstructor([typeof(string), typeof(string), typeof(string), typeof(long), typeof(JsonObject)]) is not null, "IpcEnvelopeDto 5-param .ctor must remain untouched");
        Check(typeof(IpcEnvelopeDto).GetMethods(BindingFlags.Public | BindingFlags.Instance).Any(m => m.Name == "Deconstruct" && m.GetParameters().Length == 5), "IpcEnvelopeDto 5-param Deconstruct must remain untouched");

        // Direct wire TryParseEnvelopeUtf8 malformed top-level identity metadata vs 6 EMERGENCY_STOP immunity.
        string badTopWire = "{\"schema_version\":\"ipc/1.2\",\"type\":\"GET_STATUS\",\"correlation_id\":\"c1\",\"ts_ms\":10,\"client_id\":123,\"payload\":{}}";
        Check(IpcCodec.TryParseEnvelope(badTopWire, out var badParsed, out _) && badParsed is { IdentityMetadataInvalid: true, ClientId: "" });
        string badTokWire = "{\"schema_version\":\"ipc/1.2\",\"type\":\"GET_STATUS\",\"correlation_id\":\"c2\",\"ts_ms\":10,\"mastership_token\":\"bad space\",\"payload\":{}}";
        Check(IpcCodec.TryParseEnvelope(badTokWire, out var badTokParsed, out _) && badTokParsed is { IdentityMetadataInvalid: true, MastershipToken: "" });
        string badTopEstopWire = "{\"schema_version\":\"ipc/1.2\",\"type\":\"JOG_STOP\",\"correlation_id\":\"c3\",\"ts_ms\":10,\"client_id\":123,\"mastership_token\":\"bad space\",\"payload\":{}}";
        Check(IpcCodec.TryParseEnvelope(badTopEstopWire, out var estopParsed, out _) && estopParsed is { IdentityMetadataInvalid: false });

        // 2. Verify SpyIdentityTransport + wire JSON: Connect() does NOT auto-acquire, and mastership_token is NEVER sent on 6 EMERGENCY_STOP + HELLO + PING + ACQUIRE.
        using var inner = new InMemoryMockTransport();
        using var spy = new SpyIdentityTransport(inner);
        using var cli = new ZmtpIpcV11Client(spy);
        cli.ConfigureClientIdentity("kuka_spy_1", ControlAuthorityClientKind.HmiKuka);
        var hello = cli.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12);
        Check(hello.NegotiatedVersion == IpcCodec.SchemaV12 && !cli.HasActiveMastershipLease && spy.Calls.Count == 1 && spy.Calls[0].Type == "HELLO", "Connect() must NOT auto-acquire mastership (D2-A)");

        var acq = cli.AcquireControlMastership(leaseTtlMs: 2000);
        Check(acq is not null && cli.HasActiveMastershipLease);
        string tok = acq!.LeaseToken;

        // Mutator & JOG_KEEPALIVE{deadman_held:true} & RENEW MUST include top-level mastership_token.
        Check(cli.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }) is { Type: "SPEED_OVERRIDE_ACK", IsOk: true });
        Check(cli.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = true }) is { Type: "JOG_KEEPALIVE_ACK", IsOk: true });
        Check(cli.RenewControlMastership(2000) is not null);

        // All 6 EMERGENCY_STOP commands + PING + HELLO + ACQUIRE MUST omit mastership_token both in Identity and raw wire JSON!
        Check(cli.SendRaw("PING") is { Type: "PONG", IsOk: true });
        Check(cli.SendRaw("HELLO") is { Type: "HELLO_ACK", IsOk: true });
        Check(cli.SendRaw("JOG_STOP") is { Type: "JOG_STOP_ACK", IsOk: true });
        Check(cli.SendRaw("STOP_JOB") is { Type: "JOB_STOPPED", IsOk: true });
        Check(cli.SendRaw("STOP_HOMING") is { Type: "HOMING_STATE", IsOk: true });
        Check(cli.SendRaw("WELD_ARC_STOP") is { Type: "WELD_STATE", IsOk: true });
        Check(cli.SendRaw("DISARM_VLA_STREAM") is { Type: "VLA_STREAM_DISARMED", IsOk: true });
        Check(cli.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = false }) is { Type: "JOG_KEEPALIVE_ACK", IsOk: true });

        var withTok = spy.Calls.Where(c => c.Type is "SET_SPEED_OVERRIDE" or "RENEW_CONTROL_MASTERSHIP" || (c.Type == "JOG_KEEPALIVE" && c.RawJson.Contains("\"deadman_held\":true", StringComparison.Ordinal))).ToList();
        Check(withTok.Count == 3 && withTok.All(c => c.Identity?.MastershipToken == tok && c.RawJson.Contains($"\"mastership_token\":\"{tok}\"", StringComparison.Ordinal)));

        var withoutTok = spy.Calls.Where(c => c.Type is "HELLO" or "PING" or "ACQUIRE_CONTROL_MASTERSHIP" or "JOG_STOP" or "STOP_JOB" or "STOP_HOMING" or "WELD_ARC_STOP" or "DISARM_VLA_STREAM" || (c.Type == "JOG_KEEPALIVE" && c.RawJson.Contains("\"deadman_held\":false", StringComparison.Ordinal))).ToList();
        Check(withoutTok.Count == 10, $"Expected 10 omitted-token calls, got {withoutTok.Count}");
        foreach (var c in withoutTok)
            Check(string.IsNullOrEmpty(c.Identity?.MastershipToken) && !c.RawJson.Contains("mastership_token", StringComparison.Ordinal) && !c.RawJson.Contains(tok, StringComparison.Ordinal), $"Token leaked on {c.Type}");

        // Direct BuildRequestJson also strips mastership_token on all 9 commands even when caller supplies one.
        var fullId = new IpcRequestIdentity("k1", "HMI_KUKA", SampleTok);
        foreach (var (cmd, pl) in new (string, JsonObject?)[] { ("HELLO", null), ("PING", null), ("ACQUIRE_CONTROL_MASTERSHIP", null), ("JOG_STOP", null), ("STOP_JOB", null), ("STOP_HOMING", null), ("WELD_ARC_STOP", null), ("DISARM_VLA_STREAM", null), ("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = false }) })
        {
            string raw = IpcCodec.BuildRequestJson(cmd, "c1", 10, pl, IpcCodec.SchemaV12, fullId);
            Check(!raw.Contains("mastership_token", StringComparison.Ordinal) && !raw.Contains(SampleTok, StringComparison.Ordinal), $"BuildRequestJson leaked token on {cmd}");
        }

        // 3. Plain legacy IHmiIpcTransport: unconfigured works, identity fails closed with NotSupportedException, EMERGENCY_STOP NEVER blocked.
        using var plain = new PlainLegacyTransport();
        using var cliPlain = new ZmtpIpcV11Client(plain);
        Check(cliPlain.Connect("p://r", "p://p", 1000, IpcCodec.SchemaV11).NegotiatedVersion == "ipc/1.1");
        Check(cliPlain.SendRaw("PING") is { Type: "PONG", IsOk: true });
        cliPlain.ConfigureClientIdentity("k1", ControlAuthorityClientKind.HmiKuka);
        bool notSup = false;
        try { _ = cliPlain.SendRaw("PING"); } catch (NotSupportedException) { notSup = true; }
        Check(notSup, "Plain IHmiIpcTransport must fail closed with NotSupportedException when identity is configured");
        Check(cliPlain.SendJogStop(), "EMERGENCY_STOP JOG_STOP must NEVER be blocked on plain IHmiIpcTransport");
    }

    private static void TestMockServerLifecycleCompatStrictTakeoverExpiryStudioAndRaces()
    {
        // 1. TCP ZmtpMockServer multi-client: Compat -> Acquire -> Block B -> Studio Allowlist -> Admin Takeover -> Expiry + PUB evt-auth-*.
        long mockNowMs = 10_000;
        using var srv = new ZmtpMockServer(new MockServerOptions(RequireMastership: false, DefaultMastershipTtlMs: 1000u));
        srv.State.SetAuthorityClockForTest(() => Interlocked.Read(ref mockNowMs));
        srv.Start();

        using var cliA = new ZmtpIpcV11Client(staleTimeoutMs: 500);
        using var cliB = new ZmtpIpcV11Client(staleTimeoutMs: 500);
        using var cliStudio = new ZmtpIpcV11Client(staleTimeoutMs: 500);
        cliA.ConfigureClientIdentity("kuka_a", ControlAuthorityClientKind.HmiKuka);
        cliB.ConfigureClientIdentity("cobot_b", ControlAuthorityClientKind.HmiCobot);
        cliStudio.ConfigureClientIdentity("studio_1", ControlAuthorityClientKind.StudioReadOnly);

        Check(cliA.Connect(srv.RepEndpoint, srv.PubEndpoint, 2000, IpcCodec.SchemaV12).Capabilities!.ControlAuthority is { MastershipLeaseSupported: true, MastershipStrictMode: false, MastershipActive: false, StudioAllowlistServerEnforced: true });
        Check(cliB.Connect(srv.RepEndpoint, srv.PubEndpoint, 2000, IpcCodec.SchemaV12).Capabilities is not null);
        Check(cliStudio.Connect(srv.RepEndpoint, srv.PubEndpoint, 2000, IpcCodec.SchemaV12).Capabilities is not null);

        // Compat mode with no lease: B can mutate; Studio blocked on mutator & allowed on read-only + idle staging.
        Check(cliB.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.7 }) is { Type: "SPEED_OVERRIDE_ACK", IsOk: true });
        Check(cliStudio.SendRaw("GET_STAGED_WELD_JOB") is { Type: "STAGED_WELD_JOB", IsOk: true });
        Check(cliStudio.SendRaw("SET_WELD_RECIPE", new JsonObject { ["recipe_id"] = "mig_st_1" }) is { Type: "WELD_RECIPE_SET", IsOk: true });
        Check(cliStudio.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_command_not_allowed" });
        Check(cliStudio.AcquireControlMastership() is null, "Studio cannot acquire mastership");

        // Acquire by A: switches role to EXPERT, blocks B, blocks Studio SELECT_ROBOT_MODEL, allows Studio SET_WELD_RECIPE idle & Studio JOG_STOP!
        var acqA = cliA.AcquireControlMastership(leaseTtlMs: 1000);
        Check(acqA is { LeaseEpoch: 1UL, ClientId: "kuka_a", ClientKind: ControlAuthorityClientKind.HmiKuka, ForceTakeover: false });
        Check(cliA.SwitchUserRole(HmiUserRoleWire.Expert, "kuka_expert") == HmiUserRoleWire.Expert);
        Check(cliB.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.4 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "mastership_required" });
        Check(cliStudio.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_select_model_blocked_under_mastership" });
        Check(cliStudio.SendRaw("SET_WELD_RECIPE", new JsonObject { ["recipe_id"] = "mig_st_2" }) is { Type: "WELD_RECIPE_SET", IsOk: true });
        Check(cliStudio.SendJogStop(), "Studio JOG_STOP must succeed unconditionally");

        // B non-force acquire rejected; B bad passcode rejected; B valid ADMIN force_takeover succeeds -> resets role to OPERATOR & cuts motion!
        Check(cliB.AcquireControlMastership(leaseTtlMs: 1000) is null && cliB.LastAuthorityErrorDetail == "mastership_already_held");
        Check(cliB.AcquireControlMastership(leaseTtlMs: 1000, force: true, adminPasscode: "wrong") is null && cliB.LastAuthorityErrorDetail == "invalid_admin_passcode");
        var acqB = cliB.AcquireControlMastership(leaseTtlMs: 1000, force: true, adminPasscode: "kuka_admin");
        Check(acqB is { LeaseEpoch: 2UL, ClientId: "cobot_b", ClientKind: ControlAuthorityClientKind.HmiCobot, ForceTakeover: true, PreviousClientId: "kuka_a" });
        var stAfterTakeover = cliB.GetControlAuthorityState();
        Check(stAfterTakeover is { TakeoverCount: 1UL, LastTransitionReason: "force_takeover", Authority: { CurrentUserRole: HmiUserRoleWire.Operator, MastershipClientId: "cobot_b", MastershipEpoch: 2UL } });

        // A's next mutator fails with invalid_mastership_token AND automatically clears A's stale ActiveMastershipLease!
        Check(cliA.HasActiveMastershipLease);
        Check(cliA.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.8 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "invalid_mastership_token" });
        Check(!cliA.HasActiveMastershipLease, "Rejected token must auto-clear stale client lease");

        // Advance deterministic clock past B's TTL -> expiry cuts motion, resets role, emits evt-auth-exp-*!
        Check(cliB.SwitchUserRole(HmiUserRoleWire.Expert, "kuka_expert") == HmiUserRoleWire.Expert);
        Interlocked.Add(ref mockNowMs, 1200);
        Check(srv.State.CheckMastershipExpiry(out var expEvt) && ControlAuthorityCodec.IsControlAuthorityEventEnvelope(expEvt));
        var stExp = cliB.GetControlAuthorityState();
        Check(stExp is { ExpiryCount: 1UL, LastTransitionReason: "expired", RemainingTtlMs: 0UL, Authority: { MastershipActive: false, CurrentUserRole: HmiUserRoleWire.Operator, MastershipEpoch: 3UL } });
        Check(!cliB.HasActiveMastershipLease, "GetControlAuthorityState reconciliation must clear expired local lease");

        // Malformed top-level identity metadata rejected on normal commands, immune on 6 EMERGENCY_STOP.
        var badTopEnv = new IpcEnvelopeDto("ipc/1.2", "GET_STATUS", "c1", 10, new JsonObject()) { IdentityMetadataInvalid = true };
        Check(srv.State.HandleRequest(badTopEnv, out _) is { Type: "ERROR", ErrorCode: "INVALID_ENVELOPE" });
        var badTopEstop = new IpcEnvelopeDto("ipc/1.2", "JOG_STOP", "c2", 11, new JsonObject()) { IdentityMetadataInvalid = true };
        Check(srv.State.HandleRequest(badTopEstop, out _) is { Type: "JOG_STOP_ACK", IsOk: true });

        // Round-1 MAJOR-1 regressions: JOG_KEEPALIVE non-bool deadman_held rejected fail-closed & FAULT_LATCHED NEVER cleared to IDLE!
        Check(cliA.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = "false" }) is { Type: "ERROR", ErrorCode: "INVALID_PAYLOAD", ErrorDetail: "invalid_deadman_held" });
        Check(cliA.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = 0 }) is { Type: "ERROR", ErrorCode: "INVALID_PAYLOAD", ErrorDetail: "invalid_deadman_held" });
        Check(cliA.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = null }) is { Type: "ERROR", ErrorCode: "INVALID_PAYLOAD", ErrorDetail: "invalid_deadman_held" });
        srv.Faults.Inject(MockFaultScenario.EstopActive);
        Check(cliA.SendRaw("JOG_KEEPALIVE", new JsonObject { ["deadman_held"] = false }) is { Type: "ERROR", ErrorCode: "FAULT_LATCHED" });
        Check(IpcCodec.TryReadStatus(cliA.SendRaw("GET_STATUS").Payload) is { RunnerState: "FAULT_LATCHED" }, "JOG_KEEPALIVE{deadman_held:false} must NOT clear FAULT_LATCHED");
        Check(cliStudio.SendRaw("SET_WELD_RECIPE", new JsonObject { ["recipe_id"] = "mig_fault" }) is { Type: "ERROR", ErrorCode: "FAULT_LATCHED", ErrorDetail: "studio_staging_requires_cell_idle" });
        srv.Faults.Clear();

        // Round-1 MINOR-3/4 regressions: server-side Studio ACQUIRE/RENEW/RELEASE, DIAGNOSTIC_READONLY, studio- spoofing, payload conflicts & BUSY staging.
        Check(cliStudio.SendRaw("ACQUIRE_CONTROL_MASTERSHIP") is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_cannot_acquire_mastership" });
        Check(cliStudio.SendRaw("RENEW_CONTROL_MASTERSHIP") is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_cannot_renew_mastership" });
        Check(cliStudio.SendRaw("RELEASE_CONTROL_MASTERSHIP") is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_cannot_release_mastership" });
        Check(srv.State.HandleRequest(new("ipc/1.2", "GET_STATUS", "d-1", 20, new JsonObject()) { ClientKind = "DIAGNOSTIC_READONLY" }, out _) is { Type: "STATUS", IsOk: true });
        Check(srv.State.HandleRequest(new("ipc/1.2", "GET_IO_STATE", "d-2", 21, new JsonObject()) { ClientKind = "DIAGNOSTIC_READONLY" }, out _) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "diagnostic_readonly_denied" });
        Check(srv.State.HandleRequest(new("ipc/1.2", "GET_STATUS", "STUDIO-spoof-1", 22, new JsonObject()) { ClientKind = "HMI_KUKA" }, out _) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_correlation_kind_mismatch" });
        Check(srv.State.HandleRequest(new("ipc/1.2", "SET_SPEED_OVERRIDE", "studio-anon-1", 23, new JsonObject { ["override_pct"] = 0.5 }), out _) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_command_not_allowed" });
        Check(srv.State.HandleRequest(new("ipc/1.2", "GET_STATUS", "c-cf1", 24, new JsonObject { ["client_id"] = "b" }) { ClientId = "a" }, out _) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "conflicting_client_id" });
        Check(srv.State.HandleRequest(new("ipc/1.2", "GET_STATUS", "c-cf2", 25, new JsonObject { ["client_kind"] = "HMI_COBOT" }) { ClientKind = "HMI_KUKA" }, out _) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "conflicting_client_kind" });
        Check(srv.State.HandleRequest(new("ipc/1.2", "GET_STATUS", "c-cf3", 26, new JsonObject { ["mastership_token"] = "tok2" }) { MastershipToken = "tok1" }, out _) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "conflicting_mastership_token" });
        Check(cliA.SendRaw("JOG_JOINT", new JsonObject { ["joint_idx"] = 0, ["delta_rad"] = 0.01 }) is { Type: "JOG_JOINT_ACK", IsOk: true });
        Check(cliStudio.SendRaw("SET_WELD_RECIPE", new JsonObject { ["recipe_id"] = "mig_busy" }) is { Type: "ERROR", ErrorCode: "BUSY", ErrorDetail: "studio_staging_requires_cell_idle" });
        Check(cliStudio.SendRaw("IMPORT_WELD_JOB", new JsonObject()) is { Type: "ERROR", ErrorCode: "BUSY", ErrorDetail: "studio_staging_requires_cell_idle" });
        Check(cliA.SendJogStop());

        // Round-1 MAJOR-3 & MINOR-3 regressions: proactive TCP PUB evt-auth-exp-* under EnablePubHeartbeat=true AND InMemoryMockTransport.TryPollEvent!
        using (var srvHb = new ZmtpMockServer(new MockServerOptions(EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 15, DefaultMastershipTtlMs: 250u)))
        {
            srvHb.Start();
            using var cHb = new ZmtpIpcV11Client(staleTimeoutMs: 500);
            cHb.ConfigureClientIdentity("kuka_hb", ControlAuthorityClientKind.HmiKuka);
            Check(cHb.Connect(srvHb.RepEndpoint, srvHb.PubEndpoint, 2000, IpcCodec.SchemaV12).Capabilities is not null);
            Check(cHb.AcquireControlMastership(leaseTtlMs: 250) is not null);
            bool sawAutoExp = false;
            var swHb = Stopwatch.StartNew();
            while (swHb.ElapsedMilliseconds < 2000 && !sawAutoExp)
                if (cHb.TryPollPubEvent(out var ev, 20) && ControlAuthorityCodec.IsControlAuthorityEventEnvelope(ev) && ev!.CorrelationId.StartsWith("evt-auth-exp-", StringComparison.Ordinal))
                    sawAutoExp = true;
            Check(sawAutoExp, "ZmtpMockServer with EnablePubHeartbeat=true must broadcast evt-auth-exp-* without manual CheckMastershipExpiry");
        }
        using (var trInMemExp = new InMemoryMockTransport())
        {
            long inMemNow = 5000; trInMemExp.State.SetAuthorityClockForTest(() => Interlocked.Read(ref inMemNow));
            using var cMem = new ZmtpIpcV11Client(trInMemExp);
            cMem.ConfigureClientIdentity("cobot_mem", ControlAuthorityClientKind.HmiCobot);
            Check(cMem.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12).Capabilities is not null);
            Check(cMem.AcquireControlMastership(leaseTtlMs: 300) is not null);
            while (cMem.TryPollPubEvent(out _, 0)) { } // drain evt-auth-acq-*
            Interlocked.Add(ref inMemNow, 400);
            Check(cMem.TryPollPubEvent(out var memExpEv, 0) && ControlAuthorityCodec.IsControlAuthorityEventEnvelope(memExpEv) && memExpEv!.CorrelationId.StartsWith("evt-auth-exp-", StringComparison.Ordinal),
                "InMemoryMockTransport.TryPollEvent must surface evt-auth-exp-* automatically on expiry");
        }

        // 2. Strict mode InMemoryMockTransport: mutator denied until acquire, allowed after acquire, denied after release.
        using var trStrict = new InMemoryMockTransport(new MockServerOptions(RequireMastership: true, DefaultMastershipTtlMs: 800u));
        using var cliStrict = new ZmtpIpcV11Client(trStrict);
        cliStrict.ConfigureClientIdentity("cobot_strict", ControlAuthorityClientKind.HmiCobot);
        Check(cliStrict.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12).Capabilities!.ControlAuthority is { MastershipStrictMode: true, ExclusiveMastershipEnforced: true, RoleModel: "LEASE_SCOPED_ROLE" });
        Check(cliStrict.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "mastership_required" });
        Check(cliStrict.AcquireControlMastership(leaseTtlMs: 800) is { LeaseTtlMs: 800u });
        Check(cliStrict.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }) is { Type: "SPEED_OVERRIDE_ACK", IsOk: true });
        Check(cliStrict.ReleaseControlMastership() is { Released: true, MotionCut: true, RoleResetTo: HmiUserRoleWire.Operator });
        Check(!cliStrict.HasActiveMastershipLease);
        Check(cliStrict.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.6 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "mastership_required" });

        // 3. Reconnect-race + Round-1 MAJOR-2 regressions: mid-flight Disconnect, ConfigureClientIdentity, concurrent higher epoch, and epoch-rollback/kind-mismatch reconciliation.
        ZmtpIpcV11Client? rCli = null; string raceMode = "reconnect";
        using var tRace = new RaceCallbackTransport((sv, type, _, _) =>
        {
            if (type == "HELLO") return new(sv, "HELLO_ACK", "c", 10, new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.2", ["server_max_version"] = "ipc/1.2", ["client_version"] = sv, ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.2"), ["capabilities"] = MakeCapabilitiesWithAuth(MakeU1Authority()) });
            if (type == "ACQUIRE_CONTROL_MASTERSHIP")
            {
                if (raceMode == "reconnect") { raceMode = "none"; rCli!.Connect("inmem://r2", "inmem://p2", 1000, IpcCodec.SchemaV12); }
                else if (raceMode == "reconfig") { raceMode = "none"; rCli!.ConfigureClientIdentity("studio_new", ControlAuthorityClientKind.StudioReadOnly); }
                else if (raceMode == "older_epoch") { raceMode = "inner_epoch2"; Check(rCli!.AcquireControlMastership(leaseTtlMs: 2000) is { LeaseEpoch: 2UL }); return new(sv, "CONTROL_MASTERSHIP_ACQUIRED", "c", 11, new JsonObject { ["ok"] = true, ["lease_token"] = SampleTok, ["lease_epoch"] = 1UL, ["client_id"] = "kuka_race", ["client_kind"] = "HMI_KUKA", ["lease_ttl_ms"] = 2000u, ["remaining_ttl_ms"] = 2000UL, ["force_takeover"] = false, ["previous_client_id"] = "" }); }
                else if (raceMode == "inner_epoch2") { raceMode = "none"; return new(sv, "CONTROL_MASTERSHIP_ACQUIRED", "c", 11, new JsonObject { ["ok"] = true, ["lease_token"] = "fedcba9876543210fedcba9876543210", ["lease_epoch"] = 2UL, ["client_id"] = "kuka_race", ["client_kind"] = "HMI_KUKA", ["lease_ttl_ms"] = 2000u, ["remaining_ttl_ms"] = 2000UL, ["force_takeover"] = false, ["previous_client_id"] = "" }); }
                else if (raceMode == "stale_err") { raceMode = "none"; rCli!.Connect("inmem://r3", "inmem://p3", 1000, IpcCodec.SchemaV12); return new(sv, "ERROR", "c", 11, new JsonObject { ["ok"] = false, ["error_code"] = "CONTROL_AUTHORITY_DENIED", ["detail"] = "mastership_already_held" }); }
                return new(sv, "CONTROL_MASTERSHIP_ACQUIRED", "c", 11, new JsonObject { ["ok"] = true, ["lease_token"] = SampleTok, ["lease_epoch"] = 5UL, ["client_id"] = "kuka_race", ["client_kind"] = "HMI_KUKA", ["lease_ttl_ms"] = 2000u, ["remaining_ttl_ms"] = 2000UL, ["force_takeover"] = false, ["previous_client_id"] = "" });
            }
            if (type == "GET_CONTROL_AUTHORITY_STATE")
            {
                var st = MakeU1Authority(active: true, cid: "kuka_race", kind: raceMode == "kind_mismatch" ? "HMI_COBOT" : "HMI_KUKA", ttl: 2000u, epoch: raceMode == "epoch_rollback" ? 1UL : 5UL);
                st["ok"] = true; st["policy_mode"] = "COMPAT_LEASE_ACTIVATED"; st["mastership_remaining_ttl_ms"] = 1800UL;
                st["expiry_count"] = 0UL; st["takeover_count"] = 0UL; st["last_transition_reason"] = "acquired";
                return new(sv, "CONTROL_AUTHORITY_STATE", "c", 12, st);
            }
            return new(sv, "ERROR", "c", 12, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" });
        });
        rCli = new ZmtpIpcV11Client(tRace);
        using (rCli)
        {
            rCli.ConfigureClientIdentity("kuka_race", ControlAuthorityClientKind.HmiKuka);
            Check(rCli.Connect("inmem://r1", "inmem://p1", 1000, IpcCodec.SchemaV12).Capabilities is not null);
            Check(rCli.AcquireControlMastership(leaseTtlMs: 2000) is null && !rCli.HasActiveMastershipLease, "In-flight acquire from session 1 must NOT leak into session 2");

            raceMode = "reconfig";
            Check(rCli.AcquireControlMastership(leaseTtlMs: 2000) is null && !rCli.HasActiveMastershipLease && rCli.ClientKind == ControlAuthorityClientKind.StudioReadOnly, "ConfigureClientIdentity mid-flight must prevent stale lease commit");

            rCli.ConfigureClientIdentity("kuka_race", ControlAuthorityClientKind.HmiKuka);
            raceMode = "older_epoch";
            Check(rCli.AcquireControlMastership(leaseTtlMs: 2000) is null && rCli.ActiveMastershipLease is { LeaseEpoch: 2UL }, "Older epoch=1 acquire must NOT overwrite newer epoch=2");

            raceMode = "stale_err";
            Check(rCli.AcquireControlMastership(leaseTtlMs: 2000) is null && rCli.LastAuthorityErrorCode == "", "Late error from old session must NOT overwrite new session error state");

            raceMode = "none";
            Check(rCli.AcquireControlMastership(leaseTtlMs: 2000) is { LeaseEpoch: 5UL } && rCli.HasActiveMastershipLease);
            raceMode = "epoch_rollback";
            Check(rCli.GetControlAuthorityState() is not null && !rCli.HasActiveMastershipLease, "Server epoch rollback (< cur.LeaseEpoch) must clear local lease fail-closed");

            raceMode = "none";
            Check(rCli.AcquireControlMastership(leaseTtlMs: 2000) is { LeaseEpoch: 5UL } && rCli.HasActiveMastershipLease);
            raceMode = "kind_mismatch";
            Check(rCli.GetControlAuthorityState() is not null && !rCli.HasActiveMastershipLease, "Server client_kind mismatch must clear local lease fail-closed");
        }
    }

    private static void TestLiveCppDaemonMastershipCompatAndStrictIfConfigured()
    {
        string? daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        if (string.IsNullOrWhiteSpace(daemonExe) || !File.Exists(daemonExe) || string.IsNullOrWhiteSpace(pkgDir) || !Directory.Exists(pkgDir))
            return;

        RunLiveDaemonScenario(daemonExe, pkgDir, strictMode: false);
        RunLiveDaemonScenario(daemonExe, pkgDir, strictMode: true);
        Console.WriteLine("[SDK-016-CONTROL-AUTH] Live C++ daemon compat + --require-mastership strict parity PASSED");
    }

    private static void RunLiveDaemonScenario(string daemonExe, string pkgDir, bool strictMode)
    {
        string tag = strictMode ? "strict" : "compat";
        string root = Path.Combine(Path.GetTempPath(), $"sdk016_{tag}_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobs = Path.Combine(root, "jobs"), tools = Path.Combine(root, "tools"), data = Path.Combine(root, "data");
        string ready = Path.Combine(root, "ready.json"), stop = Path.Combine(root, "daemon.stop");
        Directory.CreateDirectory(jobs); Directory.CreateDirectory(tools); Directory.CreateDirectory(data);
        string initModel = File.Exists(Path.Combine(pkgDir, "kuka_kr10r1420.yaml")) ? "kuka_kr10r1420" : "robot_package_e2_valid";

        var psi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true };
        var args = new List<string>
        {
            "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", pkgDir, "--initial-model", initModel,
            "--jobs-dir", jobs, "--tools-dir", tools, "--data-root", data, "--ready-file", ready, "--stop-file", stop,
            "--cycle-sleep-us", "250", "--pub-heartbeat-cycles", "5", "--pub-joint-cycles", "5", "--max-runtime-ms", "60000"
        };
        if (strictMode) { args.Add("--require-mastership"); args.Add("--mastership-ttl-ms"); args.Add("450"); }
        foreach (string a in args) psi.ArgumentList.Add(a);

        using var proc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start C++ daemon");
        try
        {
            var sw = Stopwatch.StartNew();
            while (!File.Exists(ready) && sw.ElapsedMilliseconds < 8000) Thread.Sleep(25);
            Check(File.Exists(ready), $"C++ daemon ({tag}) ready.json created");
            var rj = JsonNode.Parse(File.ReadAllText(ready, Encoding.UTF8))!.AsObject();
            string repEp = rj["rep_endpoint"]!.GetValue<string>(), pubEp = rj["pub_endpoint"]!.GetValue<string>();

            if (!strictMode)
            {
                using var kuka = new ZmtpIpcV11Client(staleTimeoutMs: 1000);
                using var cobot = new ZmtpIpcV11Client(staleTimeoutMs: 1000);
                using var studio = new ZmtpIpcV11Client(staleTimeoutMs: 1000);
                kuka.ConfigureClientIdentity("kuka_live_1", ControlAuthorityClientKind.HmiKuka);
                cobot.ConfigureClientIdentity("cobot_live_1", ControlAuthorityClientKind.HmiCobot);
                studio.ConfigureClientIdentity("studio_live_1", ControlAuthorityClientKind.StudioReadOnly);

                var hk = kuka.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV12);
                Check(hk.Capabilities!.ControlAuthority is { StudioAllowlistServerEnforced: true, MastershipLeaseSupported: true, MastershipStrictMode: false, MastershipActive: false } && !kuka.HasActiveMastershipLease);
                Check(cobot.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV12).Capabilities is not null);
                Check(studio.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV12).Capabilities is not null);

                var st0 = kuka.GetControlAuthorityState();
                Check(st0 is { PolicyMode: ControlAuthorityPolicyMode.CompatLeaseActivated, RemainingTtlMs: 0UL, Authority.MastershipActive: false });

                var acqK = kuka.AcquireControlMastership(leaseTtlMs: 2500);
                Check(acqK is { LeaseEpoch: 1UL, ClientId: "kuka_live_1", ClientKind: ControlAuthorityClientKind.HmiKuka, ForceTakeover: false } && kuka.HasActiveMastershipLease);
                Check(kuka.GetControllerCapabilities()!.Capabilities.ControlAuthority is { RoleModel: "LEASE_SCOPED_ROLE", MastershipActive: true, MastershipClientId: "kuka_live_1", MastershipClientKind: "HMI_KUKA", MastershipEpoch: 1UL });
                Check(kuka.SwitchUserRole(HmiUserRoleWire.Expert, "kuka_expert") == HmiUserRoleWire.Expert);
                Check(kuka.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.65 }) is { Type: "SPEED_OVERRIDE_ACK", IsOk: true });
                Check(cobot.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED" });
                Check(studio.SendRaw("GET_STAGED_WELD_JOB") is { Type: "STAGED_WELD_JOB", IsOk: true });
                Check(studio.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = initModel }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_select_model_blocked_under_mastership" });
                Check(studio.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "studio_command_not_allowed" });
                Check(studio.SendJogStop(), "Live Studio JOG_STOP must succeed unconditionally");
                Check(kuka.RenewControlMastership(2500) is { LeaseEpoch: 1UL, LeaseTtlMs: 2500u });

                var acqC = cobot.AcquireControlMastership(leaseTtlMs: 2500, force: true, adminPasscode: "kuka_admin");
                Check(acqC is { LeaseEpoch: 2UL, ClientId: "cobot_live_1", ClientKind: ControlAuthorityClientKind.HmiCobot, ForceTakeover: true, PreviousClientId: "kuka_live_1" });
                Check(cobot.GetControlAuthorityState() is { TakeoverCount: 1UL, Authority: { CurrentUserRole: HmiUserRoleWire.Operator, MastershipClientId: "cobot_live_1" } });
                Check(kuka.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.7 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "invalid_mastership_token" });
                Check(!kuka.HasActiveMastershipLease, "Live KUKA lease must auto-clear after takeover rejection");
                Check(cobot.ReleaseControlMastership() is { Released: true, MotionCut: true, RoleResetTo: HmiUserRoleWire.Operator } && !cobot.HasActiveMastershipLease);
            }
            else
            {
                using var cobot = new ZmtpIpcV11Client(staleTimeoutMs: 1000);
                cobot.ConfigureClientIdentity("cobot_strict_1", ControlAuthorityClientKind.HmiCobot);
                var hc = cobot.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV12);
                Check(hc.Capabilities!.ControlAuthority is { MastershipStrictMode: true, ExclusiveMastershipEnforced: true, RoleModel: "LEASE_SCOPED_ROLE", MastershipActive: false } && !cobot.HasActiveMastershipLease);
                Check(cobot.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.5 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "mastership_required" });
                Check(cobot.SendJogStop(), "Strict-mode JOG_STOP must succeed without mastership");

                var acq = cobot.AcquireControlMastership(leaseTtlMs: 450);
                Check(acq is { LeaseTtlMs: 450u, LeaseEpoch: 1UL } && cobot.HasActiveMastershipLease);
                Check(cobot.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.55 }) is { Type: "SPEED_OVERRIDE_ACK", IsOk: true });

                // Wait for server-side TTL expiry + observe PUB evt-auth-exp-* + reconcile local lease to null.
                bool sawExpPub = false;
                var swExp = Stopwatch.StartNew();
                while (swExp.ElapsedMilliseconds < 2500 && !sawExpPub)
                {
                    if (cobot.TryPollPubEvent(out var ev, 30) && ev is not null && ev.Type == "STATUS" && ev.CorrelationId.StartsWith("evt-auth-exp-", StringComparison.Ordinal))
                        sawExpPub = true;
                }
                Check(sawExpPub, "Strict-mode live C++ daemon must broadcast evt-auth-exp-* PUB STATUS on lease expiry");
                var stExp = cobot.GetControlAuthorityState();
                Check(stExp is { PolicyMode: ControlAuthorityPolicyMode.StrictMastershipRequired, ExpiryCount: >= 1UL, LastTransitionReason: "expired", Authority: { MastershipActive: false, MastershipStrictMode: true } });
                Check(!cobot.HasActiveMastershipLease, "Strict-mode lease must clear after expiry reconciliation");
                Check(cobot.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = 0.6 }) is { Type: "ERROR", ErrorCode: "CONTROL_AUTHORITY_DENIED", ErrorDetail: "mastership_required" });
            }
        }
        finally
        {
            try { File.WriteAllText(stop, "stop", Encoding.ASCII); if (!proc.WaitForExit(5000)) { proc.Kill(true); proc.WaitForExit(2000); } } catch { }
            try { if (Directory.Exists(root)) Directory.Delete(root, recursive: true); } catch { }
        }
    }
}
