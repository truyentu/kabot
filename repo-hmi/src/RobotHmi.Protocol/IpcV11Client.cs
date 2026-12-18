using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed class TelemetryEpochSeqGuard
{
    private readonly object _sync = new();
    private ulong _sessionEpoch = 1UL, _monotonicSeq, _lastFeedbackSeq, _lastWireEpoch, _lastWireSeq;
    private long _lastTsMs = -1;
    private bool _hasFeedbackSeq, _hasWireEpoch, _hasWireSeq;

    public ulong CurrentSessionEpoch { get { lock (_sync) return _sessionEpoch; } }
    public ulong CurrentMonotonicSeq { get { lock (_sync) return _monotonicSeq; } }

    public ulong ResetForNewSession()
    {
        lock (_sync)
        {
            _sessionEpoch++;
            _monotonicSeq = 0; _lastTsMs = -1; _lastFeedbackSeq = 0; _hasFeedbackSeq = false;
            _lastWireEpoch = 0; _lastWireSeq = 0; _hasWireEpoch = false; _hasWireSeq = false;
            return _sessionEpoch;
        }
    }

    public bool TryAccept(long tsMs, ulong? feedbackSeq, JsonObject? wirePayload,
        out ulong sessionEpoch, out ulong monotonicSeq, out string rejectReason)
    {
        lock (_sync)
        {
            sessionEpoch = _sessionEpoch; monotonicSeq = _monotonicSeq; rejectReason = "";
            if (tsMs < 0) { rejectReason = "NEGATIVE_TS_MS"; return false; }
            if (_lastTsMs >= 0 && tsMs < _lastTsMs) { rejectReason = "TS_MS_ROLLBACK"; return false; }
            if (feedbackSeq is { } fb && _hasFeedbackSeq && fb < _lastFeedbackSeq) { rejectReason = "FEEDBACK_SEQ_ROLLBACK"; return false; }

            bool hasWE = false, hasWS = false; ulong we = 0, ws = 0;
            if (wirePayload is not null)
            {
                if (wirePayload.ContainsKey("epoch"))
                {
                    if (!IpcCodec.TryUlong(wirePayload["epoch"], out we)) { rejectReason = "MALFORMED_WIRE_EPOCH"; return false; }
                    if (_hasWireEpoch && we < _lastWireEpoch) { rejectReason = "WIRE_EPOCH_ROLLBACK"; return false; }
                    hasWE = true;
                }
                if (wirePayload.ContainsKey("seq"))
                {
                    if (!IpcCodec.TryUlong(wirePayload["seq"], out ws)) { rejectReason = "MALFORMED_WIRE_SEQ"; return false; }
                    bool sameEpoch = !hasWE || (_hasWireEpoch && we == _lastWireEpoch);
                    if (sameEpoch && _hasWireSeq && ws <= _lastWireSeq) { rejectReason = "WIRE_SEQ_NON_MONOTONIC"; return false; }
                    hasWS = true;
                }
            }

            _lastTsMs = tsMs;
            if (feedbackSeq is { } fbOk) { _lastFeedbackSeq = fbOk; _hasFeedbackSeq = true; }
            if (hasWE) { if (_hasWireEpoch && we > _lastWireEpoch) _hasWireSeq = false; _lastWireEpoch = we; _hasWireEpoch = true; }
            if (hasWS) { _lastWireSeq = ws; _hasWireSeq = true; }
            monotonicSeq = ++_monotonicSeq;
            return true;
        }
    }
}

public interface ISchemaNegotiableIpcTransport : IHmiIpcTransport { string SchemaVersion { get; set; } }

public sealed partial class ZmtpIpcV11Client : IDisposable
{
    private readonly IHmiIpcTransport? _injected;
    private readonly ZmtpReqClient? _req;
    private readonly ZmtpSubClient? _sub;
    private readonly Func<long> _nowMs;
    private readonly ConnectionFreshnessTracker _freshness;
    private readonly TelemetryEpochSeqGuard _guard = new();
    private readonly long _staleTimeoutMs;
    private long _cidSeq, _sessionGen;
    private volatile string _negotiatedVersion = IpcCodec.SchemaV10;
    private volatile int _defaultRequestTimeoutMs = 1500;

    public ZmtpIpcV11Client(long staleTimeoutMs = 500, Func<long>? nowMs = null)
    {
        var clk = new MonotonicClock();
        _nowMs = nowMs ?? clk.NextMillis; _staleTimeoutMs = staleTimeoutMs;
        _freshness = new ConnectionFreshnessTracker(staleTimeoutMs);
        _req = new ZmtpReqClient(clk); _sub = new ZmtpSubClient();
    }

    public ZmtpIpcV11Client(IHmiIpcTransport transport, long staleTimeoutMs = 500, Func<long>? nowMs = null)
    {
        _injected = transport ?? throw new ArgumentNullException(nameof(transport));
        var clk = new MonotonicClock();
        _nowMs = nowMs ?? clk.NextMillis; _staleTimeoutMs = staleTimeoutMs;
        _freshness = new ConnectionFreshnessTracker(staleTimeoutMs);
    }

    public bool IsConnected => _injected is not null ? _injected.IsConnected : (_req!.IsConnected && _sub!.IsConnected);
    public string NegotiatedSchemaVersion => _negotiatedVersion;
    public ConnectionFreshnessState Freshness => IsConnected ? _freshness.Evaluate(_nowMs()) : ConnectionFreshnessState.Disconnected;
    public TelemetryEpochSeqGuard Guard => _guard;
    public int DefaultRequestTimeoutMs
    {
        get => _defaultRequestTimeoutMs;
        set => _defaultRequestTimeoutMs = value > 0 ? value : throw new ArgumentOutOfRangeException(nameof(value));
    }

    public HelloNegotiationDto Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000, string preferredVersion = IpcCodec.SchemaV11)
    {
        if (!IpcCodec.IsClientSupportedSchema(preferredVersion))
            throw new ArgumentException("Unsupported IPC schema version.", nameof(preferredVersion));
        long connectGen = DisconnectAndAdvanceGen();
        try
        {
            HelloNegotiationDto hello;
            var helloId = BuildConnectHelloIdentity();
            if (_injected is not null)
            {
                _injected.Connect(repEndpoint, pubEndpoint, timeoutMs);
                if (_injected is ISchemaNegotiableIpcTransport neg) neg.SchemaVersion = preferredVersion;
                IpcEnvelopeDto env;
                if (_injected is IIdentityAwareIpcTransport idTr) env = idTr.SendRequest("HELLO", NextCid("hello"), null, helloId, timeoutMs);
                else if (helloId is { IsEmpty: false }) throw new NotSupportedException("Injected transport must implement IIdentityAwareIpcTransport to transmit client identity.");
                else env = _injected.SendRequest("HELLO", NextCid("hello"), null, timeoutMs);
                if (env is { Type: "HELLO_ACK", IsOk: true } && IpcCodec.TryReadHelloAck(env.Payload) is { } ack && IpcCodec.ValidateHelloAck(preferredVersion, ack))
                    hello = ack;
                else if (env is { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" })
                    hello = new HelloNegotiationDto(IpcCodec.SchemaV10, IpcCodec.SchemaV10, preferredVersion, [IpcCodec.SchemaV10]);
                else throw new InvalidDataException($"HELLO negotiation failed ({env.Type}: {env.ErrorCode}).");
                if (_injected is ISchemaNegotiableIpcTransport neg2) neg2.SchemaVersion = hello.NegotiatedVersion;
            }
            else
            {
                _sub!.Connect(pubEndpoint, timeoutMs); _req!.Connect(repEndpoint, timeoutMs);
                hello = _req.NegotiateHello(preferredVersion, NextCid("hello"), helloId, timeoutMs);
            }
            CommitConnectCapabilities(connectGen, hello);
            _guard.ResetForNewSession(); _freshness.MarkConnected(_nowMs());
            return hello;
        }
        catch { DisconnectIfSession(connectGen); throw; }
    }

    public void Disconnect() => _ = DisconnectAndAdvanceGen();
    private long DisconnectAndAdvanceGen()
    {
        long gen;
        lock (_capSync) { gen = ++_sessionGen; _lastCapabilities = null; ClearAuthoritySessionStateLocked(); }
        DisconnectCore();
        return gen;
    }
    private void DisconnectIfSession(long gen)
    {
        bool mine = false;
        lock (_capSync) { if (_sessionGen == gen) { _sessionGen = gen + 1; _lastCapabilities = null; ClearAuthoritySessionStateLocked(); mine = true; } }
        if (mine) DisconnectCore();
    }
    private void DisconnectCore()
    {
        _freshness.MarkDisconnected();
        try { _injected?.Disconnect(); } catch { } try { _req?.Disconnect(); } catch { } try { _sub?.Disconnect(); } catch { }
    }

    public IpcEnvelopeDto SendRaw(string type, JsonObject? payload = null, int timeoutMs = 1500)
    {
        var identity = BuildRequestIdentityFor(type, payload, out long gen);
        return SendRawWithExplicitIdentity(type, payload, identity, timeoutMs, gen);
    }

    public bool TryPollPubEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
    {
        long gen = ReadSessionGen();
        if (_injected is not null)
        {
            bool gotInj = _injected.TryPollEvent(out envelope, timeoutMs);
            if (!_injected.IsConnected) DisconnectIfSession(gen);
            return gotInj;
        }
        bool got = _sub!.TryReceive(out envelope, timeoutMs);
        if (!_sub.IsConnected) DisconnectIfSession(gen);
        return got;
    }

    public TelemetrySnapshotV11 PollTelemetrySnapshot(int timeoutMs = 1500, bool includeWave78 = false)
    {
        long gen = ReadSessionGen();
        if (!IsConnected) { DisconnectIfSession(gen); return MakeUnknown(ConnectionFreshnessState.Disconnected); }
        try
        {
            long pollStart = _nowMs();
            bool sawBurstEvt = false;
            for (int i = 0; i < 64 && TryPollPubEvent(out var ev, 0); i++)
                if (IpcCodec.IsBurstEventEnvelope(ev)) sawBurstEvt = true;
            if (!IsConnected) { DisconnectIfSession(gen); return MakeUnknown(ConnectionFreshnessState.Disconnected); }

            var stEnv = SendRaw("GET_STATUS", null, timeoutMs);
            if (stEnv is not { Type: "STATUS", IsOk: true } || IpcCodec.TryReadStatus(stEnv.Payload) is not { } st ||
                !IpcCodec.TryParseOperatingMode(st.OperationMode, out var opMode))
                return MakeUnknown(IsConnected ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected);
            var burstExt = IpcCodec.TryReadBurstStatusExtension(stEnv.Payload);
            if ((stEnv.Payload.ContainsKey("active_span") || stEnv.Payload.ContainsKey("orchestrator_state") || stEnv.Payload.ContainsKey("bstep_arrow_state")) && burstExt is null)
                return MakeUnknown(ConnectionFreshnessState.StaleTelemetry);

            IoStateSnapshotDto? io = null; JointPositionsDto? jp = null;
            WeldStateSnapshotDto? ws = null; BurstWeldStateDto? bws = null;
            Wave7CellSplineStateDto? w7 = null; Wave8CellOpsStateDto? w8 = null;
            if (st.Configured)
            {
                var ioEnv = SendRaw("GET_IO_STATE", null, timeoutMs);
                if (ioEnv is not { Type: "IO_STATE", IsOk: true } || (io = IpcCodec.TryReadIoState(ioEnv.Payload)) is null)
                    return MakeUnknown(IsConnected ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected);
                var jpEnv = SendRaw("GET_JOINT_POSITIONS", null, timeoutMs);
                if (jpEnv is not { Type: "JOINT_POSITIONS", IsOk: true } || (jp = IpcCodec.TryReadJointPositions(jpEnv.Payload)) is null)
                    return MakeUnknown(IsConnected ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected);
                var wsEnv = SendRaw("GET_WELD_STATE", null, timeoutMs);
                if (wsEnv is { Type: "WELD_STATE", IsOk: true })
                {
                    bws = IpcCodec.TryReadBurstWeldState(wsEnv.Payload);
                    if (bws is null && (ws = IpcCodec.TryReadWeldState(wsEnv.Payload)) is null)
                        return MakeUnknown(ConnectionFreshnessState.StaleTelemetry);
                }
                else if (wsEnv is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" })
                    return MakeUnknown(IsConnected ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected);
                if (includeWave78)
                {
                    var w7Env = SendRaw("GET_WAVE7_CELL_SPLINE_STATE", null, timeoutMs);
                    if (w7Env is { Type: "WAVE7_CELL_SPLINE_STATE", IsOk: true }) { if ((w7 = IpcCodec.TryReadWave7CellSplineState(w7Env.Payload)) is null) return MakeUnknown(ConnectionFreshnessState.StaleTelemetry); }
                    else if (w7Env is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" }) return MakeUnknown(IsConnected ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected);
                    var w8Env = SendRaw("GET_WAVE8_CELL_OPS_STATE", null, timeoutMs);
                    if (w8Env is { Type: "WAVE8_CELL_OPS_STATE", IsOk: true }) { if ((w8 = IpcCodec.TryReadWave8CellOpsState(w8Env.Payload)) is null) return MakeUnknown(ConnectionFreshnessState.StaleTelemetry); }
                    else if (w8Env is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" }) return MakeUnknown(IsConnected ? ConnectionFreshnessState.StaleTelemetry : ConnectionFreshnessState.Disconnected);
                }
            }

            long pollEnd = _nowMs();
            if (pollEnd - pollStart > _staleTimeoutMs || !_guard.TryAccept(stEnv.TsMs, io?.LastFeedbackSeq, stEnv.Payload, out ulong epoch, out ulong seq, out _))
                return MakeUnknown(ConnectionFreshnessState.StaleTelemetry);
            _freshness.RecordValidMessage(pollEnd);
            return new TelemetrySnapshotV11(stEnv.SchemaVersion, epoch, seq, stEnv.TsMs, _freshness.Evaluate(pollEnd), opMode, st, burstExt, io, jp, ws, bws, w7, w8, sawBurstEvt);
        }
        catch { DisconnectIfSession(gen); return new(_negotiatedVersion, _guard.CurrentSessionEpoch, _guard.CurrentMonotonicSeq, _nowMs(), ConnectionFreshnessState.Disconnected, CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false); }
    }

    // Group B1: Program Catalog & Burst Compiler (9 commands)
    public ProgramCatalogListDto? ListPrograms(bool includeDeleted = false, bool includeArchived = true)
        => SendAndParse("PROGRAM_CATALOG_LIST", "PROGRAM_CATALOG", new JsonObject { ["include_deleted"] = includeDeleted, ["include_archived"] = includeArchived }, IpcCodec.TryReadProgramCatalogList);
    public ProgramCatalogRecordDto? CreateProgram(string programId, string name, SourceDialectKind dialect = SourceDialectKind.KrlSrc, string srcSource = "DEF MAIN()\nEND\n", string datSource = "", string skillFlowJson = "")
        => SendAndParse("PROGRAM_CATALOG_CREATE", "PROGRAM_CREATED", new JsonObject { ["program_id"] = programId, ["name"] = name, ["dialect"] = IpcCodec.ToWireString(dialect), ["src_source"] = srcSource, ["dat_source"] = datSource, ["skill_flow_json"] = skillFlowJson }, IpcCodec.TryReadProgramCatalogRecord);
    public ProgramCatalogRecordDto? DuplicateProgram(string sourceProgramId, string targetProgramId, string targetName)
        => SendAndParse("PROGRAM_CATALOG_DUPLICATE", "PROGRAM_DUPLICATED", new JsonObject { ["source_program_id"] = sourceProgramId, ["target_program_id"] = targetProgramId, ["target_name"] = targetName }, IpcCodec.TryReadProgramCatalogRecord);
    public ProgramCatalogRecordDto? RenameProgram(string programId, string newProgramId, string newName)
        => SendAndParse("PROGRAM_CATALOG_RENAME", "PROGRAM_RENAMED", new JsonObject { ["program_id"] = programId, ["new_program_id"] = newProgramId, ["new_name"] = newName }, IpcCodec.TryReadProgramCatalogRecord);
    public ProgramDeletedDto? DeleteProgram(string programId, ulong? expectedRevision = null)
    { var pl = new JsonObject { ["program_id"] = programId }; if (expectedRevision is { } er) pl["expected_revision"] = er; return SendAndParse("PROGRAM_CATALOG_DELETE", "PROGRAM_DELETED", pl, IpcCodec.TryReadProgramDeleted); }
    public ProgramArchivedDto? ArchiveProgram(string programId, bool archived = true)
        => SendAndParse("PROGRAM_CATALOG_ARCHIVE", "PROGRAM_ARCHIVED", new JsonObject { ["program_id"] = programId, ["archived"] = archived }, IpcCodec.TryReadProgramArchived);
    public ProgramSourceDto? GetProgramSource(string programId)
        => SendAndParse("PROGRAM_SOURCE_GET", "PROGRAM_SOURCE", new JsonObject { ["program_id"] = programId }, IpcCodec.TryReadProgramSource);
    public ProgramCatalogRecordDto? SaveProgramSource(string programId, ulong expectedRevision, string? srcSource = null, string? datSource = null, string? skillFlowJson = null, string? expectedSha256 = null)
    {
        var pl = new JsonObject { ["program_id"] = programId, ["expected_revision"] = expectedRevision };
        if (srcSource is not null) pl["src_source"] = srcSource; if (datSource is not null) pl["dat_source"] = datSource;
        if (skillFlowJson is not null) pl["skill_flow_json"] = skillFlowJson; if (expectedSha256 is not null) pl["expected_sha256"] = expectedSha256;
        return SendAndParse("PROGRAM_SOURCE_SAVE", "PROGRAM_SOURCE_SAVED", pl, IpcCodec.TryReadProgramCatalogRecord);
    }
    public BurstProgramCompiledDto? CompileBurstProgram(JsonObject compilePayload)
        => SendAndParse("COMPILE_BURST_PROGRAM", "BURST_PROGRAM_COMPILED", compilePayload, IpcCodec.TryReadBurstProgramCompiled);

    // Group B2: BCO / Block Select / Step Mode / #BSTEP (5 commands)
    public ProgramBcoSelectedDto? SelectProgramBco(string? programId = null, bool bcoConfirmed = false, bool bcoConfirmOnly = false, string? srcSource = null, string? skillFlowJson = null)
    {
        var pl = new JsonObject { ["bco_confirmed"] = bcoConfirmed, ["bco_confirm_only"] = bcoConfirmOnly };
        if (programId is not null) pl["program_id"] = programId; if (srcSource is not null) pl["src_source"] = srcSource;
        if (skillFlowJson is not null) { pl["dialect"] = "SKILL_FLOW_JSON"; pl["skill_flow_json"] = skillFlowJson; }
        return SendAndParse("SELECT_PROGRAM_BCO", "PROGRAM_BCO_SELECTED", pl, IpcCodec.TryReadProgramBcoSelected);
    }
    public BlockLineSelectedDto? BlockSelectLine(uint lineNo, bool bcoConfirmed = false, uint moduleId = 0)
        => SendAndParse("BLOCK_SELECT_LINE", "BLOCK_LINE_SELECTED", new JsonObject { ["module_id"] = moduleId, ["line_no"] = lineNo, ["bco_confirmed"] = bcoConfirmed }, IpcCodec.TryReadBlockLineSelected);
    public string? SetStepMode(string stepMode)
        => SendAndParse("STEP_MODE_SET", "STEP_MODE_UPDATED", new JsonObject { ["step_mode"] = stepMode }, IpcCodec.TryReadStepModeUpdated);
    public BackwardHoldLeasedDto? StepBackwardHoldLease(uint leaseMs = 200, double speedMmS = 50.0)
        => StepBackwardHoldLease(leaseMs, speedMmS, _defaultRequestTimeoutMs);
    public BackwardHoldLeasedDto? StepBackwardHoldLease(uint leaseMs, double speedMmS, int timeoutMs)
    {
        if (timeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        return (leaseMs is 0 or > 250 || !double.IsFinite(speedMmS) || speedMmS is <= 0.0 or > 250.0) ? null
            : SendAndParse("STEP_BACKWARD_HOLD_LEASE", "BACKWARD_HOLD_LEASED", new JsonObject { ["lease_ms"] = leaseMs, ["speed_mm_s"] = speedMmS }, IpcCodec.TryReadBackwardHoldLeased, timeoutMs);
    }
    public BackwardTraceStateDto? GetBackwardTraceState() => GetBackwardTraceState(_defaultRequestTimeoutMs);
    public BackwardTraceStateDto? GetBackwardTraceState(int timeoutMs)
    {
        if (timeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        return SendAndParse("GET_BACKWARD_TRACE_STATE", "BACKWARD_TRACE_STATE", null, IpcCodec.TryReadBackwardTraceState, timeoutMs);
    }

    // Group B3: Nabot 1..99 Weld Recipe/Weave Catalog + DryRun/Ack (10 commands)
    public WeldRecipeCatalogDto? ListWeldRecipes(bool includeDeleted = false)
        => SendAndParse("WELD_RECIPE_CATALOG_LIST", "WELD_RECIPE_CATALOG", new JsonObject { ["include_deleted"] = includeDeleted }, IpcCodec.TryReadWeldRecipeCatalog);
    public NabotRecipeSlotDto? GetWeldRecipe(int slot)
        => slot is < 1 or > 99 ? null : SendAndParse("WELD_RECIPE_CATALOG_GET", "WELD_RECIPE_ENTRY", new JsonObject { ["slot"] = slot }, IpcCodec.TryReadNabotRecipeSlot);
    public NabotRecipeSlotDto? UpsertWeldRecipe(JsonObject payload)
        => SendAndParse("WELD_RECIPE_CATALOG_UPSERT", "WELD_RECIPE_UPSERTED", payload, IpcCodec.TryReadNabotRecipeSlot);
    public CatalogSlotDeletedDto? DeleteWeldRecipe(int slot, ulong? expectedRevision = null)
    { if (slot is < 1 or > 99) return null; var pl = new JsonObject { ["slot"] = slot }; if (expectedRevision is { } er) pl["expected_revision"] = er; return SendAndParse("WELD_RECIPE_CATALOG_DELETE", "WELD_RECIPE_DELETED", pl, IpcCodec.TryReadCatalogSlotDeleted); }
    public WeldWeaveCatalogDto? ListWeldWeaves(bool includeDeleted = false)
        => SendAndParse("WELD_WEAVE_CATALOG_LIST", "WELD_WEAVE_CATALOG", new JsonObject { ["include_deleted"] = includeDeleted }, IpcCodec.TryReadWeldWeaveCatalog);
    public NabotWeaveSlotDto? GetWeldWeave(int slot)
        => slot is < 1 or > 99 ? null : SendAndParse("WELD_WEAVE_CATALOG_GET", "WELD_WEAVE_ENTRY", new JsonObject { ["slot"] = slot }, IpcCodec.TryReadNabotWeaveSlot);
    public NabotWeaveSlotDto? UpsertWeldWeave(JsonObject payload)
        => SendAndParse("WELD_WEAVE_CATALOG_UPSERT", "WELD_WEAVE_UPSERTED", payload, IpcCodec.TryReadNabotWeaveSlot);
    public CatalogSlotDeletedDto? DeleteWeldWeave(int slot, ulong? expectedRevision = null)
    { if (slot is < 1 or > 99) return null; var pl = new JsonObject { ["slot"] = slot }; if (expectedRevision is { } er) pl["expected_revision"] = er; return SendAndParse("WELD_WEAVE_CATALOG_DELETE", "WELD_WEAVE_DELETED", pl, IpcCodec.TryReadCatalogSlotDeleted); }
    public bool? SetWeldDryRun(bool dryRun)
        => SendAndParse("WELD_SET_DRY_RUN", "WELD_DRY_RUN_UPDATED", new JsonObject { ["dry_run"] = dryRun }, p => IpcCodec.TryReadWeldDryRunUpdated(p));
    public WeldInterruptAckedDto? AckWeldInterrupt(bool operatorConfirmed, bool prepareOverlapRestart = false)
        => !operatorConfirmed ? null : SendAndParse("WELD_ACK_INTERRUPT", "WELD_INTERRUPT_ACKED", new JsonObject { ["operator_confirmed"] = true, ["prepare_overlap_restart"] = prepareOverlapRestart }, IpcCodec.TryReadWeldInterruptAcked);

    // Group B4: Diagnostics / Safe I/O / Auth / Backup-Restore (7 commands)
    public CallerStackDto? GetCallerStack() => SendAndParse("GET_CALLER_STACK", "CALLER_STACK", null, IpcCodec.TryReadCallerStack);
    public IReadOnlyList<InterruptTableEntryDto>? GetInterruptTable() => SendAndParse("GET_INTERRUPT_TABLE", "INTERRUPT_TABLE", null, IpcCodec.TryReadInterruptTable);
    public DigitalIoBankDto? GetDigitalIoBank() => SendAndParse("GET_DIGITAL_IO_BANK", "DIGITAL_IO_BANK", null, IpcCodec.TryReadDigitalIoBank);
    public DigitalOutputUpdatedDto? SetDigitalOutputSafe(int pin, bool value)
        => pin is < 1 or > 64 ? null : SendAndParse("SET_DIGITAL_OUTPUT_SAFE", "DIGITAL_OUTPUT_UPDATED", new JsonObject { ["pin"] = pin, ["value"] = value }, IpcCodec.TryReadDigitalOutputUpdated);
    public HmiUserRoleWire? SwitchUserRole(HmiUserRoleWire role, string passcode = "")
        => SendAndParse("AUTH_SWITCH_USER_ROLE", "USER_ROLE_SWITCHED", new JsonObject { ["role"] = IpcCodec.ToWireString(role), ["passcode"] = passcode }, p => IpcCodec.TryReadUserRoleSwitched(p));
    public ControllerBackupCreatedDto? CreateControllerBackup(string backupId = "backup_01")
        => SendAndParse("CREATE_CONTROLLER_BACKUP", "CONTROLLER_BACKUP_CREATED", new JsonObject { ["backup_id"] = backupId }, IpcCodec.TryReadControllerBackupCreated);
    public ControllerBackupRestoredDto? RestoreControllerBackup(string backupId, string? expectedManifestSha256 = null)
    { var pl = new JsonObject { ["backup_id"] = backupId }; if (expectedManifestSha256 is not null) pl["expected_manifest_sha256"] = expectedManifestSha256; return SendAndParse("RESTORE_CONTROLLER_BACKUP", "CONTROLLER_BACKUP_RESTORED", pl, IpcCodec.TryReadControllerBackupRestored); }

    public bool SetOperatingMode(CellOperatingMode mode) => SetOperatingMode(mode, _defaultRequestTimeoutMs);
    public bool SetOperatingMode(CellOperatingMode mode, int timeoutMs)
    {
        if (timeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        return SendRaw("SET_OPERATION_MODE", new JsonObject { ["mode"] = IpcCodec.ToWireString(mode) }, timeoutMs) is { Type: "OPERATION_MODE_CHANGED", IsOk: true } env &&
               env.Payload["operation_mode"] is JsonValue v && v.TryGetValue<string>(out var s) && IpcCodec.TryParseOperatingMode(s, out var actual) && actual == mode;
    }
    public bool SendJogStop() => SendJogStop(_defaultRequestTimeoutMs);
    public bool SendJogStop(int timeoutMs)
    {
        if (timeoutMs <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        try { return SendRaw("JOG_STOP", null, timeoutMs) is { Type: "JOG_STOP_ACK", IsOk: true }; } catch { return false; }
    }

    public void Dispose() { Disconnect(); _req?.Dispose(); _sub?.Dispose(); }

    private T? SendAndParse<T>(string cmd, string expectedType, JsonObject? payload, Func<JsonObject?, T?> parser)
        => SendAndParse(cmd, expectedType, payload, parser, _defaultRequestTimeoutMs);
    private T? SendAndParse<T>(string cmd, string expectedType, JsonObject? payload, Func<JsonObject?, T?> parser, int timeoutMs)
    {
        var env = SendRaw(cmd, payload, timeoutMs);
        return (env.Type == expectedType && env.IsOk) ? parser(env.Payload) : default;
    }

    private string NextCid(string prefix) => $"{prefix}-{Interlocked.Increment(ref _cidSeq)}";
    private TelemetrySnapshotV11 MakeUnknown(ConnectionFreshnessState state)
    {
        long ts = _nowMs();
        if (state == ConnectionFreshnessState.StaleTelemetry && IsConnected) _freshness.MarkConnected(ts);
        else if (state == ConnectionFreshnessState.Disconnected) { ClearCapabilities(); _freshness.MarkDisconnected(); }
        return new(_negotiatedVersion, _guard.CurrentSessionEpoch, _guard.CurrentMonotonicSeq, ts, state, CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);
    }
}
