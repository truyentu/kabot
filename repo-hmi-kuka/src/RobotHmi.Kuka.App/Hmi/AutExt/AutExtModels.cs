using System.Text.Json;

namespace RobotController.UI.Hmi.AutExt;

public enum AutExtConfigTab
{
    Inputs,
    Outputs,
    CellP00
}

public enum AutExtOutputGroup
{
    Start,
    Program,
    Position,
    Mode
}

public enum AutExtMonitorTab
{
    Io,
    Pgno,
    Diagrams
}

public sealed record AutExtPolicyRecord(
    int PgnoType = 1,
    int ReflectProgNr = 1,
    int PgnoLength = 8,
    int PgnoFbit = 33,
    int PgnoParity = 0,
    int PgnoValid = 42,
    int ExtStartInput = 43,
    int MoveEnableInput = 1025,
    bool ChckMovena = true,
    int ConfMessInput = 44,
    int DrivesOnInput = 45,
    int DrivesOffInput = 1025,
    int IoActInput = 1025,
    int PgnoFbitRefl = 33,
    int PgnoReq = 50,
    int ApplRun = 51,
    int PeriRdyOutput = 52,
    int AlarmStopOutput = 53,
    int UserSafOutput = 54,
    int StopmessOutput = 55,
    int ProActOutput = 56,
    int ProMoveOutput = 57,
    int InHomeOutput = 58,
    int OnPathOutput = 59,
    int NearPosretOutput = 60,
    int T1Output = 61,
    int T2Output = 62,
    int AutOutput = 63,
    int ExtOutput = 64,
    int IoActconfOutput = 65,
    int ErrToPlcFbit = 66)
{
    public static AutExtPolicyRecord Default { get; } = new();

    public static AutExtPolicyRecord FromJson(JsonElement j)
    {
        var d = Default;
        if (j.ValueKind != JsonValueKind.Object) return d;
        static int Int(JsonElement el, string k, int fb) =>
            el.TryGetProperty(k, out var v) && v.TryGetInt32(out var n) ? n : fb;
        static bool Bool(JsonElement el, string k, bool fb) =>
            el.TryGetProperty(k, out var v) && v.ValueKind is JsonValueKind.True or JsonValueKind.False
                ? v.GetBoolean()
                : fb;

        return new AutExtPolicyRecord(
            PgnoType: Int(j, "pgno_type", d.PgnoType),
            ReflectProgNr: Int(j, "reflect_prog_nr", d.ReflectProgNr),
            PgnoLength: Int(j, "pgno_length", d.PgnoLength),
            PgnoFbit: Int(j, "pgno_fbit", d.PgnoFbit),
            PgnoParity: Int(j, "pgno_parity", d.PgnoParity),
            PgnoValid: Int(j, "pgno_valid", d.PgnoValid),
            ExtStartInput: Int(j, "ext_start_input", d.ExtStartInput),
            MoveEnableInput: Int(j, "move_enable_input", d.MoveEnableInput),
            ChckMovena: Bool(j, "chck_movena", d.ChckMovena),
            ConfMessInput: Int(j, "conf_mess_input", d.ConfMessInput),
            DrivesOnInput: Int(j, "drives_on_input", d.DrivesOnInput),
            DrivesOffInput: Int(j, "drives_off_input", d.DrivesOffInput),
            IoActInput: Int(j, "io_act_input", d.IoActInput),
            PgnoFbitRefl: Int(j, "pgno_fbit_refl", d.PgnoFbitRefl),
            PgnoReq: Int(j, "pgno_req", d.PgnoReq),
            ApplRun: Int(j, "appl_run", d.ApplRun),
            PeriRdyOutput: Int(j, "peri_rdy_output", d.PeriRdyOutput),
            AlarmStopOutput: Int(j, "alarm_stop_output", d.AlarmStopOutput),
            UserSafOutput: Int(j, "user_saf_output", d.UserSafOutput),
            StopmessOutput: Int(j, "stopmess_output", d.StopmessOutput),
            ProActOutput: Int(j, "pro_act_output", d.ProActOutput),
            ProMoveOutput: Int(j, "pro_move_output", d.ProMoveOutput),
            InHomeOutput: Int(j, "in_home_output", d.InHomeOutput),
            OnPathOutput: Int(j, "on_path_output", d.OnPathOutput),
            NearPosretOutput: Int(j, "near_posret_output", d.NearPosretOutput),
            T1Output: Int(j, "t1_output", d.T1Output),
            T2Output: Int(j, "t2_output", d.T2Output),
            AutOutput: Int(j, "aut_output", d.AutOutput),
            ExtOutput: Int(j, "ext_output", d.ExtOutput),
            IoActconfOutput: Int(j, "io_actconf_output", d.IoActconfOutput),
            ErrToPlcFbit: Int(j, "err_to_plc_fbit", d.ErrToPlcFbit));
    }

    public Dictionary<string, object?> ToDictionary() => new()
    {
        ["pgno_type"] = PgnoType,
        ["reflect_prog_nr"] = ReflectProgNr,
        ["pgno_length"] = PgnoLength,
        ["pgno_fbit"] = PgnoFbit,
        ["pgno_parity"] = PgnoParity,
        ["pgno_valid"] = PgnoValid,
        ["ext_start_input"] = ExtStartInput,
        ["move_enable_input"] = MoveEnableInput,
        ["chck_movena"] = ChckMovena,
        ["conf_mess_input"] = ConfMessInput,
        ["drives_on_input"] = DrivesOnInput,
        ["drives_off_input"] = DrivesOffInput,
        ["io_act_input"] = IoActInput,
        ["pgno_fbit_refl"] = PgnoFbitRefl,
        ["pgno_req"] = PgnoReq,
        ["appl_run"] = ApplRun,
        ["peri_rdy_output"] = PeriRdyOutput,
        ["alarm_stop_output"] = AlarmStopOutput,
        ["user_saf_output"] = UserSafOutput,
        ["stopmess_output"] = StopmessOutput,
        ["pro_act_output"] = ProActOutput,
        ["pro_move_output"] = ProMoveOutput,
        ["in_home_output"] = InHomeOutput,
        ["on_path_output"] = OnPathOutput,
        ["near_posret_output"] = NearPosretOutput,
        ["t1_output"] = T1Output,
        ["t2_output"] = T2Output,
        ["aut_output"] = AutOutput,
        ["ext_output"] = ExtOutput,
        ["io_actconf_output"] = IoActconfOutput,
        ["err_to_plc_fbit"] = ErrToPlcFbit
    };
}

public sealed record PgnoDecodeSnapshot(
    bool Valid,
    bool ParityError,
    bool BcdDigitError,
    bool OneHotError,
    int Pgno,
    int RawBits,
    int P00ErrorByte,
    string ErrorCodeSym,
    string Reason,
    bool MotionDispatched = false)
{
    public static PgnoDecodeSnapshot FromJson(JsonElement j)
    {
        if (j.ValueKind != JsonValueKind.Object)
            return new(false, false, false, false, 0, 0, 0, "UNKNOWN", "Invalid decode payload", false);
        static bool B(JsonElement el, string k) =>
            el.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.True;
        static int I(JsonElement el, string k) =>
            el.TryGetProperty(k, out var v) && v.TryGetInt32(out var n) ? n : 0;
        static string S(JsonElement el, string k) =>
            el.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.String ? v.GetString() ?? "" : "";
        return new PgnoDecodeSnapshot(
            Valid: B(j, "valid"),
            ParityError: B(j, "parity_error"),
            BcdDigitError: B(j, "bcd_digit_error"),
            OneHotError: B(j, "one_hot_error"),
            Pgno: I(j, "pgno"),
            RawBits: I(j, "raw_bits"),
            P00ErrorByte: I(j, "p00_error_byte"),
            ErrorCodeSym: S(j, "error_code_sym"),
            Reason: S(j, "reason"),
            MotionDispatched: false);
    }
}

public sealed record P00ErrorEntry(long Seq, int Code, string Symbol, string Detail);

public sealed record AutExtHandshakeSnapshot(
    bool AlarmStopOk = true,
    bool UserSafOk = true,
    bool MoveEnable = true,
    bool DrivesOffOk = true,
    bool IoActconf = true,
    bool PeriRdy = false,
    bool Stopmess = true,
    bool ProAct = false,
    bool ProMove = false,
    bool PgnoReq = false,
    bool ApplRun = false,
    bool InHome = true,
    bool OnPath = false,
    bool NearPosret = false,
    int LatchedPgno = 0,
    int LastP00ErrorByte = 0,
    double DrivesOnHighMs = 0.0,
    bool PausedOnPathForResume = false,
    string LastScenario = "FIG_6_23_NORMAL_START",
    string BlockReason = "",
    bool MotionDispatched = false)
{
    public static AutExtHandshakeSnapshot Default { get; } = new(
        BlockReason: "GENERAL MOTION ENABLE: $MOVE_ENABLE mapped to $IN[1025] while $CHCK_MOVENA == TRUE blocks Automatic External start (KSS 8.3 §6.17.2)");

    public static AutExtHandshakeSnapshot FromJson(JsonElement j)
    {
        if (j.ValueKind != JsonValueKind.Object) return Default;
        static bool B(JsonElement el, string k, bool fb = false) =>
            el.TryGetProperty(k, out var v) && v.ValueKind is JsonValueKind.True or JsonValueKind.False
                ? v.GetBoolean()
                : fb;
        static int I(JsonElement el, string k) =>
            el.TryGetProperty(k, out var v) && v.TryGetInt32(out var n) ? n : 0;
        static double D(JsonElement el, string k) =>
            el.TryGetProperty(k, out var v) && v.TryGetDouble(out var d) ? d : 0.0;
        static string S(JsonElement el, string k, string fb = "") =>
            el.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.String ? v.GetString() ?? fb : fb;

        return new AutExtHandshakeSnapshot(
            AlarmStopOk: B(j, "alarm_stop_ok", true),
            UserSafOk: B(j, "user_saf_ok", true),
            MoveEnable: B(j, "move_enable", true),
            DrivesOffOk: B(j, "drives_off_ok", true),
            IoActconf: B(j, "io_actconf", true),
            PeriRdy: B(j, "peri_rdy"),
            Stopmess: B(j, "stopmess", true),
            ProAct: B(j, "pro_act"),
            ProMove: B(j, "pro_move"),
            PgnoReq: B(j, "pgno_req"),
            ApplRun: B(j, "appl_run"),
            InHome: B(j, "in_home", true),
            OnPath: B(j, "on_path"),
            NearPosret: B(j, "near_posret"),
            LatchedPgno: I(j, "latched_pgno"),
            LastP00ErrorByte: I(j, "last_p00_error_byte"),
            DrivesOnHighMs: D(j, "drives_on_high_ms"),
            PausedOnPathForResume: B(j, "paused_on_path_for_resume"),
            LastScenario: S(j, "last_scenario", "FIG_6_23_NORMAL_START"),
            BlockReason: S(j, "block_reason"),
            MotionDispatched: false);
    }
}

public sealed record AutExtConfigRow(
    int No,
    string Term,
    string Kind,
    string Key,
    string Name,
    string ValueText,
    bool IsSelected);

public sealed record AutExtMonitorSignalRow(
    int No,
    string StateText,
    bool IsLed,
    bool LedOn,
    string Term,
    string Kind,
    string Name,
    string ChannelText);

public sealed record AutExtPgnoBitItem(
    int BitIndex,
    int Channel,
    bool IsOn,
    string Label);

public sealed record AutExtWaveSeries(
    string Signal,
    string Direction,
    IReadOnlyList<int> Levels,
    string GeometryData,
    string StrokeHex);

public sealed record AutExtDiagramSpec(
    string Id,
    string CppScenario,
    string FigLabel,
    int PdfPage,
    string Title,
    string Summary,
    IReadOnlyList<AutExtWaveSeries> Waves);
