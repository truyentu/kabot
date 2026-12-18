using System.Globalization;
using System.Text;

namespace RobotController.UI.Hmi.AutExt;

public sealed record AutExtValidationResult(bool IsValid, string Field, string Error);

public static class AutExtValidation
{
    private static bool InIoRange(int ch) => ch >= 1 && ch <= 4096;

    public static bool GetSimInputBit(IReadOnlyDictionary<int, bool> simInputs, int channel)
    {
        if (channel == 1025) return true;
        if (channel == 1026) return false;
        return simInputs.TryGetValue(channel, out var v) && v;
    }

    public static AutExtValidationResult ValidatePolicy(AutExtPolicyRecord c)
    {
        static AutExtValidationResult Fail(string field, string msg) => new(false, field, msg);

        if (c.PgnoType is < 1 or > 3)
            return Fail("pgno_type", "PGNO_TYPE must be 1 (Binary), 2 (BCD), or 3 (1-of-n) (KSS 8.3 §6.17.2)");
        if (c.ReflectProgNr is not (0 or 1))
            return Fail("reflect_prog_nr", "REFLECT_PROG_NR Variable must be 0 or 1");
        if (c.PgnoLength is < 1 or > 16)
            return Fail("pgno_length", "PGNO_LENGTH must be in range 1..16 (KSS 8.3 §6.17.2)");
        if (c.PgnoType == 2 && c.PgnoLength is not (4 or 8 or 12 or 16))
            return Fail("pgno_length", "BCD format (PGNO_TYPE == 2) requires PGNO_LENGTH in {4, 8, 12, 16} (§6.17.2)");
        if (!InIoRange(c.PgnoFbit) || c.PgnoFbit + c.PgnoLength - 1 > 4096)
            return Fail("pgno_fbit", "PGNO_FBIT + PGNO_LENGTH exceeds $IN[1..4096]");
        if (c.PgnoFbit <= 1026 && c.PgnoFbit + c.PgnoLength - 1 >= 1025)
            return Fail("pgno_fbit", "PGNO bit window cannot overlap constant system inputs $IN[1025..1026]");

        if (c.PgnoParity != 0)
        {
            var absPar = Math.Abs(c.PgnoParity);
            if (!InIoRange(absPar) || absPar is 1025 or 1026)
                return Fail("pgno_parity", "PGNO_PARITY channel must be in $IN[1..4096] excluding $IN[1025..1026]");
            if (c.PgnoType != 3 && absPar >= c.PgnoFbit && absPar < c.PgnoFbit + c.PgnoLength)
                return Fail("pgno_parity", "PGNO_PARITY channel cannot overlap PGNO_FBIT..PGNO_FBIT+PGNO_LENGTH-1");
        }

        if (c.PgnoValid != 0)
        {
            var absVal = Math.Abs(c.PgnoValid);
            if (!InIoRange(absVal) || absVal is 1025 or 1026)
                return Fail("pgno_valid", "PGNO_VALID channel must exclude edge-incapable $IN[1025..1026]");
        }

        if (!InIoRange(c.ExtStartInput) || c.ExtStartInput == 1025)
            return Fail("ext_start_input", "$EXT_START requires a real edge input in $IN[1..4096] (not $IN[1025])");
        if (!InIoRange(c.ConfMessInput) || c.ConfMessInput == 1025)
            return Fail("conf_mess_input", "$CONF_MESS requires a real edge input in $IN[1..4096] (not $IN[1025])");
        if (!InIoRange(c.DrivesOnInput) || c.DrivesOnInput == 1025)
            return Fail("drives_on_input", "$DRIVES_ON requires a real pulse input in $IN[1..4096] (not $IN[1025])");
        if (!InIoRange(c.MoveEnableInput) || !InIoRange(c.DrivesOffInput) || !InIoRange(c.IoActInput))
            return Fail("move_enable_input", "$MOVE_ENABLE / $DRIVES_OFF / $I_O_ACT must be in $IN[1..4096]");
        if (!InIoRange(c.PgnoFbitRefl) || c.PgnoFbitRefl + c.PgnoLength - 1 > 4096)
            return Fail("pgno_fbit_refl", "PGNO_FBIT_REFL + PGNO_LENGTH exceeds $OUT[1..4096]");
        if (c.PgnoReq != 0 && !InIoRange(Math.Abs(c.PgnoReq)))
            return Fail("pgno_req", "PGNO_REQ must be 0 or signed channel in $OUT[1..4096]");
        if (c.ApplRun is < 0 or > 4096)
            return Fail("appl_run", "APPL_RUN must be 0 or in $OUT[1..4096]");

        int[] sysOuts =
        [
            c.PeriRdyOutput, c.AlarmStopOutput, c.UserSafOutput, c.StopmessOutput,
            c.ProActOutput, c.ProMoveOutput, c.InHomeOutput, c.OnPathOutput,
            c.NearPosretOutput, c.T1Output, c.T2Output, c.AutOutput,
            c.ExtOutput, c.IoActconfOutput
        ];
        if (sysOuts.Any(o => !InIoRange(o)))
            return Fail("peri_rdy_output", "All Automatic External status outputs must be in $OUT[1..4096]");
        if (c.ErrToPlcFbit != 0 && c.ErrToPlcFbit is < 1 or > 4089)
            return Fail("err_to_plc_fbit", "P00.DAT 8-bit error start channel must be 0 or in $OUT[1..4089]");

        return new(true, "", "");
    }

    public static PgnoDecodeSnapshot DecodePgnoLocal(
        AutExtPolicyRecord policy,
        IReadOnlyDictionary<int, bool> simInputs)
    {
        int rawBits = 0, ones = 0;
        for (int b = 0; b < policy.PgnoLength; b++)
        {
            if (GetSimInputBit(simInputs, policy.PgnoFbit + b))
            {
                rawBits |= 1 << b;
                ones++;
            }
        }

        PgnoDecodeSnapshot Fail(int code, string sym, string reason,
            bool parErr = false, bool bcdErr = false, bool hotErr = false) =>
            new(false, parErr, bcdErr, hotErr, 0, rawBits, code, sym, reason, false);

        if (policy.PgnoType != 3 && policy.PgnoParity != 0)
        {
            bool parBit = GetSimInputBit(simInputs, Math.Abs(policy.PgnoParity));
            int totalOnes = ones + (parBit ? 1 : 0);
            bool wantOdd = policy.PgnoParity < 0;
            bool ok = wantOdd ? (totalOnes % 2 == 1) : (totalOnes % 2 == 0);
            if (!ok)
                return Fail(2, "PGNO_PARITY_ERROR",
                    wantOdd ? "Odd PGNO parity check failed" : "Even PGNO parity check failed", parErr: true);
        }

        if (policy.PgnoType == 1)
        {
            if (rawBits <= 0)
                return Fail(5, "PGNO_ZERO_INVALID", "Binary PGNO == 0 is invalid");
            return new(true, false, false, false, rawBits, rawBits, 0, "OK", "", false);
        }

        if (policy.PgnoType == 2)
        {
            int val = 0, mult = 1, nibbles = policy.PgnoLength / 4;
            for (int n = 0; n < nibbles; n++)
            {
                int digit = (rawBits >> (4 * n)) & 0xF;
                if (digit > 9)
                    return Fail(1, "PGNO_BCD_INVALID_DIGIT", $"BCD nibble {n} ({digit}) exceeds 9", bcdErr: true);
                val += digit * mult;
                mult *= 10;
            }
            if (val <= 0)
                return Fail(5, "PGNO_ZERO_INVALID", "BCD PGNO == 0 is invalid");
            return new(true, false, false, false, val, rawBits, 0, "OK", "", false);
        }

        if (ones == 0)
            return Fail(3, "PGNO_ONE_HOT_ZERO", "1-of-n PGNO has no active bit", hotErr: true);
        if (ones > 1)
            return Fail(4, "PGNO_ONE_HOT_MULTI", "1-of-n PGNO has multiple active bits", hotErr: true);

        int idx = 1;
        for (int b = 0; b < policy.PgnoLength; b++)
        {
            if (((rawBits >> b) & 1) != 0) { idx = b + 1; break; }
        }
        return new(true, false, false, false, idx, rawBits, 0, "OK", "", false);
    }

    public static string FormatCellSrcPreview(AutExtPolicyRecord p) =>
        "DEF CELL ( )\n" +
        "  INIT / BASISTECH INI / CHECK HOME\n" +
        "  PTP HOME Vel= 100 % DEFAULT\n" +
        $"  AUTOEXT INI ; PGNO_TYPE={p.PgnoType}, LEN={p.PgnoLength}, FBIT=$IN[{p.PgnoFbit}]\n" +
        "  LOOP\n" +
        "    P00 (#EXT_PGNO,#PGNO_GET,DMY[],0)\n" +
        "    SWITCH PGNO\n" +
        "    CASE 1\n" +
        "      P00 (#EXT_PGNO,#PGNO_ACKN,DMY[],0)\n" +
        "      EXAMPLE1 ( )\n" +
        "    DEFAULT\n" +
        "      P00 (#EXT_PGNO,#PGNO_FAULT,DMY[],0)\n" +
        "    ENDSWITCH\n" +
        "  ENDLOOP\n" +
        "END";

    public static string FormatP00DatPreview(AutExtPolicyRecord p) =>
        "DEFDAT P00\n" +
        "  BOOL PLC_ENABLE = TRUE\n" +
        (p.ErrToPlcFbit >= 1
            ? $"  SIGNAL ERR $OUT[{p.ErrToPlcFbit}] TO $OUT[{p.ErrToPlcFbit + 7}]\n"
            : "  ; SIGNAL ERR disabled (ERR_TO_PLC_FBIT = 0)\n") +
        "  DECL PRESET P[255] ; 1..127 App, 128..255 Ctl\n" +
        "  DECL ERR_MESS ERR_FILE[64] ; Ring buffer\n" +
        "ENDDAT";

    private static AutExtWaveSeries Wave(string sig, string dir, params int[] levels)
    {
        const double width = 328.0;
        double step = width / levels.Length;
        var sb = new StringBuilder();
        for (int i = 0; i < levels.Length; i++)
        {
            double x0 = i * step;
            double x1 = (i + 1) * step;
            double y = levels[i] != 0 ? 3.0 : 15.0;
            if (i == 0)
                sb.Append(string.Create(CultureInfo.InvariantCulture, $"M {x0:F1},{y:F1} L {x1:F1},{y:F1}"));
            else
            {
                double py = levels[i - 1] != 0 ? 3.0 : 15.0;
                if (Math.Abs(py - y) > 0.1)
                    sb.Append(string.Create(CultureInfo.InvariantCulture, $" L {x0:F1},{y:F1}"));
                sb.Append(string.Create(CultureInfo.InvariantCulture, $" L {x1:F1},{y:F1}"));
            }
        }
        return new(sig, dir, levels, sb.ToString(), dir.StartsWith("PLC", StringComparison.Ordinal) ? "#0B6AA2" : "#1B7F2A");
    }

    public static IReadOnlyList<AutExtDiagramSpec> Diagrams { get; } =
    [
        new("FIG_6_23_NORMAL_START", "FIG_6_23_NORMAL_START", "Fig. 6-23", 199,
            "Normal start & PGNO ack via PGNO_VALID",
            "$DRIVES_ON (>=20 ms) -> $PERI_RDY -> $CONF_MESS clears $STOPMESS -> $EXT_START raises PGNO_REQ -> PGNO_VALID latches PGNO -> APPL_RUN.",
            [
                Wave("APPL_RUN", "KRC->PLC", 0,0,0,0,0,1,1,0),
                Wave("PGNO_REQ", "KRC->PLC", 0,0,0,1,1,0,0,1),
                Wave("PGNO_VALID", "PLC->KRC", 0,0,0,0,1,0,0,0),
                Wave("$EXT_START", "PLC->KRC", 0,0,0,1,0,0,0,0),
                Wave("$PRO_ACT", "KRC->PLC", 0,0,0,1,1,1,1,1),
                Wave("$STOPMESS", "KRC->PLC", 1,1,0,0,0,0,0,0),
                Wave("$CONF_MESS", "PLC->KRC", 0,0,1,0,0,0,0,0),
                Wave("$PERI_RDY", "KRC->PLC", 0,1,1,1,1,1,1,1)
            ]),
        new("FIG_6_24_EXT_START_ACK", "FIG_6_23_NORMAL_START", "Fig. 6-24", 200,
            "Normal start with PGNO_VALID == 0 (2nd $EXT_START)",
            "PGNO_VALID configured 0: 1st $EXT_START starts CELL.SRC & raises PGNO_REQ; 2nd $EXT_START rising edge latches PGNO.",
            [
                Wave("APPL_RUN", "KRC->PLC", 0,0,0,0,0,1,1,0),
                Wave("PGNO_REQ", "KRC->PLC", 0,0,0,1,1,0,0,1),
                Wave("PGNO_VALID(0)", "PLC->KRC", 0,0,0,0,0,0,0,0),
                Wave("$EXT_START", "PLC->KRC", 0,0,0,1,0,1,0,0),
                Wave("$PRO_ACT", "KRC->PLC", 0,0,0,1,1,1,1,1),
                Wave("$STOPMESS", "KRC->PLC", 1,1,0,0,0,0,0,0),
                Wave("$PERI_RDY", "KRC->PLC", 0,1,1,1,1,1,1,1)
            ]),
        new("FIG_6_25_DYNAMIC_BRAKING", "FIG_6_27_OPERATOR_SAFETY", "Fig. 6-25", 201,
            "Restart after dynamic braking ($USER_SAF open)",
            "$USER_SAF drops LOW -> $PERI_RDY/APPL_RUN drop LOW, $STOPMESS=HIGH, $ON_PATH=LOW. Recovery repositions before APPL_RUN.",
            [
                Wave("APPL_RUN", "KRC->PLC", 1,0,0,0,0,0,0,1),
                Wave("$EXT_START", "PLC->KRC", 0,0,0,0,0,1,0,0),
                Wave("$PRO_ACT", "KRC->PLC", 1,0,0,0,0,1,1,1),
                Wave("$STOPMESS", "KRC->PLC", 0,1,1,1,0,0,0,0),
                Wave("$CONF_MESS", "PLC->KRC", 0,0,0,0,1,0,0,0),
                Wave("$PERI_RDY", "KRC->PLC", 1,0,0,1,1,1,1,1),
                Wave("$USER_SAF", "KRC->PLC", 1,0,1,1,1,1,1,1),
                Wave("$ON_PATH", "KRC->PLC", 1,0,0,0,0,0,1,1)
            ]),
        new("FIG_6_26_EMERGENCY_STOP", "FIG_6_26_EMERGENCY_STOP", "Fig. 6-26", 202,
            "Restart after path-maintaining E-STOP (STOP 1)",
            "$ALARM_STOP drops LOW -> STOP 1 braking ramp keeps $ON_PATH=HIGH; recovery resumes directly without PGNO_REQ.",
            [
                Wave("APPL_RUN", "KRC->PLC", 1,0,0,0,0,0,1,1),
                Wave("$EXT_START", "PLC->KRC", 0,0,0,0,0,1,0,0),
                Wave("$PRO_ACT", "KRC->PLC", 1,1,0,0,0,1,1,1),
                Wave("$STOPMESS", "KRC->PLC", 0,1,1,1,0,0,0,0),
                Wave("$CONF_MESS", "PLC->KRC", 0,0,0,0,1,0,0,0),
                Wave("$PERI_RDY", "KRC->PLC", 1,1,0,1,1,1,1,1),
                Wave("$ALARM_STOP", "KRC->PLC", 1,0,1,1,1,1,1,1),
                Wave("$ON_PATH", "KRC->PLC", 1,1,1,1,1,1,1,1)
            ]),
        new("FIG_6_27_MOVE_ENABLE", "FIG_6_25_RAMP_STOP", "Fig. 6-27", 203,
            "Restart after $MOVE_ENABLE == FALSE",
            "$MOVE_ENABLE drops FALSE -> GENERAL MOTION ENABLE ($STOPMESS=HIGH, $ON_PATH=HIGH). Requires $CONF_MESS + new $EXT_START.",
            [
                Wave("APPL_RUN", "KRC->PLC", 1,0,0,0,0,0,1,1),
                Wave("$EXT_START", "PLC->KRC", 0,0,0,0,0,1,0,0),
                Wave("$PRO_ACT", "KRC->PLC", 1,1,0,0,0,1,1,1),
                Wave("$STOPMESS", "KRC->PLC", 0,1,1,1,0,0,0,0),
                Wave("$CONF_MESS", "PLC->KRC", 0,0,0,0,1,0,0,0),
                Wave("$MOVE_ENABLE", "PLC->KRC", 1,0,0,1,1,1,1,1),
                Wave("$ON_PATH", "KRC->PLC", 1,1,1,1,1,1,1,1)
            ]),
        new("FIG_6_28_USER_STOP", "FIG_6_28_PRO_ACT_PAUSE", "Fig. 6-28", 204,
            "Restart after programmed user STOP / HALT",
            "Programmed STOP/HALT drops APPL_RUN while $PERI_RDY=HIGH & $STOPMESS=LOW remain intact; single $EXT_START resumes.",
            [
                Wave("APPL_RUN", "KRC->PLC", 1,0,0,0,0,1,1,1),
                Wave("$EXT_START", "PLC->KRC", 0,0,0,0,1,0,0,0),
                Wave("$PRO_ACT", "KRC->PLC", 1,0,0,0,1,1,1,1),
                Wave("$STOPMESS", "KRC->PLC", 0,0,0,0,0,0,0,0),
                Wave("$PERI_RDY", "KRC->PLC", 1,1,1,1,1,1,1,1),
                Wave("$ON_PATH", "KRC->PLC", 1,1,1,1,1,1,1,1)
            ])
    ];
}
