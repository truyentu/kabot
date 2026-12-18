using System.Globalization;

namespace RobotController.UI.Hmi.AutExt;

public sealed partial class AutExtConfigViewModel
{
    public IReadOnlyList<AutExtFieldChoice> FieldOptions { get; } =
    [
        new("pgno_type", "PGNO_TYPE"),
        new("reflect_prog_nr", "REFLECT_PROG_NR"),
        new("pgno_length", "PGNO_LENGTH"),
        new("pgno_fbit", "PGNO_FBIT"),
        new("pgno_parity", "PGNO_PARITY"),
        new("pgno_valid", "PGNO_VALID"),
        new("ext_start_input", "$EXT_START"),
        new("move_enable_input", "$MOVE_ENABLE"),
        new("conf_mess_input", "$CONF_MESS"),
        new("drives_off_input", "$DRIVES_OFF"),
        new("drives_on_input", "$DRIVES_ON"),
        new("io_act_input", "$I_O_ACT"),
        new("pgno_fbit_refl", "PGNO_FBIT_REFL"),
        new("pgno_req", "PGNO_REQ"),
        new("appl_run", "APPL_RUN"),
        new("peri_rdy_output", "$PERI_RDY"),
        new("alarm_stop_output", "$ALARM_STOP"),
        new("user_saf_output", "$USER_SAF"),
        new("stopmess_output", "$STOPMESS"),
        new("pro_act_output", "$PRO_ACT"),
        new("pro_move_output", "$PRO_MOVE"),
        new("err_to_plc_fbit", "ERR_TO_PLC_FBIT")
    ];

    private void SelectTab(string? key)
    {
        _tab = key switch
        {
            "outputs" => AutExtConfigTab.Outputs,
            "cell" => AutExtConfigTab.CellP00,
            _ => AutExtConfigTab.Inputs
        };
        NotifyAll();
    }

    private void SelectOutputGroup(string? key)
    {
        _outGroup = key switch
        {
            "program" => AutExtOutputGroup.Program,
            "position" => AutExtOutputGroup.Position,
            "mode" => AutExtOutputGroup.Mode,
            _ => AutExtOutputGroup.Start
        };
        RebuildRows();
        NotifyAll();
    }

    private void SelectField(string? key)
    {
        if (!string.IsNullOrWhiteSpace(key) && key != "chck_movena")
            SelectedFieldKey = key;
    }

    private void OnServiceChanged(object? sender, System.ComponentModel.PropertyChangedEventArgs e)
    {
        if (!IsDirty)
        {
            _draft = Service.ConfirmedPolicy;
            _editValueText = ReadFieldValue(_draft, _selectedFieldKey).ToString(CultureInfo.InvariantCulture);
            RebuildRows();
        }
        NotifyAll();
    }

    private void RebuildRows()
    {
        InputRows.Clear();
        (int No, string Term, string Kind, string Key, string Name, string Val)[] ins =
        [
            (1, "Type programno. (1=Bin, 2=BCD, 3=1-of-n)", "Var", "pgno_type", "PGNO_TYPE", _draft.PgnoType.ToString(CultureInfo.InvariantCulture)),
            (2, "Programno. reflection (0/1 · Var p193)", "Var", "reflect_prog_nr", "REFLECT_PROG_NR", _draft.ReflectProgNr.ToString(CultureInfo.InvariantCulture)),
            (3, "Bitwidth programno. (BCD: 4,8,12,16)", "Var", "pgno_length", "PGNO_LENGTH", _draft.PgnoLength.ToString(CultureInfo.InvariantCulture)),
            (4, "First bit programno. ($IN[1..4096])", "I/O", "pgno_fbit", "PGNO_FBIT", _draft.PgnoFbit.ToString(CultureInfo.InvariantCulture)),
            (5, "Parity bit (<0 odd, 0 off, >0 even)", "I/O", "pgno_parity", "PGNO_PARITY", _draft.PgnoParity.ToString(CultureInfo.InvariantCulture)),
            (6, "Programno. valid (0=EXT_START, +/-edge)", "I/O", "pgno_valid", "PGNO_VALID", _draft.PgnoValid.ToString(CultureInfo.InvariantCulture)),
            (7, "Programstart (rising edge, != 1025)", "I/O", "ext_start_input", "$EXT_START", _draft.ExtStartInput.ToString(CultureInfo.InvariantCulture)),
            (8, "Move enable (1025 blocked if CHCK=TRUE)", "I/O", "move_enable_input", "$MOVE_ENABLE", _draft.MoveEnableInput.ToString(CultureInfo.InvariantCulture)),
            (9, "Check MOVE_ENABLE ($OPTION.DAT)", "Var", "chck_movena", "$CHCK_MOVENA", _draft.ChckMovena ? "TRUE" : "FALSE"),
            (10, "Error confirmation (rising, != 1025)", "I/O", "conf_mess_input", "$CONF_MESS", _draft.ConfMessInput.ToString(CultureInfo.InvariantCulture)),
            (11, "Drives off (invers, >=20 ms low)", "I/O", "drives_off_input", "$DRIVES_OFF", _draft.DrivesOffInput.ToString(CultureInfo.InvariantCulture)),
            (12, "Drives on (>=20 ms high, != 1025)", "I/O", "drives_on_input", "$DRIVES_ON", _draft.DrivesOnInput.ToString(CultureInfo.InvariantCulture)),
            (13, "Activate interface ($IN[1025]=TRUE)", "I/O", "io_act_input", "$I_O_ACT", _draft.IoActInput.ToString(CultureInfo.InvariantCulture))
        ];
        foreach (var r in ins)
            InputRows.Add(new(r.No, r.Term, r.Kind, r.Key, r.Name, r.Val, r.Key == _selectedFieldKey));

        OutputRows.Clear();
        var outs = _outGroup switch
        {
            AutExtOutputGroup.Program => new (int, string, string, string, string)[]
            {
                (1, "Program/interrupt active at robot level", "pro_act_output", "$PRO_ACT", _draft.ProActOutput.ToString(CultureInfo.InvariantCulture)),
                (2, "Request program number (signed +/-)", "pgno_req", "PGNO_REQ", _draft.PgnoReq.ToString(CultureInfo.InvariantCulture)),
                (3, "Application program executing", "appl_run", "APPL_RUN", _draft.ApplRun.ToString(CultureInfo.InvariantCulture)),
                (4, "Synchronous axis moving", "pro_move_output", "$PRO_MOVE", _draft.ProMoveOutput.ToString(CultureInfo.InvariantCulture)),
                (5, "P00.DAT 8-bit error start ($OUT[n..n+7])", "err_to_plc_fbit", "ERR_TO_PLC_FBIT", _draft.ErrToPlcFbit.ToString(CultureInfo.InvariantCulture))
            },
            AutExtOutputGroup.Position =>
            [
                (1, "Robot in HOME position", "in_home_output", "$IN_HOME", _draft.InHomeOutput.ToString(CultureInfo.InvariantCulture)),
                (2, "Robot on programmed path (0 tol)", "on_path_output", "$ON_PATH", _draft.OnPathOutput.ToString(CultureInfo.InvariantCulture)),
                (3, "Within $NEARPATHTOL of $POS_RET", "near_posret_output", "$NEAR_POSRET", _draft.NearPosretOutput.ToString(CultureInfo.InvariantCulture))
            ],
            AutExtOutputGroup.Mode =>
            [
                (1, "Test 1 mode selected (<= 250 mm/s)", "t1_output", "$T1", _draft.T1Output.ToString(CultureInfo.InvariantCulture)),
                (2, "Test 2 mode selected", "t2_output", "$T2", _draft.T2Output.ToString(CultureInfo.InvariantCulture)),
                (3, "Automatic mode selected", "aut_output", "$AUT", _draft.AutOutput.ToString(CultureInfo.InvariantCulture)),
                (4, "Automatic External mode selected", "ext_output", "$EXT", _draft.ExtOutput.ToString(CultureInfo.InvariantCulture))
            ],
            _ =>
            [
                (1, "Control ready (read-only KRC condition)", "rc_rdy1", "$RC_RDY1", "SYS"),
                (2, "Alarm stop active (HIGH = no E-Stop)", "alarm_stop_output", "$ALARM_STOP", _draft.AlarmStopOutput.ToString(CultureInfo.InvariantCulture)),
                (3, "User safety switch closed (gate OK)", "user_saf_output", "$USER_SAF", _draft.UserSafOutput.ToString(CultureInfo.InvariantCulture)),
                (4, "Drives ready (switched ON)", "peri_rdy_output", "$PERI_RDY", _draft.PeriRdyOutput.ToString(CultureInfo.InvariantCulture)),
                (5, "Robot calibrated (mastering OK)", "rob_cal", "$ROB_CAL", "SYS"),
                (6, "Interface active (EXT & $I_O_ACT)", "io_actconf_output", "$I_O_ACTCONF", _draft.IoActconfOutput.ToString(CultureInfo.InvariantCulture)),
                (7, "Error collection (stop fault active)", "stopmess_output", "$STOPMESS", _draft.StopmessOutput.ToString(CultureInfo.InvariantCulture)),
                (8, "First bit for programno. reflection", "pgno_fbit_refl", "PGNO_FBIT_REFL", _draft.PgnoFbitRefl.ToString(CultureInfo.InvariantCulture)),
                (9, "Internal E-Stop ($ALARM_STOP_INTERN)", "int_estop", "IntEstop", "SYS (p196)")
            ]
        };
        foreach (var (no, term, key, name, val) in outs)
            OutputRows.Add(new(no, term, "I/O", key, name, val, key == _selectedFieldKey));
    }

    private static int ReadFieldValue(AutExtPolicyRecord p, string key) => key switch
    {
        "pgno_type" => p.PgnoType,
        "reflect_prog_nr" => p.ReflectProgNr,
        "pgno_length" => p.PgnoLength,
        "pgno_fbit" => p.PgnoFbit,
        "pgno_parity" => p.PgnoParity,
        "pgno_valid" => p.PgnoValid,
        "ext_start_input" => p.ExtStartInput,
        "move_enable_input" => p.MoveEnableInput,
        "conf_mess_input" => p.ConfMessInput,
        "drives_off_input" => p.DrivesOffInput,
        "drives_on_input" => p.DrivesOnInput,
        "io_act_input" => p.IoActInput,
        "pgno_fbit_refl" => p.PgnoFbitRefl,
        "pgno_req" => p.PgnoReq,
        "appl_run" => p.ApplRun,
        "peri_rdy_output" => p.PeriRdyOutput,
        "alarm_stop_output" => p.AlarmStopOutput,
        "user_saf_output" => p.UserSafOutput,
        "stopmess_output" => p.StopmessOutput,
        "pro_act_output" => p.ProActOutput,
        "pro_move_output" => p.ProMoveOutput,
        "err_to_plc_fbit" => p.ErrToPlcFbit,
        _ => p.PgnoType
    };

    private static AutExtPolicyRecord WriteFieldValue(AutExtPolicyRecord p, string key, int v) => key switch
    {
        "pgno_type" => p with { PgnoType = v },
        "reflect_prog_nr" => p with { ReflectProgNr = v },
        "pgno_length" => p with { PgnoLength = v },
        "pgno_fbit" => p with { PgnoFbit = v },
        "pgno_parity" => p with { PgnoParity = v },
        "pgno_valid" => p with { PgnoValid = v },
        "ext_start_input" => p with { ExtStartInput = v },
        "move_enable_input" => p with { MoveEnableInput = v },
        "conf_mess_input" => p with { ConfMessInput = v },
        "drives_off_input" => p with { DrivesOffInput = v },
        "drives_on_input" => p with { DrivesOnInput = v },
        "io_act_input" => p with { IoActInput = v },
        "pgno_fbit_refl" => p with { PgnoFbitRefl = v },
        "pgno_req" => p with { PgnoReq = v },
        "appl_run" => p with { ApplRun = v },
        "peri_rdy_output" => p with { PeriRdyOutput = v },
        "alarm_stop_output" => p with { AlarmStopOutput = v },
        "user_saf_output" => p with { UserSafOutput = v },
        "stopmess_output" => p with { StopmessOutput = v },
        "pro_act_output" => p with { ProActOutput = v },
        "pro_move_output" => p with { ProMoveOutput = v },
        "err_to_plc_fbit" => p with { ErrToPlcFbit = v },
        _ => p
    };
}
