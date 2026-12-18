using System.Globalization;
using System.Text;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed partial class PendantViewModel
{
    private volatile int _activeJointCount = 6, _activeArmDof = 6;
    private volatile ushort _jointKindMask11;
    private double[] _jointRaw11 = new double[11], _jointVelRaw11 = new double[11];
    private double[] _jointDisplay11 = new double[11], _jointVelDisplay11 = new double[11];

    private ushort EffectiveJointKindMask11
    {
        get
        {
            ushort m = _jointKindMask11;
            if (ExternalAxesState is { } ex)
            {
                int armDof = _hasValidJointPose ? Math.Clamp(_activeArmDof, 3, 7) : 6;
                for (int k = 0; k < ex.Axes.Count && armDof + k < 11; k++)
                    if (ex.Axes[k].Type == "prismatic") m |= (ushort)(1 << (armDof + k));
            }
            return m;
        }
    }

    public int ActiveJointCount => IsTelemetryFresh && _configured
        ? Math.Clamp(Math.Max(_activeJointCount, (_hasValidJointPose ? _activeArmDof : 6) + ExternalAxisCount), 3, 11)
        : 6;
    public int ActiveArmDof => IsTelemetryFresh && _configured ? _activeArmDof : 6;
    public ushort JointKindMask11 => IsTelemetryFresh && _configured ? EffectiveJointKindMask11 : (ushort)0;
    public bool HasMixedPrismaticJoints => JointKindMask11 != 0;
    public double[] JointRaw11 => (double[])Volatile.Read(ref _jointRaw11).Clone();
    public double[] JointVelRaw11 => (double[])Volatile.Read(ref _jointVelRaw11).Clone();
    public double[] JointDisplayValues11 => (double[])Volatile.Read(ref _jointDisplay11).Clone();
    public double[] JointDisplayVelocities11 => (double[])Volatile.Read(ref _jointVelDisplay11).Clone();

    public bool IsJointPrismatic(int jointIdx)
    {
        if (jointIdx is < 0 or >= 11) return false;
        if (((_jointKindMask11 >> jointIdx) & 1) != 0) return true;
        int armDof = _hasValidJointPose ? Math.Clamp(_activeArmDof, 3, 7) : 6;
        int extIdx = jointIdx - armDof;
        return ExternalAxesState is { } ex && extIdx >= 0 && extIdx < ex.Axes.Count && ex.Axes[extIdx].Type == "prismatic";
    }

    public string GetJointUnitLabel(int jointIdx) => IsJointPrismatic(jointIdx) ? "mm" : "deg";
    public string GetJointVelocityUnitLabel(int jointIdx) => IsJointPrismatic(jointIdx) ? "mm/s" : "deg/s";

    public string JointHeaderTitle
    {
        get
        {
            if (!HasValidJointPose) return "6-AXIS JOINT TELEMETRY (deg | deg/s)";
            int n = ActiveJointCount;
            ushort mask = EffectiveJointKindMask11;
            return n == 6 && mask == 0
                ? "6-AXIS JOINT TELEMETRY (deg | deg/s)"
                : $"{n}-AXIS MIXED JOINT TELEMETRY ({(mask != 0 ? "mm / deg" : "deg")})";
        }
    }

    public string FormatNdofJointReadout()
    {
        if (!HasValidJointPose) return "J1..J6: --- (TELEMETRY UNKNOWN / UNCONFIGURED)";
        int armDof = Math.Clamp(_activeArmDof, 3, 7);
        var ex = ExternalAxesState;
        int n = Math.Clamp(Math.Max(_activeJointCount, armDof + (ex?.Axes.Count ?? 0)), 3, 11);
        ushort mask = EffectiveJointKindMask11;
        double[] qDisp = Volatile.Read(ref _jointDisplay11), qdDisp = Volatile.Read(ref _jointVelDisplay11);
        var sb = new StringBuilder(320);
        for (int i = 0; i < n; i++)
        {
            bool pris = ((mask >> i) & 1) != 0;
            double qp = qDisp[i], qv = qdDisp[i];
            int extIdx = i - armDof;
            if (i >= _activeJointCount && ex is not null && extIdx >= 0 && extIdx < ex.Axes.Count)
            {
                qp = pris ? ex.Axes[extIdx].QMm : ex.Axes[extIdx].QDeg;
                qv = pris ? HmiUnits.MetersToMm(ex.Axes[extIdx].QdRadS) : HmiUnits.RadToDeg(ex.Axes[extIdx].QdRadS);
            }
            string uPos = pris ? "mm " : "deg";
            string uVel = pris ? "mm/s" : "deg/s";
            sb.AppendFormat(CultureInfo.InvariantCulture, "J{0}: {1,8:F2} {2} | {3,7:F2} {4}{5}",
                i + 1, qp, uPos, qv, uVel, i + 1 < n ? "\n" : "");
        }
        return sb.ToString();
    }

    public bool PressMixedJointJog(int jointIdx, double stepDisplayUnit, double t1Scale = 0.10)
    {
        if (IsWeldFaultLatched) { NotifyAll(); return false; }
        int armDof = _hasValidJointPose ? Math.Clamp(_activeArmDof, 3, 7) : 6;
        int totalJoints = Math.Clamp(Math.Max(_activeJointCount, armDof + ExternalAxisCount), 3, 11);
        armDof = Math.Min(armDof, totalJoints);
        if (jointIdx < 0 || jointIdx >= totalJoints) { NotifyAll(); return false; }
        bool isPris = IsJointPrismatic(jointIdx);
        bool ok = false;
        if (jointIdx < armDof)
        {
            ok = !_extJogActive && !_coordJogActive &&
                 _jog.TryBeginMixedJointJog(jointIdx, totalJoints, isPris, stepDisplayUnit, t1Scale, CurrentGate());
        }
        else
        {
            double maxStep = isPris ? JogDeadmanCoordinator.MaxCartesianStepMm : JogDeadmanCoordinator.MaxJointStepDeg;
            if (!_jog.IsJogActive && !_coordJogActive && double.IsFinite(stepDisplayUnit) && stepDisplayUnit != 0.0 &&
                Math.Abs(stepDisplayUnit) <= maxStep && double.IsFinite(t1Scale) && t1Scale > 0.0 && t1Scale <= JogDeadmanCoordinator.MaxManualT1Scale)
            {
                double wireDelta = isPris ? HmiUnits.MmToMeters(stepDisplayUnit) : HmiUnits.DegToRad(stepDisplayUnit);
                lock (_extJogSync)
                {
                    long now = _nowMs();
                    if (!_extJogActive && !_coordJogActive && !_jog.IsJogActive && now >= 0 && CurrentGate().PermitsNewJog(_jog.DeadmanPosition) &&
                        SendRaw("JOG_JOINT", new JsonObject { ["joint_idx"] = jointIdx, ["delta_rad"] = wireDelta, ["speed_scale"] = t1Scale }) is { IsOk: true })
                    { _extJogActive = true; _lastExtKeepaliveMs = now; ok = true; }
                }
            }
        }
        NotifyAll();
        return ok;
    }

    private void ResetNdofState()
    {
        _activeJointCount = 6;
        _activeArmDof = 6;
        _jointKindMask11 = 0;
        Volatile.Write(ref _jointRaw11, new double[11]);
        Volatile.Write(ref _jointVelRaw11, new double[11]);
        Volatile.Write(ref _jointDisplay11, new double[11]);
        Volatile.Write(ref _jointVelDisplay11, new double[11]);
    }

    private bool ApplyNdofJointPose(JointPositionsDto jp)
    {
        int actJ = Math.Clamp(jp.ActiveJoints, 3, 11);
        int armDof = Math.Clamp(jp.ArmDof, 3, Math.Min(7, actJ));
        ushort mask = jp.JointKindMask11, effMask = mask;
        if (ExternalAxesState is { } ex)
            for (int k = 0; k < ex.Axes.Count && armDof + k < actJ; k++)
                if (ex.Axes[k].Type == "prismatic") effMask |= (ushort)(1 << (armDof + k));
        double[] srcQ11 = jp.Q11 ?? new double[11], srcQd11 = jp.Qd11 ?? new double[11];
        if (jp.Q11 is null) for (int i = 0; i < Math.Min(6, actJ); i++) srcQ11[i] = jp.QRad[i];
        if (jp.Qd11 is null) for (int i = 0; i < Math.Min(6, actJ); i++) srcQd11[i] = jp.QdRadS[i];

        var q6Disp = new double[6]; var qv6Disp = new double[6];
        var raw11 = new double[11]; var rawV11 = new double[11];
        var disp11 = new double[11]; var dispV11 = new double[11];
        var xyz = (double[])jp.TcpXyzMm.Clone(); var rpy = new double[3];

        for (int i = 0; i < actJ; i++)
        {
            raw11[i] = srcQ11[i];
            rawV11[i] = srcQd11[i];
            bool pris = ((effMask >> i) & 1) != 0;
            disp11[i] = pris ? HmiUnits.MetersToMm(srcQ11[i]) : HmiUnits.RadToDeg(srcQ11[i]);
            dispV11[i] = pris ? HmiUnits.MetersToMm(srcQd11[i]) : HmiUnits.RadToDeg(srcQd11[i]);
            if (i < 6) { q6Disp[i] = disp11[i]; qv6Disp[i] = dispV11[i]; }
        }
        for (int i = 0; i < 3; i++) rpy[i] = HmiUnits.RadToDeg(jp.TcpRpyRad[i]);

        _activeJointCount = actJ;
        _activeArmDof = armDof;
        _jointKindMask11 = mask;
        Volatile.Write(ref _jointRaw11, raw11);
        Volatile.Write(ref _jointVelRaw11, rawV11);
        Volatile.Write(ref _jointDisplay11, disp11);
        Volatile.Write(ref _jointVelDisplay11, dispV11);
        Volatile.Write(ref _jointDeg, q6Disp);
        Volatile.Write(ref _jointVelDegS, qv6Disp);
        Volatile.Write(ref _tcpXyzMm, xyz);
        Volatile.Write(ref _tcpRpyDeg, rpy);
        _activeTcpId = jp.TcpId;
        _activeFrameId = jp.FrameId;
        return true;
    }
}
