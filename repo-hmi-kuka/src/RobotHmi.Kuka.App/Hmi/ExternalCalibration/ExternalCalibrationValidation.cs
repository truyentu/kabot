using System.Globalization;

namespace RobotController.UI.Hmi.ExternalCalibration;

public static class ExternalCalibrationValidation
{
    public const double MaxLinearMm = 10000.0;
    public const double MaxPinMm = 5000.0;
    public const double MinPinRadialOffsetMm = 5.0;
    public const double MaxAngleDeg = 360.0;

    public static IReadOnlyList<ExternalValidationError> ValidatePoseInputs(
        string name,
        IReadOnlyList<string> xyzAbcTexts,
        bool requireName,
        out double[] pose)
    {
        pose = new double[6];
        var errs = new List<ExternalValidationError>();

        if (requireName)
        {
            var trimmed = name?.Trim() ?? "";
            if (trimmed.Length is < 1 or > 48)
                errs.Add(new("name", "Record name must be 1..48 characters"));
        }

        if (xyzAbcTexts.Count != 6)
        {
            errs.Add(new("pose", "Six numeric fields [X, Y, Z, A, B, C] are required"));
            return errs;
        }

        for (int i = 0; i < 6; i++)
        {
            var raw = xyzAbcTexts[i]?.Trim() ?? "";
            if (!double.TryParse(raw, NumberStyles.Float, CultureInfo.InvariantCulture, out var val) || !double.IsFinite(val))
            {
                errs.Add(new(i < 3 ? "pose_xyz" : "pose_abc", $"Coordinate #{i + 1} must be a finite number"));
                continue;
            }
            if (i < 3 && Math.Abs(val) > MaxLinearMm)
            {
                errs.Add(new("pose_xyz", $"Linear coordinate #{i + 1} must be within +/-10000 mm (no silent clamping)"));
            }
            else if (i >= 3 && Math.Abs(val) > MaxAngleDeg)
            {
                errs.Add(new("pose_abc", $"Angular coordinate #{i - 2} must be within +/-360 deg (no silent clamping)"));
            }
            pose[i] = val;
        }

        return errs;
    }

    public static IReadOnlyList<ExternalValidationError> ValidatePinInputs(
        string xText,
        string yText,
        string zText,
        out double[] pinMm)
    {
        pinMm = new double[3];
        var errs = new List<ExternalValidationError>();
        string[] raw = [xText, yText, zText];

        for (int i = 0; i < 3; i++)
        {
            if (!double.TryParse(raw[i]?.Trim() ?? "", NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ||
                !double.IsFinite(v) || Math.Abs(v) > MaxPinMm)
            {
                errs.Add(new("pin_mm", $"$ETx_TPINFL coordinate #{i + 1} must be finite within +/-5000 mm (no silent clamping)"));
                continue;
            }
            pinMm[i] = v;
        }

        if (errs.Count == 0)
        {
            var radial = Math.Sqrt(pinMm[0] * pinMm[0] + pinMm[1] * pinMm[1]);
            if (radial < MinPinRadialOffsetMm)
            {
                errs.Add(new("pin_mm", "Reference pin $ETx_TPINFL must be off the rotation axis (radial XY offset >= 5 mm)"));
            }
        }

        return errs;
    }

    public static IReadOnlyList<ExternalValidationError> ValidateCadMatrix(
        IReadOnlyList<string[]> cadRows,
        out double[][] cadPoints)
    {
        cadPoints = new double[4][];
        var errs = new List<ExternalValidationError>();
        if (cadRows.Count != 4)
        {
            errs.Add(new("cad_points", "Four CAD reference points (P1..P4) are required"));
            return errs;
        }

        for (int r = 0; r < 4; r++)
        {
            cadPoints[r] = new double[3];
            if (cadRows[r].Length != 3)
            {
                errs.Add(new("cad_points", $"CAD row P{r + 1} must have [X, Y, Z]"));
                continue;
            }
            for (int c = 0; c < 3; c++)
            {
                if (!double.TryParse(cadRows[r][c]?.Trim() ?? "", NumberStyles.Float, CultureInfo.InvariantCulture, out var v) ||
                    !double.IsFinite(v) || Math.Abs(v) > MaxLinearMm)
                {
                    errs.Add(new("cad_points", $"CAD P{r + 1}[{c}] must be finite within +/-10000 mm"));
                    continue;
                }
                cadPoints[r][c] = v;
            }
        }

        if (errs.Count > 0) return errs;

        double minDist = double.PositiveInfinity;
        for (int i = 0; i < 4; i++)
        {
            for (int j = i + 1; j < 4; j++)
            {
                double dx = cadPoints[j][0] - cadPoints[i][0];
                double dy = cadPoints[j][1] - cadPoints[i][1];
                double dz = cadPoints[j][2] - cadPoints[i][2];
                minDist = Math.Min(minDist, Math.Sqrt(dx * dx + dy * dy + dz * dz));
            }
        }
        if (minDist < 1.0)
        {
            errs.Add(new("cad_points", "CAD reference points P1..P4 must be distinct (>= 1 mm apart)"));
            return errs;
        }

        // Check non-collinearity across triples
        double maxCross = 0.0;
        for (int j = 1; j < 4; j++)
        {
            for (int k = j + 1; k < 4; k++)
            {
                double ax = cadPoints[j][0] - cadPoints[0][0];
                double ay = cadPoints[j][1] - cadPoints[0][1];
                double az = cadPoints[j][2] - cadPoints[0][2];
                double bx = cadPoints[k][0] - cadPoints[0][0];
                double by = cadPoints[k][1] - cadPoints[0][1];
                double bz = cadPoints[k][2] - cadPoints[0][2];
                double cx = ay * bz - az * by;
                double cy = az * bx - ax * bz;
                double cz = ax * by - ay * bx;
                maxCross = Math.Max(maxCross, Math.Sqrt(cx * cx + cy * cy + cz * cz));
            }
        }
        if (maxCross < 1.0)
        {
            errs.Add(new("cad_points", "CAD reference points P1..P4 cannot all be collinear; 3D/planar spread required"));
        }

        return errs;
    }
}
