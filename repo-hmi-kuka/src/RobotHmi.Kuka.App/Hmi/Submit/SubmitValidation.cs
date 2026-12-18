using System.Text.RegularExpressions;

namespace RobotController.UI.Hmi.Submit;

/// <summary>
/// Pure-function validation for Submit interpreter fold editing,
/// name creation, colour normalization, and KSS 8.3 §12 safety rules.
/// </summary>
public static class SubmitValidation
{
    private static readonly (Regex Pattern, string Reason)[] ForbiddenPatterns =
    [
        (new(@"\b(PTP|PTP_REL|LIN|LIN_REL|CIRC|CIRC_REL|SPLINE|PTP_SPLINE|SPTP|SLIN|SCIRC|SPL)\b",
             RegexOptions.IgnoreCase | RegexOptions.Compiled),
         "Robot motion instructions are forbidden in SUB programs (KSS 8.3 §12.6)"),
        (new(@"\bBRAKE\b", RegexOptions.IgnoreCase | RegexOptions.Compiled),
         "BRAKE / BRAKE F statements are forbidden in SUB programs (KSS 8.3 §12.6)"),
        (new(@"\bTRIGGER\s+WHEN\b", RegexOptions.IgnoreCase | RegexOptions.Compiled),
         "TRIGGER statements are forbidden in SUB programs (KSS 8.3 §12.6)"),
        (new(@"\bRESUME\b", RegexOptions.IgnoreCase | RegexOptions.Compiled),
         "RESUME is forbidden in Submit interpreter routines (KSS 8.3 §12.6)"),
        (new(@"\bHALT\b", RegexOptions.IgnoreCase | RegexOptions.Compiled),
         "HALT is forbidden in Submit interpreter routines"),
    ];

    private static readonly Regex OvProWrite =
        new(@"\$OV_PRO\s*=", RegexOptions.Compiled);

    public static readonly string[] SubmitTemplates =
        ["Module", "Submit", "Expert Submit"];

    public static string NormalizeColor(string raw) =>
        raw.Trim().ToLowerInvariant() switch
        {
            "rot" or "red" => "Red",
            "grau" or "gray" or "grey" => "Gray",
            "gelb" or "yellow" => "Yellow",
            "grün" or "gruen" or "green" => "Green",
            _ => raw.Trim()
        };

    public static SubmitIconColor ComputeIconColor(
        SubmitState state, bool hasStartedSinceLoad,
        bool connected = true, bool fresh = true)
    {
        if (!connected || !fresh) return SubmitIconColor.Unknown;
        return state switch
        {
            SubmitState.Deselected => SubmitIconColor.Gray,
            SubmitState.Running => SubmitIconColor.Green,
            SubmitState.Error => SubmitIconColor.Red,
            SubmitState.Stopped =>
                hasStartedSinceLoad ? SubmitIconColor.Red : SubmitIconColor.Yellow,
            _ => SubmitIconColor.Gray
        };
    }

    public static string NormalizeNewlines(string text) =>
        (text ?? "").Replace("\r\n", "\n").Replace("\r", "\n");

    public static string InjectUserSections(
        string userInitBody, string userPlcBody, string defName = "SPS")
    {
        static string Fmt(string body, string indent)
        {
            var norm = NormalizeNewlines(body).TrimEnd();
            if (string.IsNullOrWhiteSpace(norm)) return "";
            return string.Join("\n",
                norm.Split('\n').Select(l => indent + l.TrimStart())) + "\n";
        }
        return
            $"DEF {defName}()\n" +
            "  ;FOLD DECLARATIONS\n" +
            "  ;ENDFOLD\n" +
            "  ;FOLD INI\n" +
            "    ;FOLD USER INIT\n" +
            Fmt(userInitBody, "      ") +
            "    ;ENDFOLD\n" +
            "  ;ENDFOLD\n" +
            "\n" +
            "  LOOP\n" +
            "    ;FOLD USER PLC\n" +
            Fmt(userPlcBody, "      ") +
            "    ;ENDFOLD\n" +
            "  ENDLOOP\n" +
            "END\n";
    }

    public static string GenerateTemplate(string kind, string moduleName = "SPS")
    {
        var clean = (moduleName ?? "SPS").Trim();
        if (kind == "Expert Submit")
            return $"DEF {clean}()\nEND\n";
        var defName = kind == "Submit" && clean != "SPS" ? clean : "SPS";
        return InjectUserSections(
            "; Initialization runs once after boot\n$FLAG[1] = FALSE",
            "; Cyclic background PLC logic\n$OUT[20] = $IN[20]",
            defName);
    }

    public static (string UserInit, string UserPlc) ExtractUserSections(string? source)
    {
        var norm = NormalizeNewlines(source ?? "");
        var s1 = StripFoldBody(norm, ";FOLD USER INIT");
        var s2 = StripFoldBody(norm, ";FOLD USER PLC");
        static string Dedent(string? raw)
        {
            if (string.IsNullOrWhiteSpace(raw)) return "";
            return string.Join("\n",
                raw.TrimEnd('\n').Split('\n')
                    .Select(l => l.StartsWith("      ", StringComparison.Ordinal)
                        ? l[6..] : l.TrimStart()));
        }
        return (s1.Ok ? Dedent(s1.Inner) : "", s2.Ok ? Dedent(s2.Inner) : "");
    }

    public static (string UserInit, string UserPlc) ExtractFoldBodies(string source) =>
        ExtractUserSections(source);

    public static ValidationResult ValidateProtectedFolds(
        string candidateSource, string mode = "T1")
    {
        var norm = NormalizeNewlines(candidateSource);
        var s1 = StripFoldBody(norm, ";FOLD USER INIT");
        if (!s1.Ok) return new(false, s1.Error);
        var s2 = StripFoldBody(s1.Stripped!, ";FOLD USER PLC");
        if (!s2.Ok) return new(false, s2.Error);

        var canonical = InjectUserSections("", "");
        var c1 = StripFoldBody(NormalizeNewlines(canonical), ";FOLD USER INIT");
        var c2 = StripFoldBody(c1.Stripped!, ";FOLD USER PLC");
        if (s2.Stripped != c2.Stripped)
            return new(false,
                "SPS.SUB edits are restricted to USER INIT and USER PLC folds; " +
                "protected skeleton modified (KSS 8.3 §12.4)");

        var combined = $"{s1.Inner}\n{s2.Inner}";
        foreach (var (pattern, reason) in ForbiddenPatterns)
            if (pattern.IsMatch(combined))
                return new(false, reason);

        if (mode is "T1" or "T2" && OvProWrite.IsMatch(combined))
            return new(false,
                "Writing $OV_PRO from Submit interpreter is forbidden in " +
                "Test modes T1/T2 (KSS 8.3 §12.6 WARNING p458)");

        return ValidationResult.Pass;
    }

    public static ValidationResult ValidateSubModuleName(
        string name, IEnumerable<string> existingNames)
    {
        var raw = (name ?? "").Trim();
        if (!Regex.IsMatch(raw, @"^[A-Za-z][A-Za-z0-9_]{0,23}$"))
            return new(false,
                "Name must be 1..24 ASCII chars, starting with a letter ([A-Za-z0-9_])");
        if (raw.Equals("SPS", StringComparison.OrdinalIgnoreCase))
            return new(false,
                "SPS.SUB is reserved in R1\\System and cannot be overwritten");
        if (existingNames.Any(n => n.Equals(raw, StringComparison.OrdinalIgnoreCase)))
            return new(false,
                $"Module '{raw}' already exists (case-insensitive collision)");
        return ValidationResult.Pass;
    }

    public static ValidationResult CheckExpertTestPermission(
        string role, string mode, bool connected = true, bool fresh = true)
    {
        if (!connected || !fresh)
            return new(false,
                "Fresh SIM IPC connection required before dispatching Submit commands");
        if (role != "Expert")
            return new(false,
                "Submit interpreter operation requires Expert user group (KSS 8.3 §12.2–12.4)");
        if (mode is not ("T1" or "T2"))
            return new(false,
                "Submit interpreter operation requires Test mode T1 or T2 (KSS 8.3 §12.2–12.3)");
        return ValidationResult.Pass;
    }

    public static string NormalizeSelectStartLabel(string raw) =>
        raw.Trim() switch
        {
            "Start/Select" => "Select/Start",
            _ => raw.Trim()
        };

    private record StripResult(
        bool Ok, string? Stripped, string? Inner, string? Error);

    private static StripResult StripFoldBody(string normSrc, string foldHeader)
    {
        var start = normSrc.IndexOf(foldHeader, StringComparison.Ordinal);
        if (start < 0)
            return new(false, null, null,
                $"Missing protected fold header '{foldHeader}' in SPS.SUB");
        var bodyStart = normSrc.IndexOf('\n', start);
        if (bodyStart < 0)
            return new(false, null, null,
                $"Malformed fold header '{foldHeader}' in SPS.SUB");
        var endPos = normSrc.IndexOf(";ENDFOLD", bodyStart + 1, StringComparison.Ordinal);
        if (endPos < 0)
            return new(false, null, null,
                $"Missing ';ENDFOLD' closing '{foldHeader}' in SPS.SUB");
        var inner = normSrc[(bodyStart + 1)..endPos];
        if (inner.Contains(";FOLD", StringComparison.Ordinal))
            return new(false, null, null,
                $"Nested ';FOLD' directives inside '{foldHeader}' are forbidden (KSS 8.3 §12.4)");
        var lineBegin = normSrc.LastIndexOf('\n', endPos);
        if (lineBegin < bodyStart) lineBegin = bodyStart;
        var stripped = normSrc[..(bodyStart + 1)] + normSrc[(lineBegin + 1)..];
        return new(true, stripped, inner, null);
    }
}
