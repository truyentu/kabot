namespace RobotController.Common.Messages;

public static class ProtocolVersionInfo
{
    public const string UiVersion = "1.0.0";
    public const string ProtocolVersion = "1.0";
    public const int ExpectedProtocolMajor = 1;
    public const int ProtocolMinor = 0;

    public static bool TryParseMajorMinor(string? text, out int major, out int minor)
    {
        major = -1;
        minor = -1;
        if (string.IsNullOrWhiteSpace(text)) return false;
        var parts = text.Split('.');
        if (parts.Length != 2) return false;
        return int.TryParse(parts[0], out major) && int.TryParse(parts[1], out minor) &&
               major >= 0 && minor >= 0;
    }

    public static (bool Compatible, string? Error) ValidateStatusCompatibility(StatusPayload? status)
    {
        if (status == null) return (false, "Missing status payload");
        int? observedMajor = status.ProtocolMajor;
        if (status.ProtocolVersion is not null)
        {
            if (!TryParseMajorMinor(status.ProtocolVersion, out var parsedMaj, out _))
                return (false, $"Malformed Core IPC protocol version '{status.ProtocolVersion}'; disconnected");
            if (observedMajor.HasValue && observedMajor.Value != parsedMaj)
                return (false, $"Contradictory Core IPC protocol fields ({status.ProtocolVersion} vs major {observedMajor.Value}); disconnected");
            observedMajor = parsedMaj;
        }
        if (status.HmiMeta?.ProtocolMajor is int metaMaj)
        {
            if (observedMajor.HasValue && observedMajor.Value != metaMaj)
                return (false, $"Contradictory status vs hmi_meta protocol major ({observedMajor.Value} vs {metaMaj}); disconnected");
            observedMajor = metaMaj;
        }
        if (observedMajor.HasValue && observedMajor.Value != ExpectedProtocolMajor)
        {
            return (false, $"Incompatible Core IPC protocol major v{observedMajor.Value} (expected v{ExpectedProtocolMajor}); disconnected");
        }
        return (true, null);
    }
}
