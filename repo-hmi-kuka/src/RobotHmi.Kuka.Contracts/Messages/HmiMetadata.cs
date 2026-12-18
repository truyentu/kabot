using System.Text.Json.Serialization;

namespace RobotController.Common.Messages;

public sealed record HmiMetadata
{
    [JsonPropertyName("schema")] public int Schema { get; init; }
    [JsonPropertyName("source_session")] public string SourceSession { get; init; } = "";
    [JsonPropertyName("source_seq")] public long SourceSequence { get; init; }
    [JsonPropertyName("context_revision")] public long ContextRevision { get; init; }
    [JsonPropertyName("capability_revision")] public long CapabilityRevision { get; init; }
    [JsonPropertyName("quality")] public string Quality { get; init; } = "UNKNOWN";
    [JsonPropertyName("sample_monotonic_ms")] public long SampleMonotonicMs { get; init; }
    [JsonPropertyName("protocol_major")] public int? ProtocolMajor { get; init; }
    [JsonPropertyName("protocol_minor")] public int? ProtocolMinor { get; init; }

    public bool IsValid => Schema == 1 && !string.IsNullOrWhiteSpace(SourceSession) &&
        SourceSequence > 0 && ContextRevision >= 0 && CapabilityRevision > 0 &&
        SampleMonotonicMs >= 0 && Quality == "VALID";
}
