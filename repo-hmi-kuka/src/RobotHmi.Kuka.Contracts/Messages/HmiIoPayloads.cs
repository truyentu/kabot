using System.Text.Json.Serialization;

namespace RobotController.Common.Messages;

public sealed record HmiIoChannel
{
    [JsonPropertyName("index")] public int Index { get; init; } = -1;
    [JsonPropertyName("name")] public string Name { get; init; } = "";
    [JsonPropertyName("owner")] public string Owner { get; init; } = "";
}

public sealed record HmiIoSnapshot
{
    [JsonPropertyName("success")] public bool Success { get; init; }
    [JsonPropertyName("io_api")] public int Api { get; init; }
    [JsonPropertyName("simulation_only")] public bool SimulationOnly { get; init; }
    [JsonPropertyName("driver_name")] public string Driver { get; init; } = "";
    [JsonPropertyName("map_valid")] public bool MapValid { get; init; }
    [JsonPropertyName("map_revision")] public string MapRevision { get; init; } = "";
    [JsonPropertyName("io_sequence")] public long Sequence { get; init; }
    [JsonPropertyName("digital_inputs")] public int? Inputs { get; init; }
    [JsonPropertyName("digital_outputs")] public int? Outputs { get; init; }
    [JsonPropertyName("inputs")] public HmiIoChannel[] InputChannels { get; init; } = [];
    [JsonPropertyName("outputs")] public HmiIoChannel[] OutputChannels { get; init; } = [];
    [JsonPropertyName("physical_state")] public string PhysicalState { get; init; } = "";
    [JsonPropertyName("write_permitted")] public bool WritePermitted { get; init; }
    [JsonPropertyName("program_state")] public string ProgramState { get; init; } = "";
    [JsonPropertyName("process_state")] public string ProcessState { get; init; } = "";
    [JsonPropertyName("hmi_meta")] public HmiMetadata? Metadata { get; init; }
}

public sealed record HmiIoWriteRequest(
    [property: JsonPropertyName("direction")] string Direction,
    [property: JsonPropertyName("index")] int Index,
    [property: JsonPropertyName("value")] bool Value,
    [property: JsonPropertyName("source_session")] string SourceSession,
    [property: JsonPropertyName("context_revision")] long ContextRevision,
    [property: JsonPropertyName("map_revision")] string MapRevision,
    [property: JsonPropertyName("expected_io_sequence")] long ExpectedSequence);

public sealed record HmiIoWriteResponse
{
    [JsonPropertyName("success")] public bool? Success { get; init; }
    [JsonPropertyName("accepted")] public bool? Accepted { get; init; }
    [JsonPropertyName("index")] public int? Index { get; init; }
    [JsonPropertyName("value")] public bool? Value { get; init; }
    [JsonPropertyName("map_revision")] public string MapRevision { get; init; } = "";
    [JsonPropertyName("base_io_sequence")] public long BaseSequence { get; init; }
    [JsonPropertyName("error")] public string Error { get; init; } = "";
    [JsonPropertyName("hmi_meta")] public HmiMetadata? Metadata { get; init; }
}
