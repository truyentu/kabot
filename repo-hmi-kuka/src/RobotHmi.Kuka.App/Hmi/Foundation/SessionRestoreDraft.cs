using System.Text.Json;

namespace RobotController.UI.Hmi.Foundation;

public sealed class ExternalAxisStateData
{
    public string UnitId { get; set; } = "";
    public bool Active { get; set; }
}

public sealed class WorkpieceMountData
{
    public string StepFilePath { get; set; } = "";
    public string MountMode { get; set; } = "BottomCenter";
    public string TargetUnitId { get; set; } = "";
    public double OffsetX { get; set; }
    public double OffsetY { get; set; }
    public double OffsetZ { get; set; }
    public double OffsetRx { get; set; }
    public double OffsetRy { get; set; }
    public double OffsetRz { get; set; }
}

/// <summary>Desired station data only. Owning this snapshot never grants activation.</summary>
public sealed record SessionRestoreDraft(JsonElement Desired, string Provenance)
{
    public bool Activated => false;

    public static SessionRestoreDraft Capture(IEnumerable<ExternalAxisStateData>? units, WorkpieceMountData? workpiece) =>
        new(JsonSerializer.SerializeToElement(new { units = units?.ToArray() ?? [], workpiece }), "saved station.json; requires explicit review and Apply");
}
