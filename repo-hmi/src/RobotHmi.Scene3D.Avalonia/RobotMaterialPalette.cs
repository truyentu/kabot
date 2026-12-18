using System.Numerics;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Scene3D.Avalonia;

public enum RobotVisualBrand { Generic, YaskawaMotoman, Kuka }

/// <summary>Clean-room industrial Blinn-Phong material palette for robot STL links, bases, wrists, ghost previews, and overlays.</summary>
public static class RobotMaterialPalette
{
    public static readonly Vector3 GhostArmColor = new(0.22f, 0.86f, 0.96f);
    public static readonly Vector3 GhostTcpColor = new(1.00f, 0.72f, 0.16f);

    public static RobotVisualBrand ResolveBrand(string? name) =>
        name?.Trim() is not { Length: > 0 } s ? RobotVisualBrand.Generic :
        (s.Contains("yaskawa", StringComparison.OrdinalIgnoreCase) || s.Contains("motoman", StringComparison.OrdinalIgnoreCase)) ? RobotVisualBrand.YaskawaMotoman :
        (s.Contains("kuka", StringComparison.OrdinalIgnoreCase) || (s.Length >= 3 && s.StartsWith("kr", StringComparison.OrdinalIgnoreCase) && char.IsAsciiDigit(s[2]))) ? RobotVisualBrand.Kuka :
        RobotVisualBrand.Generic;

    public static Vector3 ResolveNodeColor(SceneNodeSnapshot node, string? robotModelName, bool highlighted, bool violation)
    {
        ArgumentNullException.ThrowIfNull(node);
        if (violation) return new(1f, 0.15f, 0.15f);
        if (highlighted) return new(1f, 0.85f, 0.10f);
        if (node.Kind != SceneNodeKind.RobotLink)
            return node.Kind switch
            {
                SceneNodeKind.PoseEnvelope => new(0.15f, 0.90f, 0.95f),
                SceneNodeKind.WeldSeam => new(1.0f, 0.45f, 0.10f),
                SceneNodeKind.CustomMesh => new(0.72f, 0.78f, 0.84f),
                SceneNodeKind.WorkspaceZone => new(0.95f, 0.30f, 0.30f),
                SceneNodeKind.PositionerLink => new(0.38f, 0.47f, 0.52f),
                _ => new(0.28f, 0.72f, 0.96f)
            };

        var b = ResolveBrand(robotModelName);
        string k = string.IsNullOrWhiteSpace(node.Tag) ? (node.NodeId ?? "") : node.Tag;
        if (string.Equals(node.NodeId, "robot:base", StringComparison.Ordinal))
            return b == RobotVisualBrand.Kuka ? new(0.16f, 0.19f, 0.23f) : b == RobotVisualBrand.YaskawaMotoman ? new(0.20f, 0.24f, 0.29f) : new(0.23f, 0.30f, 0.34f);
        if (b != RobotVisualBrand.Generic && (k.EndsWith("_6_t", StringComparison.OrdinalIgnoreCase) || k.EndsWith("_a6", StringComparison.OrdinalIgnoreCase) || k.EndsWith("_6", StringComparison.OrdinalIgnoreCase) || string.Equals(k, "j6", StringComparison.OrdinalIgnoreCase)))
            return b == RobotVisualBrand.Kuka ? new(0.23f, 0.27f, 0.32f) : new(0.24f, 0.28f, 0.34f);
        return b == RobotVisualBrand.YaskawaMotoman ? new(0.12f, 0.36f, 0.68f) : b == RobotVisualBrand.Kuka ? new(0.95f, 0.40f, 0.10f) : new(0.92f, 0.42f, 0.05f);
    }

    public static Vector3 ResolveGhostNodeColor(SceneNodeSnapshot node)
    {
        ArgumentNullException.ThrowIfNull(node);
        return node.Kind == SceneNodeKind.Tcp ? GhostTcpColor : GhostArmColor;
    }
}
