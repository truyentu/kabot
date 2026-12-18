using System.IO;

namespace RobotController.UI.Hmi.Shell;

public sealed record MeshResolutionResult(
    string? ResolvedPath,
    bool Exists,
    bool IsDownloadsPath,
    string WarningReason);

public static class EngineeringMeshResolver
{
    public static bool ContainsDownloadsSegment(string? rawPath)
    {
        if (string.IsNullOrWhiteSpace(rawPath)) return false;
        return rawPath.Contains(@"\Downloads\", StringComparison.OrdinalIgnoreCase)
            || rawPath.Contains("/Downloads/", StringComparison.OrdinalIgnoreCase);
    }

    public static MeshResolutionResult ResolvePackageMeshPath(string? packagePath, string? meshPath)
    {
        if (string.IsNullOrWhiteSpace(packagePath) || string.IsNullOrWhiteSpace(meshPath))
            return new(null, false, false, "Empty package or mesh path");

        var trimmed = meshPath.Trim();
        var isDownloads = ContainsDownloadsSegment(trimmed);
        if (isDownloads)
            return new(null, false, true, $"External Downloads mesh path rejected: '{trimmed}'");

        if (trimmed.StartsWith("package://", StringComparison.OrdinalIgnoreCase))
        {
            var rest = trimmed["package://".Length..];
            var slashIdx = rest.IndexOfAny(['/', '\\']);
            trimmed = slashIdx >= 0 ? rest[(slashIdx + 1)..] : rest;
        }

        var normalizedRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagePath)) + Path.DirectorySeparatorChar;

        if (Path.IsPathRooted(trimmed))
        {
            var fullRooted = Path.GetFullPath(trimmed);
            if (!fullRooted.StartsWith(normalizedRoot, StringComparison.OrdinalIgnoreCase))
                return new(null, false, false, $"Mesh path resolves outside package directory: '{meshPath}'");

            return File.Exists(fullRooted)
                ? new(fullRooted, true, false, string.Empty)
                : new(fullRooted, false, false, $"Mesh file not found inside package: '{meshPath}'");
        }

        var candidate = Path.GetFullPath(Path.Combine(packagePath, trimmed.Replace('/', Path.DirectorySeparatorChar)));
        if (!candidate.StartsWith(normalizedRoot, StringComparison.OrdinalIgnoreCase))
            return new(null, false, false, $"Mesh path resolves outside package directory: '{meshPath}'");

        if (File.Exists(candidate))
            return new(candidate, true, false, string.Empty);

        var fileName = Path.GetFileName(trimmed);
        if (!string.IsNullOrWhiteSpace(fileName))
        {
            var visualFallback = Path.GetFullPath(Path.Combine(packagePath, "meshes", "visual", fileName));
            if (visualFallback.StartsWith(normalizedRoot, StringComparison.OrdinalIgnoreCase) && File.Exists(visualFallback))
                return new(visualFallback, true, false, string.Empty);
        }

        return new(candidate, false, false, $"Mesh file not found inside package: '{meshPath}'");
    }

    public static MeshResolutionResult ResolveStationMeshPath(
        string? rawMeshPath, string? stationDir, string? workspaceDir, string? appBaseDir)
    {
        if (string.IsNullOrWhiteSpace(rawMeshPath))
            return new(null, false, false, "Empty station mesh path");

        var trimmed = rawMeshPath.Trim();
        var isDownloads = ContainsDownloadsSegment(trimmed);
        if (isDownloads)
            return new(null, false, true, $"External Downloads mesh path unavailable/unportable: '{trimmed}'");

        if (Path.IsPathRooted(trimmed))
        {
            var full = Path.GetFullPath(trimmed);
            return File.Exists(full)
                ? new(full, true, false, string.Empty)
                : new(null, false, false, $"Station mesh file missing: '{trimmed}'");
        }

        var normalizedRel = trimmed.Replace('/', Path.DirectorySeparatorChar);
        foreach (var root in new[] { stationDir, workspaceDir, appBaseDir })
        {
            if (string.IsNullOrWhiteSpace(root) || !Directory.Exists(root))
                continue;

            var normalizedRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(root)) + Path.DirectorySeparatorChar;
            var candidate = Path.GetFullPath(Path.Combine(root, normalizedRel));
            if (candidate.StartsWith(normalizedRoot, StringComparison.OrdinalIgnoreCase) && File.Exists(candidate))
                return new(candidate, true, false, string.Empty);
        }

        return new(null, false, false, $"Station mesh file missing: '{trimmed}'");
    }
}
