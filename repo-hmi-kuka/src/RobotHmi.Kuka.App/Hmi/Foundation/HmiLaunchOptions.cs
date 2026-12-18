using System.IO;
using System.Net;

namespace RobotController.UI.Hmi.Foundation;

public sealed record HmiLaunchOptions(HmiMode Mode, HmiBackendKind Backend, string Workspace,
    string RequestAddress, string SubscribeAddress, string? PackagesDir = null, string? RobotYaml = null, bool AllowLan = false)
{
    private static readonly string[] KnownKeys = ["--hmi", "--hmi-backend", "--hmi-workspace", "--hmi-request", "--hmi-subscribe", "--packages-dir", "--robot-yaml", "--allow-lan"];
    public static string DefaultApprovedWorkspace =>
        Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "HmiRuntimeWorkspace"));

    public static HmiLaunchOptions Parse(string[] args)
    {
        ArgumentNullException.ThrowIfNull(args);
        var values = new Dictionary<string, string>(StringComparer.Ordinal);
        for (int i = 0; i < args.Length; i++)
        {
            var arg = args[i] ?? "";
            if (arg == "--allow-lan") { if (!values.TryAdd(arg, "true")) throw new ArgumentException("Duplicate HMI option: --allow-lan"); continue; }
            var parts = arg.Split('=', 2);
            var (key, val) = parts.Length == 2 ? (parts[0], parts[1])
                : arg is "--packages-dir" or "--robot-yaml" && i + 1 < args.Length && !args[i + 1].StartsWith("--", StringComparison.Ordinal) ? (arg, args[++i])
                : throw new ArgumentException($"Unknown, empty or duplicate HMI option: {parts[0]}");
            if (!KnownKeys.Contains(key) || string.IsNullOrWhiteSpace(val) || !values.TryAdd(key, val))
                throw new ArgumentException($"Unknown, empty or duplicate HMI option: {key}");
        }
        var mode = values.GetValueOrDefault("--hmi", "approved") switch
        {
            "approved" => HmiMode.Approved, "legacy" => HmiMode.Legacy,
            _ => throw new ArgumentException("--hmi must be approved or legacy")
        };
        var backendName = values.GetValueOrDefault("--hmi-backend");
        if (mode == HmiMode.Legacy && values.Keys.Any(k => k != "--hmi"))
            throw new ArgumentException("--hmi=legacy cannot be combined with Approved HMI backend, workspace, package, or endpoint flags");

        var backend = (backendName ?? "core-sim") switch
        {
            "core-sim" => HmiBackendKind.CoreSim, "feature-sim" => HmiBackendKind.FeatureSim,
            _ => throw new ArgumentException("Supported backends are core-sim and feature-sim")
        };

        var fullWorkspace = "";
        if (mode == HmiMode.Approved)
        {
            var workspace = values.GetValueOrDefault("--hmi-workspace", DefaultApprovedWorkspace);
            if (!Path.IsPathFullyQualified(workspace))
                throw new ArgumentException("Approved HMI requires an absolute isolated --hmi-workspace path");
            fullWorkspace = Path.GetFullPath(workspace)
                .TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar);
            var legacyVirtualRoot = Path.DirectorySeparatorChar + Path.Combine("Assets", "VirtualRoot");
            if (fullWorkspace.EndsWith(legacyVirtualRoot, StringComparison.OrdinalIgnoreCase))
                throw new ArgumentException("Approved HMI workspace must be isolated from Legacy Assets/VirtualRoot");
        }

        bool allowLan = values.GetValueOrDefault("--allow-lan", "false").ToLowerInvariant() switch
        { "true" or "1" => true, "false" or "0" => false, _ => throw new ArgumentException("--allow-lan must be true/false or 1/0") };
        string? pkgDir = null, robotYaml = null;
        if (values.TryGetValue("--packages-dir", out var rawPkg))
        {
            if (HasUnsafe(rawPkg) || !Path.IsPathFullyQualified(rawPkg)) throw new ArgumentException("--packages-dir must be an absolute non-UNC path");
            pkgDir = Path.TrimEndingDirectorySeparator(Path.GetFullPath(rawPkg));
            if (IsUnc(pkgDir)) throw new ArgumentException("UNC --packages-dir is forbidden");
        }
        if (values.TryGetValue("--robot-yaml", out var rawYaml))
        {
            if (HasUnsafe(rawYaml) || rawYaml.Split(['/', '\\']).Any(s => s == "..") || !rawYaml.EndsWith(".yaml", StringComparison.OrdinalIgnoreCase))
                throw new ArgumentException("--robot-yaml must be a valid .yaml path without traversal");
            if (Path.IsPathFullyQualified(rawYaml))
            {
                string fullYaml = Path.GetFullPath(rawYaml), yamlDir = Path.TrimEndingDirectorySeparator(Path.GetDirectoryName(fullYaml) ?? "");
                if (IsUnc(fullYaml) || (pkgDir is not null && !string.Equals(pkgDir, yamlDir, StringComparison.OrdinalIgnoreCase)))
                    throw new ArgumentException("Invalid or conflicting rooted --robot-yaml");
                pkgDir ??= yamlDir; robotYaml = Path.GetFileName(fullYaml);
            }
            else if (Path.IsPathRooted(rawYaml) || rawYaml.Contains(':')) throw new ArgumentException("Invalid --robot-yaml path");
            else robotYaml = rawYaml.Trim();
        }
        var request = values.GetValueOrDefault("--hmi-request", "tcp://127.0.0.1:5555");
        var subscribe = values.GetValueOrDefault("--hmi-subscribe", "tcp://127.0.0.1:5556");
        ValidateEndpoint(request, allowLan); ValidateEndpoint(subscribe, allowLan);
        if (request == subscribe) throw new ArgumentException("REQ and SUB endpoints must differ");
        return new(mode, backend, fullWorkspace, request, subscribe, pkgDir, robotYaml, allowLan);
    }

    private static bool HasUnsafe(string p) => p.Any(c => c < 0x20 || c == 0x7F) || IsUnc(p.TrimStart());
    private static bool IsUnc(string p) => p.Length >= 2 && (p[0] is '\\' or '/') && (p[1] is '\\' or '/');
    private static void ValidateEndpoint(string address, bool allowLan)
    {
        if (!Uri.TryCreate(address, UriKind.Absolute, out var uri) || uri.Scheme != "tcp" || uri.Port is < 1 or > 65535 ||
            uri.UserInfo.Length != 0 || uri.Query.Length != 0 || uri.Fragment.Length != 0 || uri.AbsolutePath is not ("" or "/") ||
            string.IsNullOrWhiteSpace(uri.Host) || uri.Host.Contains('*'))
            throw new ArgumentException("SIM endpoints must be explicit tcp addresses with a valid port");
        string host = uri.Host.Trim('[', ']');
        if (IPAddress.TryParse(host, out var ip))
        {
            if (ip.Equals(IPAddress.Any) || ip.Equals(IPAddress.IPv6Any) || ip.Equals(IPAddress.Broadcast) || (!allowLan && !IPAddress.IsLoopback(ip)))
                throw new ArgumentException("SIM endpoints must be explicit tcp loopback addresses unless --allow-lan");
        }
        else if (!allowLan && !string.Equals(host, "localhost", StringComparison.OrdinalIgnoreCase))
            throw new ArgumentException("SIM endpoints must be explicit tcp loopback addresses unless --allow-lan");
    }
}
