using System.Globalization;
using System.Net;
using System.Net.Sockets;
using Avalonia;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot;

public sealed record CobotLaunchOptions(
    string? PackagesDir,
    string? RobotYamlPath,
    string? RepEndpoint = null,
    string? PubEndpoint = null,
    bool AllowLan = false)
{
    public static readonly CobotLaunchOptions Empty = new(null, null);
    public bool HasDaemonEndpoints => !string.IsNullOrWhiteSpace(RepEndpoint) && !string.IsNullOrWhiteSpace(PubEndpoint);

    public void ValidateEndpointsOrThrow()
    {
        bool hasRep = !string.IsNullOrWhiteSpace(RepEndpoint), hasPub = !string.IsNullOrWhiteSpace(PubEndpoint);
        if (hasRep != hasPub) throw new ArgumentException("--rep and --pub must be specified together.");
        if (!hasRep) return;
        var (repHost, repPort) = ValidateEndpoint(RepEndpoint!, AllowLan, "--rep");
        var (pubHost, pubPort) = ValidateEndpoint(PubEndpoint!, AllowLan, "--pub");
        if (string.Equals(repHost, pubHost, StringComparison.OrdinalIgnoreCase) && repPort == pubPort)
            throw new ArgumentException("REQ (--rep) and SUB (--pub) endpoints must differ.");
    }

    public static CobotLaunchOptions Parse(string[] args)
    {
        ArgumentNullException.ThrowIfNull(args);
        string? pkg = null, yaml = null, rep = null, pub = null;
        bool? allowLan = null;
        for (int i = 0; i < args.Length; i++)
        {
            string? a = args[i];
            if (a is null || string.Equals(a, "--headless-smoke", StringComparison.OrdinalIgnoreCase)) continue;
            if (string.Equals(a, "--allow-lan", StringComparison.OrdinalIgnoreCase))
            { if (allowLan is not null) throw new ArgumentException("Duplicate option: --allow-lan."); allowLan = true; continue; }
            if (a.StartsWith("--allow-lan=", StringComparison.OrdinalIgnoreCase))
            {
                if (allowLan is not null) throw new ArgumentException("Duplicate option: --allow-lan.");
                allowLan = a["--allow-lan=".Length..].ToLowerInvariant() switch
                { "true" or "1" => true, "false" or "0" => false, _ => throw new ArgumentException("--allow-lan must be true/false or 1/0.") };
                continue;
            }
            if (TryReadValue(args, ref i, "--packages-dir", out var pv)) { SetOnce(ref pkg, pv, "--packages-dir"); continue; }
            if (TryReadValue(args, ref i, "--robot-yaml", out var yv)) { SetOnce(ref yaml, yv, "--robot-yaml"); continue; }
            if (TryReadValue(args, ref i, "--rep", out var rv)) { SetOnce(ref rep, rv, "--rep"); continue; }
            if (TryReadValue(args, ref i, "--pub", out var uv)) { SetOnce(ref pub, uv, "--pub"); continue; }
            throw new ArgumentException($"Unknown or malformed Cobot CLI option: {a}");
        }
        if (!string.IsNullOrWhiteSpace(yaml) && string.IsNullOrWhiteSpace(pkg))
            throw new ArgumentException("--robot-yaml requires --packages-dir.");
        var opt = new CobotLaunchOptions(pkg, yaml, rep, pub, allowLan ?? false);
        opt.ValidateEndpointsOrThrow();
        return opt;
    }

    private static bool TryReadValue(string[] args, ref int i, string key, out string val)
    {
        string a = args[i];
        if (a.StartsWith(key + "=", StringComparison.OrdinalIgnoreCase))
        {
            val = a[(key.Length + 1)..];
            return !string.IsNullOrWhiteSpace(val) ? true : throw new ArgumentException($"Missing value for {key}.");
        }
        if (string.Equals(a, key, StringComparison.OrdinalIgnoreCase))
        {
            string? next = i + 1 < args.Length ? args[i + 1] : null;
            if (string.IsNullOrWhiteSpace(next) || next.StartsWith("--", StringComparison.Ordinal))
                throw new ArgumentException($"Missing value for {key}.");
            i++; val = next; return true;
        }
        val = ""; return false;
    }

    private static void SetOnce(ref string? slot, string value, string key)
    { if (slot is not null) throw new ArgumentException($"Duplicate option: {key}."); slot = value; }

    private static (string CanonicalHost, int Port) ValidateEndpoint(string address, bool allowLan, string optName)
    {
        if (!address.StartsWith("tcp://", StringComparison.Ordinal) || address.Any(c => c <= 0x20 || c == 0x7F))
            throw new ArgumentException($"{optName} must start with lowercase tcp:// without whitespace or control chars.");
        string rest = address[6..];
        if (rest.IndexOfAny(['/', '?', '#', '@', '%', '*']) >= 0)
            throw new ArgumentException($"{optName} must be an explicit tcp://host:port address without path, query, fragment, userinfo, zone, or wildcard.");
        int colon = rest.LastIndexOf(':');
        if (colon <= 0 || colon >= rest.Length - 1)
            throw new ArgumentException($"{optName} must specify an explicit :port.");
        string hostPart = rest[..colon], portPart = rest[(colon + 1)..];
        if (!portPart.All(char.IsAsciiDigit) || !int.TryParse(portPart, NumberStyles.None, CultureInfo.InvariantCulture, out int port) || port is < 1 or > 65535)
            throw new ArgumentException($"{optName} port must be in 1..65535.");
        if (!Uri.TryCreate(address, UriKind.Absolute, out var uri) || uri.Port != port || string.IsNullOrWhiteSpace(uri.Host))
            throw new ArgumentException($"{optName} is not a valid tcp://host:port URI.");

        string host;
        if (hostPart.StartsWith('[') || hostPart.EndsWith(']'))
        {
            if (!hostPart.StartsWith('[') || !hostPart.EndsWith(']') || hostPart.Length <= 2)
                throw new ArgumentException($"{optName} malformed bracketed IPv6 host.");
            host = hostPart[1..^1];
            if (!IPAddress.TryParse(host, out var v6) || v6.AddressFamily != AddressFamily.InterNetworkV6)
                throw new ArgumentException($"{optName} bracketed host must be a valid IPv6 literal.");
        }
        else
        {
            if (hostPart.IndexOfAny(['[', ']', ':']) >= 0)
                throw new ArgumentException($"{optName} invalid unbracketed host.");
            host = hostPart;
        }

        if (IPAddress.TryParse(host, out var rawIp))
        {
            var ip = rawIp.IsIPv4MappedToIPv6 ? rawIp.MapToIPv4() : rawIp;
            if (ip.Equals(IPAddress.Any) || ip.Equals(IPAddress.IPv6Any) || ip.Equals(IPAddress.Broadcast))
                throw new ArgumentException($"{optName} wildcard or broadcast IP is forbidden.");
            if (!allowLan && !IPAddress.IsLoopback(ip))
                throw new ArgumentException($"{optName} must be a loopback address unless --allow-lan is enabled.");
            return (ip.ToString(), port);
        }
        if (!allowLan && !string.Equals(host, "localhost", StringComparison.OrdinalIgnoreCase))
            throw new ArgumentException($"{optName} must be localhost/loopback unless --allow-lan is enabled.");
        return (host.ToLowerInvariant(), port);
    }
}

public static class Program
{
    [STAThread]
    public static int Main(string[] args)
    {
        if (args.Any(a => string.Equals(a, "--headless-smoke", StringComparison.OrdinalIgnoreCase)))
            return RunHeadlessSmoke(args);
        try { App.LaunchOptions = CobotLaunchOptions.Parse(args); }
        catch (ArgumentException ex) { Console.Error.WriteLine($"[COBOT_CLI_ERROR] {ex.Message}"); return 2; }

        BuildAvaloniaApp().StartWithClassicDesktopLifetime(args);
        return 0;
    }

    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<App>()
            .UsePlatformDetect()
            .LogToTrace();

    private static int RunHeadlessSmoke(string[] args)
    {
        CobotLaunchOptions opt;
        try { opt = CobotLaunchOptions.Parse(args); }
        catch (ArgumentException ex) { Console.Error.WriteLine($"[COBOT_CLI_ERROR] {ex.Message}"); return 2; }

        var host = new CobotShellHost();
        if (host.RouteRegistry.Routes.Count < 6 || !host.LastSafetyBanner.MotionLocked)
            return 2;

        if (opt.HasDaemonEndpoints)
        {
            using var client = new CobotDaemonClient(SafetyBannerGuard.MaxDisconnectReactionMs);
            if (!client.Connect(opt.RepEndpoint!, opt.PubEndpoint!)) return 3;
            var snap = client.PollNow();
            if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh) return 4;
            Console.WriteLine($"[COBOT_HEADLESS_SMOKE_PASS] schema={client.NegotiatedSchemaVersion} mode={snap.OperatingMode} routes={host.RouteRegistry.Routes.Count} backend={client.BackendDisplayBadge} hw_val={client.HardwareValidated}");
            return 0;
        }

        Console.WriteLine($"[COBOT_HEADLESS_SMOKE_PASS] offline routes={host.RouteRegistry.Routes.Count} banner={host.LastSafetyBanner.State}");
        return 0;
    }
}
