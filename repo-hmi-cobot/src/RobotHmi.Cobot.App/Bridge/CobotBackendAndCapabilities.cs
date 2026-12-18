using System.Globalization;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Shell;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.Bridge;

/// <summary>
/// Centralized ipc/1.2 backend identity honesty formatting, fail-closed SIM gating (D1-A),
/// dynamic capability derivation (D2-A), and revocable Shell route registry for repo-hmi-cobot.
/// </summary>
public static class CobotBackendAndCapabilities
{
    public const string SdkVersionDisplay = "v0.1.6";
    public const string BadgeDisconnected = "[DISCONNECTED]", BadgeSim = "[SIM]", BadgeUnknown = "[UNKNOWN]";
    public const string BadgeUnvalidatedCia402 = "[UNVALIDATED — CiA-402]", BadgeHwCia402 = "[HW — CiA-402]";
    public const string BadgeUnvalidatedSmc606 = "[UNVALIDATED — SMC606]", BadgeHwSmc606 = "[HW — SMC606]";

    public static bool TryExtractStatusBackendIdentity(StatusSnapshotDto? status, out StatusBackendIdentityDto? identity)
    {
        identity = null;
        if (status is null) return true;
        bool hasAny = !string.IsNullOrEmpty(status.BackendKind) || !string.IsNullOrEmpty(status.DriverFamily) ||
                      !string.IsNullOrEmpty(status.ExecutionModel) || status.HardwareValidated;
        if (!hasAny) return true;
        if (string.IsNullOrWhiteSpace(status.BackendKind) || string.IsNullOrWhiteSpace(status.DriverFamily) ||
            string.IsNullOrWhiteSpace(status.ExecutionModel) ||
            !ControllerCapabilitiesCodec.IsValidBackendIdentityTuple(status.BackendKind, status.DriverFamily, status.ExecutionModel, status.HardwareValidated))
            return false;
        identity = new StatusBackendIdentityDto(status.BackendKind, status.DriverFamily, status.ExecutionModel, status.HardwareValidated);
        return true;
    }

    public static StatusBackendIdentityDto? FromCapabilities(ControllerCapabilitiesDto? caps) =>
        caps?.Backend is { } b && ControllerCapabilitiesCodec.IsValidBackendIdentityTuple(b.BackendKind, b.DriverFamily, b.ExecutionModel, b.HardwareValidated)
            ? new StatusBackendIdentityDto(b.BackendKind, b.DriverFamily, b.ExecutionModel, b.HardwareValidated)
            : null;

    public static bool AreBackendIdentitiesEqual(StatusBackendIdentityDto a, StatusBackendIdentityDto b) =>
        string.Equals(a.BackendKind, b.BackendKind, StringComparison.Ordinal) &&
        string.Equals(a.DriverFamily, b.DriverFamily, StringComparison.Ordinal) &&
        string.Equals(a.ExecutionModel, b.ExecutionModel, StringComparison.Ordinal) &&
        a.HardwareValidated == b.HardwareValidated;

    public static bool IsBackendIdentityConsistentWithCapabilities(StatusBackendIdentityDto statusIdentity, ControllerCapabilitiesDto? caps)
    {
        if (caps is null) return true;
        return FromCapabilities(caps) is { } capId && AreBackendIdentitiesEqual(statusIdentity, capId);
    }

    public static string FormatBackendBadge(StatusBackendIdentityDto? identity, string? schemaVersion, bool connected)
    {
        if (!connected) return BadgeDisconnected;
        if (identity is not null)
        {
            if (!ControllerCapabilitiesCodec.IsValidBackendIdentityTuple(identity.BackendKind, identity.DriverFamily, identity.ExecutionModel, identity.HardwareValidated))
                return BadgeUnknown;
            return identity.BackendKind switch
            {
                ControllerCapabilityConstants.BackendSimulated => identity.HardwareValidated ? BadgeUnknown : BadgeSim,
                ControllerCapabilityConstants.BackendEtherCatCia402 => identity.HardwareValidated ? BadgeHwCia402 : BadgeUnvalidatedCia402,
                ControllerCapabilityConstants.BackendSmc606Stream => identity.HardwareValidated ? BadgeHwSmc606 : BadgeUnvalidatedSmc606,
                _ => BadgeUnknown
            };
        }
        return IpcCodec.TryParseSchemaV1Minor(schemaVersion, out int minor) ? (minor >= 2 ? BadgeUnknown : BadgeSim) : BadgeUnknown;
    }

    public static bool IsNonSimHardwareBadge(string? badge) => badge is not (null or BadgeSim or BadgeDisconnected);

    /// <summary>
    /// Fail-closed D1-A gate for synthetic SIM presets (Vision6dAndBeadQaView / B22-DEBT-02):
    /// allows SIM presets ONLY when connected fresh, badge is [SIM], backend_kind is SIMULATED (or legacy v1.0/1.1),
    /// hardware_validated is false, and CiA-402 supervision is not armed/fault-latched.
    /// </summary>
    public static bool IsSimBackendAllowed(bool fresh, string? effectiveBadge, string? clientBadge, string? hostBadge, in TelemetrySnapshotV11 snap)
    {
        if (!fresh || snap.Freshness != ConnectionFreshnessState.ConnectedFresh) return false;
        if (!string.Equals(effectiveBadge, BadgeSim, StringComparison.Ordinal)) return false;
        if (IsNonSimHardwareBadge(clientBadge) || IsNonSimHardwareBadge(hostBadge)) return false;
        if (snap.Wave8 is { Cia402Armed: true } or { Cia402FaultLatched: true }) return false;
        if (!TryExtractStatusBackendIdentity(snap.Status, out var stId)) return false;
        if (stId is not null) return stId.IsSimulation && !stId.HardwareValidated;
        return IpcCodec.TryParseSchemaV1Minor(snap.SchemaVersion, out int minor) && minor < 2;
    }

    /// <summary>
    /// Derives Cobot TechPack capability tokens fail-closed from negotiated ipc/1.2 ControllerCapabilities (D2-A).
    /// Offline or ipc/1.0 returns empty; ipc/1.1 legacy returns controlled DefaultIpcV11Capabilities after verified HELLO.
    /// </summary>
    public static IReadOnlyList<string> DeriveCobotCapabilities(ControllerCapabilitiesDto? capabilities, string? schemaVersion, bool connected)
    {
        if (!connected || !IpcCodec.TryParseSchemaV1Minor(schemaVersion, out int minor) || minor < 1) return [];
        if (minor < 2) return CobotShellHost.DefaultIpcV11Capabilities;
        if (capabilities is null) return [];
        var p = capabilities.Process;
        List<string> caps = [IpcCodec.SchemaV11, IpcCodec.SchemaV12];
        if (p.HybridBurstIr) { caps.Add("skill_flow"); caps.Add("bstep"); caps.Add("machine_tending"); }
        if (p.ArcWelding) caps.Add("welding");
        if (p.BoundedAutonomy || p.LaserSeamTracking) caps.Add("vision_6d");
        return caps;
    }

    internal static void SyncWindowCapabilities(OmniCoreMainWindow window, CobotDaemonClient? client)
    {
        if (client is null) return;
        var (connected, schema, capabilities) = client.GetCapabilitiesSnapshot();
        var caps = DeriveCobotCapabilities(capabilities, connected ? schema : null, connected);
        window.TechPackLoader.SyncStandardCobotTechPacks(window.ShellHost, caps);
        window.PolyScopePanel.SyncPaletteBlocks(window.TechPackLoader.AllPaletteBlocks);
        window.ApplicationLauncher.SyncLoadedTechPacks(window.ShellHost);
    }

    internal static string FormatSystemInfoSummary(bool online, string schemaVersion, string backendBadge, int activeJoints, CobotDaemonClient? client, CobotShellHost host)
    {
        var id = online ? client?.LastBackendIdentity : null;
        var cap = online ? client?.LastCapabilities : null;
        var auth = online ? client?.ControlAuthority : null;
        string backendLine = id is not null
            ? $"Backend: {backendBadge} | {id.DriverFamily} / {id.ExecutionModel} | hw_val={(id.HardwareValidated ? "true" : "false")}"
            : $"Backend: {backendBadge}";
        string morphLine = "";
        if (cap is not null)
        {
            bool enforced = auth is { Connected: true, Supported: true } ca ? (ca.StrictMode || ca.MastershipActive) : cap.ControlAuthority.ExclusiveMastershipEnforced;
            string roleModel = enforced ? ControlAuthorityConstants.RoleModelLeaseScoped : (auth is { Connected: true, Supported: true } ? ControlAuthorityConstants.RoleModelDaemonGlobal : cap.ControlAuthority.RoleModel);
            morphLine = $"\nMorphology: {(string.IsNullOrWhiteSpace(cap.Morphology.ActiveModelId) ? "unconfigured" : cap.Morphology.ActiveModelId)} ({cap.Morphology.KinematicsFamily}, {cap.Morphology.ArmDof}+{cap.Morphology.NumExternalAxes} DOF, 5E1={cap.Morphology.Supports5DofPlusE1})"
                      + $"\nAuthority: {roleModel} (mastership={(enforced ? "true" : "false")}) | LiveArcAuth={cap.Process.LiveArcExecutionAuthorized}";
        }
        string authLine = auth is { Connected: true, Supported: true } a
            ? $"\nMastership: {(a.IsLocalHolder ? $"MASTER ({a.LocalClientId}, epoch={a.LeaseEpoch})" : a.HeldByOther ? $"HELD_BY_OTHER ({a.HolderClientId}/{a.HolderClientKind}, epoch={a.LeaseEpoch})" : a.StrictMode ? "STRICT_REQUIRED" : "COMPAT_NONE")} | policy={ControlAuthorityCodec.ToWireString(a.PolicyMode)}"
            : "";
        string packs = string.Join(", ", host.LoadedTechPacks.Select(p => $"{p.PackId}@{p.SemVer}"));
        return $"SDK: RobotHmi {SdkVersionDisplay} | IPC: {schemaVersion}\n{backendLine}{morphLine}{authLine}\n"
             + $"Joints: {(activeJoints > 0 ? activeJoints.ToString(CultureInfo.InvariantCulture) : "—")} (ADR-009: REV=deg, LIN=mm)\n"
             + $"TechPacks: {(packs.Length > 0 ? packs : "None")}\nADR-010: Pendant Runtime Only";
    }
}

/// <summary>Thread-safe IShellRouteRegistry supporting atomic pack route registration/rollback and revocation for ipc/1.2 TechPack sync.</summary>
public sealed class DynamicShellRouteRegistry : IShellRouteRegistry
{
    private readonly object _sync = new();
    private readonly Dictionary<string, ShellRouteDescriptor> _routes = new(StringComparer.Ordinal);
    private readonly Dictionary<string, List<string>> _packRoutes = new(StringComparer.Ordinal);

    public IReadOnlyList<ShellRouteDescriptor> Routes { get { lock (_sync) return [.. _routes.Values]; } }

    public void RegisterRoute(ShellRouteDescriptor descriptor)
    {
        ArgumentNullException.ThrowIfNull(descriptor);
        if (string.IsNullOrWhiteSpace(descriptor.RouteId) || string.IsNullOrWhiteSpace(descriptor.DisplayTitle))
            throw new ArgumentException("RouteId and DisplayTitle must be non-empty.", nameof(descriptor));
        lock (_sync)
            if (!_routes.TryAdd(descriptor.RouteId, descriptor))
                throw new InvalidOperationException($"Route '{descriptor.RouteId}' is already registered.");
    }

    public bool TryGetRoute(string routeId, out ShellRouteDescriptor? descriptor)
    {
        if (string.IsNullOrWhiteSpace(routeId)) { descriptor = null; return false; }
        lock (_sync) return _routes.TryGetValue(routeId, out descriptor);
    }

    internal bool UnregisterRoute(string routeId) { if (string.IsNullOrWhiteSpace(routeId)) return false; lock (_sync) return _routes.Remove(routeId); }

    internal void RegisterPackRoutes(string packId, ITechPack pack)
    {
        var cap = new CapturingShellRouteRegistry(this);
        try { pack.RegisterRoutes(cap); }
        catch { foreach (var rid in cap.RegisteredRouteIds) UnregisterRoute(rid); throw; }
        lock (_sync) _packRoutes[packId] = cap.RegisteredRouteIds;
    }

    internal IReadOnlyList<string> UnregisterPackRoutes(string packId)
    {
        lock (_sync)
        {
            if (!_packRoutes.Remove(packId, out var rids)) return [];
            foreach (var rid in rids) _routes.Remove(rid);
            return rids;
        }
    }
}

internal sealed class CapturingShellRouteRegistry(DynamicShellRouteRegistry inner) : IShellRouteRegistry
{
    public List<string> RegisteredRouteIds { get; } = [];
    public IReadOnlyList<ShellRouteDescriptor> Routes => inner.Routes;
    public void RegisterRoute(ShellRouteDescriptor descriptor) { inner.RegisterRoute(descriptor); RegisteredRouteIds.Add(descriptor.RouteId); }
    public bool TryGetRoute(string routeId, out ShellRouteDescriptor? descriptor) => inner.TryGetRoute(routeId, out descriptor);
}
