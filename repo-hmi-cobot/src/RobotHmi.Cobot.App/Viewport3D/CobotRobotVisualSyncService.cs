using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using RobotHmi.Cobot.Apps;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.Shell;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Cobot.Viewport3D;

public sealed record CobotDiscoveredRobotPackage(
    string FileName, string ModelId, string RobotName, int ArmDof, int ExtDof, bool HasBaseMesh, int VisualMeshCount);

/// <summary>Sandboxed 7-STL robot package, E1 workpiece sync &amp; FZ-G1 GPU-saver UI helper for Cobot 3D viewports.</summary>
public sealed class CobotRobotVisualSyncService
{
    private readonly object _sync = new(), _opSync = new();
    private readonly AvaloniaOpenGlViewportAdapter _viewport; private readonly CobotShellHost _shellHost;
    private readonly Func<AvaloniaOpenGlViewportAdapter?>? _getCompactViewport; private readonly Action<RobotKinematicsModel3D?>? _onModelApplied;
    private RobotKinematicsModel3D? _activeModel; private IReadOnlyDictionary<string, TriangleMesh3D>? _activeMeshes;
    private string? _packagesDir, _robotYamlPath; private string _lastWarning = "";

    public CobotRobotVisualSyncService(AvaloniaOpenGlViewportAdapter viewport, CobotShellHost shellHost,
        Func<AvaloniaOpenGlViewportAdapter?>? getCompactViewport = null, Action<RobotKinematicsModel3D?>? onModelApplied = null)
    { _viewport = viewport ?? throw new ArgumentNullException(nameof(viewport)); _shellHost = shellHost ?? throw new ArgumentNullException(nameof(shellHost)); _getCompactViewport = getCompactViewport; _onModelApplied = onModelApplied; }

    public RobotKinematicsModel3D? ActiveRobotModel { get { lock (_sync) return _activeModel; } }
    public string? ActivePackagesDir { get { lock (_sync) return _packagesDir; } }
    public string? ActiveRobotYamlPath { get { lock (_sync) return _robotYamlPath; } }
    public int LoadedRobotLinkMeshCount { get { lock (_sync) return _activeMeshes?.Count ?? 0; } }
    public string LastWarning { get { lock (_sync) return _lastWarning; } }
    public bool HasAttachedE1Workpiece => _shellHost.HasAttachedPositionerWorkpiece;
    public event EventHandler<RobotKinematicsModel3D>? RobotPackageLoaded;

    internal static Button CreateRender3dToggleButton(Action onClick)
    { var b = ApplicationLauncherView.Btn("Render3dToggleBtn", "3D: ON", 76, 48, onClick, PolyScopeXTokens.SafeGreen, Brushes.White); b.Margin = new(4, 0, 0, 4); b.Padding = new(6, 2); return b; }
    internal static Border CreatePausedOverlay()
    { var pc = ApplicationLauncherView.Card(PolyScopeXTokens.MakeText("3D PAUSED (GPU SAVER · FZ-G1)", 13, Brushes.White, FontWeight.Bold), PolyScopeXTokens.FooterNavy, PolyScopeXTokens.AccentBlue);
      pc.HorizontalAlignment = HorizontalAlignment.Center; pc.VerticalAlignment = VerticalAlignment.Center; return new() { Name = "Viewport3dPausedBadge", IsHitTestVisible = false, IsVisible = false, Child = pc }; }

    public static IReadOnlyList<CobotDiscoveredRobotPackage> DiscoverRobotPackages(string packagesRootDir)
    {
        if (string.IsNullOrWhiteSpace(packagesRootDir)) throw new InvalidDataException("Packages root directory must be non-empty.");
        string tr = packagesRootDir.TrimStart();
        if (packagesRootDir.Any(c => c < 0x20 || c == 0x7F) || (tr.Length >= 2 && (tr[0] is '\\' or '/') && (tr[1] is '\\' or '/')))
            throw new UnauthorizedAccessException("Unsafe packages root directory rejected.");
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir));
        if (fullRoot.StartsWith(@"\\", StringComparison.Ordinal)) throw new UnauthorizedAccessException("UNC packages root rejected.");
        if (!Directory.Exists(fullRoot)) throw new DirectoryNotFoundException($"Packages directory not found: {fullRoot}");
        if ((File.GetAttributes(fullRoot) & FileAttributes.ReparsePoint) != 0 || new DirectoryInfo(fullRoot).LinkTarget is not null)
            throw new UnauthorizedAccessException("Symlink/reparse packages directory rejected.");
        var results = new List<CobotDiscoveredRobotPackage>();
        foreach (var full in Directory.GetFiles(fullRoot, "*.yaml", SearchOption.TopDirectoryOnly).OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal))
        {
            string fn = Path.GetFileName(full);
            try { var m = RobotPackageAndMeshLoader.LoadRobotYaml(fullRoot, fn); int cnt = (string.IsNullOrWhiteSpace(m.BaseMeshPath) ? 0 : 1) + m.Joints.Count(j => !string.IsNullOrWhiteSpace(j.VisualMeshPath));
                  results.Add(new(fn, Path.GetFileNameWithoutExtension(fn), m.Name, m.ArmDof, m.ExtDof, !string.IsNullOrWhiteSpace(m.BaseMeshPath), cnt)); }
            catch (Exception ex) when (ex is UnauthorizedAccessException or InvalidDataException or IOException or ArgumentException) { }
        }
        return results.AsReadOnly();
    }

    public IReadOnlyList<CobotDiscoveredRobotPackage> ConfigurePackagesDirectory(string packagesRootDir, string? initialRobotYaml = null)
    {
        var list = DiscoverRobotPackages(packagesRootDir); string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir));
        if (!string.IsNullOrWhiteSpace(initialRobotYaml)) _ = LoadRobotPackage(fullRoot, initialRobotYaml);
        else if (list.Count > 0) _ = LoadRobotPackage(fullRoot, list[0].FileName);
        else lock (_sync) _packagesDir = fullRoot;
        return list;
    }

    public RobotKinematicsModel3D LoadRobotPackage(string packagesRootDir, string relativeYamlPath)
    {
        var model = RobotPackageAndMeshLoader.LoadRobotYaml(packagesRootDir, relativeYamlPath);
        var homeFk = NdofKinematics3D.ComputeFk(model, NdofKinematics3D.GetHomeJointsSi(model));
        var chainIds = homeFk.JointFrames.Where(jf => jf.Role != ExternalAxisRole.Positioner).Select(jf => $"robot:joint:{jf.JointName}").ToArray();
        IReadOnlyDictionary<string, TriangleMesh3D> meshes = new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal); string warn = "";
        try { meshes = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(packagesRootDir, model); }
        catch (Exception ex) when (ex is UnauthorizedAccessException or InvalidDataException or IOException or ArgumentException) { warn = ex.Message; }
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir));
        lock (_opSync) { lock (_sync) { _activeModel = model; _activeMeshes = meshes; _packagesDir = fullRoot; _robotYamlPath = relativeYamlPath; _lastWarning = warn; }
            ApplyVisuals(_viewport, model.Name, meshes, chainIds); if (_getCompactViewport?.Invoke() is { } c) ApplyVisuals(c, model.Name, meshes, null);
            _shellHost.SetActiveRobotModel(model); _onModelApplied?.Invoke(model); }
        RobotPackageLoaded?.Invoke(this, model); return model;
    }

    public bool TryActivateModelById(string modelId)
    {
        if (string.IsNullOrWhiteSpace(modelId) || modelId.IndexOfAny(['/', '\\', '\0']) >= 0 || modelId.Contains("..", StringComparison.Ordinal)) return false;
        string? dir; lock (_sync) dir = _packagesDir;
        if (string.IsNullOrWhiteSpace(dir)) return false;
        try { var hit = DiscoverRobotPackages(dir).FirstOrDefault(p => string.Equals(p.ModelId, modelId, StringComparison.OrdinalIgnoreCase) || string.Equals(p.RobotName, modelId, StringComparison.OrdinalIgnoreCase));
              if (hit is null) return false; _ = LoadRobotPackage(dir, hit.FileName); return true; }
        catch { return false; }
    }

    public bool TryAttachWorkpieceToE1(string meshKey, TriangleMesh3D mesh, RigidTransform3d localPose, Vec3d halfExtentsMm, string nodeId = "cad:workpiece", string? tag = "workpiece")
    {
        ArgumentNullException.ThrowIfNull(mesh); if (string.IsNullOrWhiteSpace(meshKey)) return false;
        lock (_opSync) { RobotKinematicsModel3D? m; lock (_sync) m = _activeModel; if (!HasPositioner(m)) return false;
            _viewport.RegisterMesh(meshKey, mesh); _getCompactViewport?.Invoke()?.RegisterMesh(meshKey, mesh);
            return _shellHost.TrySetAttachedWorkpiece(nodeId, meshKey, localPose, halfExtentsMm, WorkpieceAttachmentFrame.PositionerFaceplate, tag); }
    }

    public void ClearAttachedWorkpiece(string nodeId = "cad:workpiece") { lock (_opSync) _shellHost.ClearAttachedWorkpiece(nodeId); }

    public void SyncCompactViewport()
    {
        if (_getCompactViewport?.Invoke() is not { } compact) return;
        RobotKinematicsModel3D? m; IReadOnlyDictionary<string, TriangleMesh3D>? meshes;
        lock (_sync) { m = _activeModel; meshes = _activeMeshes; }
        compact.RenderingSuspended = _viewport.RenderingSuspended;
        if (m is not null) ApplyVisuals(compact, m.Name, meshes, null);
    }

    private static bool HasPositioner(RobotKinematicsModel3D? m) => m is not null && (m.Positioner.Configured || m.ExtDof > m.ExtTrackCount);
    private static void ApplyVisuals(AvaloniaOpenGlViewportAdapter vp, string name, IReadOnlyDictionary<string, TriangleMesh3D>? meshes, string[]? chain)
    { vp.SetRobotVisualProfile(name); vp.SetRobotLinkMeshes(meshes); vp.SetRobotChainOrder(chain); }
}
