using System.IO;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Viewport3D;

public sealed record KukaDiscoveredRobotPackage(
    string FileName, string ModelId, string RobotName, string Brand,
    int ArmDof, int ExtDof, bool HasPositioner, bool HasBaseMesh, int VisualMeshCount);

public sealed class KukaRobotVisualSyncService
{
    private readonly object _sync = new(), _opSync = new();
    private readonly Action<RobotKinematicsModel3D?>? _onModelApplied;
    private HelixScene3DViewportAdapter? _viewport;
    private IReadOnlyList<KukaDiscoveredRobotPackage> _catalog = [];
    private RobotKinematicsModel3D? _activeModel;
    private IReadOnlyDictionary<string, TriangleMesh3D>? _activeMeshes;
    private string? _packagesDir, _robotYamlFile;
    private string _activeModelId = "", _lastFailedModelId = "", _lastWarning = "";
    private int _appliedRevision;
    private bool _stlVisualsEnabled = true;

    public KukaRobotVisualSyncService(Action<RobotKinematicsModel3D?>? onModelApplied = null) => _onModelApplied = onModelApplied;

    public RobotKinematicsModel3D? ActiveRobotModel { get { lock (_sync) return _activeModel; } }
    public IReadOnlyList<KukaDiscoveredRobotPackage> DiscoveredPackages { get { lock (_sync) return _catalog; } }
    public string? ActivePackagesDir { get { lock (_sync) return _packagesDir; } }
    public string? ActiveRobotYamlFile { get { lock (_sync) return _robotYamlFile; } }
    public string ActiveModelId { get { lock (_sync) return _activeModelId; } }
    public int AppliedRevision { get { lock (_sync) return _appliedRevision; } }
    public bool StlVisualsEnabled { get { lock (_sync) return _stlVisualsEnabled; } }
    public int LoadedRobotLinkMeshCount { get { lock (_sync) return _stlVisualsEnabled ? (_activeMeshes?.Count ?? 0) : 0; } }
    public string LastWarning { get { lock (_sync) return _lastWarning; } }
    public event EventHandler<RobotKinematicsModel3D>? RobotPackageLoaded;

    public void AttachViewport(HelixScene3DViewportAdapter? viewport)
    {
        lock (_opSync)
        {
            RobotKinematicsModel3D? m; IReadOnlyDictionary<string, TriangleMesh3D>? meshes; bool stl;
            lock (_sync) { _viewport = viewport; m = _activeModel; meshes = _activeMeshes; stl = _stlVisualsEnabled; }
            if (viewport is not null && m is not null) PushToViewport(viewport, m.Name, stl ? meshes : null);
        }
    }

    public void SetStlVisualsEnabled(bool enabled)
    {
        lock (_opSync)
        {
            HelixScene3DViewportAdapter? vp; RobotKinematicsModel3D? m; IReadOnlyDictionary<string, TriangleMesh3D>? meshes;
            lock (_sync) { _stlVisualsEnabled = enabled; vp = _viewport; m = _activeModel; meshes = _activeMeshes; }
            if (vp is not null && m is not null) PushToViewport(vp, m.Name, enabled ? meshes : null);
        }
    }

    public IReadOnlyList<KukaDiscoveredRobotPackage> RefreshCatalog()
    {
        string? dir; lock (_sync) dir = _packagesDir;
        if (string.IsNullOrWhiteSpace(dir) || !Directory.Exists(dir)) return [];
        var list = DiscoverRobotPackages(dir);
        lock (_sync) { _catalog = list; _lastFailedModelId = ""; }
        return list;
    }

    public static IReadOnlyList<KukaDiscoveredRobotPackage> DiscoverRobotPackages(string packagesRootDir)
    {
        if (string.IsNullOrWhiteSpace(packagesRootDir)) throw new InvalidDataException("Packages directory must be non-empty.");
        string tr = packagesRootDir.TrimStart();
        if (packagesRootDir.Any(c => c < 0x20 || c == 0x7F) || (tr.Length >= 2 && (tr[0] is '\\' or '/') && (tr[1] is '\\' or '/')))
            throw new UnauthorizedAccessException("Unsafe or UNC packages directory rejected.");
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir));
        if (fullRoot.StartsWith(@"\\", StringComparison.Ordinal)) throw new UnauthorizedAccessException("UNC packages root rejected.");
        if (!Directory.Exists(fullRoot)) throw new DirectoryNotFoundException($"Packages directory not found: {fullRoot}");
        if ((File.GetAttributes(fullRoot) & FileAttributes.ReparsePoint) != 0 || new DirectoryInfo(fullRoot).LinkTarget is not null)
            throw new UnauthorizedAccessException("Symlink or junction packages directory rejected.");
        var results = new List<KukaDiscoveredRobotPackage>();
        foreach (var full in Directory.GetFiles(fullRoot, "*.yaml", SearchOption.TopDirectoryOnly).OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal))
        {
            string fn = Path.GetFileName(full);
            try
            {
                var m = RobotPackageAndMeshLoader.LoadRobotYaml(fullRoot, fn);
                int cnt = (string.IsNullOrWhiteSpace(m.BaseMeshPath) ? 0 : 1) + m.Joints.Count(j => !string.IsNullOrWhiteSpace(j.VisualMeshPath));
                results.Add(new(fn, Path.GetFileNameWithoutExtension(fn), m.Name, InferBrand(m.Name, fn), m.ArmDof, m.ExtDof, m.Positioner.Configured || m.ExtDof > m.ExtTrackCount, !string.IsNullOrWhiteSpace(m.BaseMeshPath), cnt));
            }
            catch (Exception ex) when (ex is UnauthorizedAccessException or InvalidDataException or IOException or ArgumentException) { }
        }
        return results.AsReadOnly();
    }

    public IReadOnlyList<KukaDiscoveredRobotPackage> ConfigurePackagesDirectory(string packagesRootDir, string? initialRobotYaml = null)
    {
        var list = DiscoverRobotPackages(packagesRootDir);
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir));
        lock (_sync) { _packagesDir = fullRoot; _catalog = list; _lastFailedModelId = ""; }
        if (!string.IsNullOrWhiteSpace(initialRobotYaml)) _ = LoadRobotPackage(fullRoot, initialRobotYaml);
        else if (list.Count > 0)
        {
            var preferred = list.FirstOrDefault(p => string.Equals(p.ModelId, "kuka_kr10r1420", StringComparison.OrdinalIgnoreCase)) ?? list[0];
            _ = LoadRobotPackage(fullRoot, preferred.FileName);
        }
        return list;
    }

    public RobotKinematicsModel3D LoadRobotPackage(string packagesRootDir, string relativeYamlPath)
    {
        Monitor.Enter(_opSync);
        try
        {
        var model = RobotPackageAndMeshLoader.LoadRobotYaml(packagesRootDir, relativeYamlPath);
        IReadOnlyDictionary<string, TriangleMesh3D> meshes = new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal);
        string warn = "";
        try { meshes = RobotPackageAndMeshLoader.LoadRobotVisualMeshes(packagesRootDir, model); }
        catch (Exception ex) when (ex is UnauthorizedAccessException or InvalidDataException or IOException or ArgumentException) { warn = ex.Message; }
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(packagesRootDir));
        HelixScene3DViewportAdapter? vp; bool stl;
        lock (_sync)
        {
            _packagesDir = fullRoot; _robotYamlFile = relativeYamlPath; _activeModelId = Path.GetFileNameWithoutExtension(relativeYamlPath);
            _lastFailedModelId = ""; _activeModel = model; _activeMeshes = meshes; _lastWarning = warn; _appliedRevision++; vp = _viewport; stl = _stlVisualsEnabled;
        }
        if (vp is not null) PushToViewport(vp, model.Name, stl ? meshes : null);
        _onModelApplied?.Invoke(model); RobotPackageLoaded?.Invoke(this, model);
        return model;
        }
        finally { Monitor.Exit(_opSync); }
    }

    public bool TryActivateModelById(string modelId)
    {
        if (string.IsNullOrWhiteSpace(modelId) || modelId.IndexOfAny(['/', '\\', '\0']) >= 0 || modelId.Contains("..", StringComparison.Ordinal)) return false;
        string? dir; string curId, curName, lastFail; IReadOnlyList<KukaDiscoveredRobotPackage> cat;
        lock (_sync) { dir = _packagesDir; curId = _activeModelId; curName = _activeModel?.Name ?? ""; lastFail = _lastFailedModelId; cat = _catalog; }
        if (string.IsNullOrWhiteSpace(dir)) return false;
        if (string.Equals(curId, modelId, StringComparison.OrdinalIgnoreCase) || string.Equals(curName, modelId, StringComparison.OrdinalIgnoreCase)) return true;
        if (string.Equals(lastFail, modelId, StringComparison.OrdinalIgnoreCase)) return false;
        try
        {
            var hit = cat.FirstOrDefault(p => string.Equals(p.ModelId, modelId, StringComparison.OrdinalIgnoreCase) || string.Equals(p.RobotName, modelId, StringComparison.OrdinalIgnoreCase));
            if (hit is null)
            {
                var list = DiscoverRobotPackages(dir); lock (_sync) _catalog = list;
                hit = list.FirstOrDefault(p => string.Equals(p.ModelId, modelId, StringComparison.OrdinalIgnoreCase) || string.Equals(p.RobotName, modelId, StringComparison.OrdinalIgnoreCase));
            }
            if (hit is null) { lock (_sync) _lastFailedModelId = modelId; return false; }
            _ = LoadRobotPackage(dir, hit.FileName); return true;
        }
        catch { lock (_sync) _lastFailedModelId = modelId; return false; }
    }

    private static string InferBrand(string name, string fn) =>
        $"{name} {fn}".Contains("kuka", StringComparison.OrdinalIgnoreCase) || fn.StartsWith("kr", StringComparison.OrdinalIgnoreCase) ? "KUKA" :
        $"{name} {fn}".Contains("yaskawa", StringComparison.OrdinalIgnoreCase) || $"{name} {fn}".Contains("motoman", StringComparison.OrdinalIgnoreCase) ? "Yaskawa" : "Industrial N-DOF";

    private static void PushToViewport(HelixScene3DViewportAdapter vp, string modelName, IReadOnlyDictionary<string, TriangleMesh3D>? meshes)
    {
        void Apply() { vp.SetRobotVisualProfile(modelName); vp.SetRobotLinkMeshes(meshes); }
        if (vp.Viewport.Dispatcher.CheckAccess()) Apply(); else vp.Viewport.Dispatcher.Invoke(Apply);
    }
}
