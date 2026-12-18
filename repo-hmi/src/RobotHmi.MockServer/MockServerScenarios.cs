namespace RobotHmi.MockServer;

public enum MockFaultScenario
{ None = 0, StaleTelemetry = 1, SuddenDisconnect = 2, ZoneViolation = 3, BeadReject = 4, Stop2PathBrake = 5, AutExtSafeStop = 6, PerceptionOfflineF068 = 7, EstopActive = 8, DriveFault = 9 }

public sealed record MockServerOptions(
    string InitialModelId = "robot_package_e2_valid", string InitialTcpId = "welding_torch",
    int ActiveJoints = 6, int ArmDof = 6, ushort JointKindMask11 = 0,
    bool StartHomed = true, bool StartConfigured = true, int StaleDelayMs = 700,
    bool EnablePubHeartbeat = false, int PubHeartbeatIntervalMs = 50,
    string BackendKind = "SIMULATED", bool AllowSeamOffset = false,
    bool RequireMastership = false, uint DefaultMastershipTtlMs = 2000u);

public sealed class MockFaultInjector
{
    private readonly object _sync = new();
    private MockFaultScenario _active = MockFaultScenario.None;
    private bool _dropConnections, _freezeTelemetry;
    private int _staleDelayMs;
    public MockFaultScenario ActiveScenario { get { lock (_sync) return _active; } }
    public bool DropConnections { get { lock (_sync) return _dropConnections; } }
    public bool FreezeTelemetry { get { lock (_sync) return _freezeTelemetry; } }
    public int StaleDelayMs { get { lock (_sync) return _staleDelayMs; } }
    public event Action<MockFaultScenario>? ScenarioChanged;
    public void Inject(MockFaultScenario scenario, int staleDelayMs = 700)
    {
        lock (_sync)
        {
            _active = scenario; _dropConnections = scenario == MockFaultScenario.SuddenDisconnect;
            _freezeTelemetry = scenario == MockFaultScenario.StaleTelemetry;
            _staleDelayMs = scenario == MockFaultScenario.StaleTelemetry ? Math.Max(0, staleDelayMs) : 0;
        }
        ScenarioChanged?.Invoke(scenario);
    }
    public void Clear() => Inject(MockFaultScenario.None, 0);
}
