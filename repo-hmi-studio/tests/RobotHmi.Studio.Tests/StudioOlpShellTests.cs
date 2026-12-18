using System.Diagnostics;
using System.Text;
using Avalonia.Headless.XUnit;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Olp;
using RobotHmi.Scene3D.Avalonia;
using Xunit;

namespace RobotHmi.Studio.Tests;

public sealed class StudioOlpShellTests
{
    private const string SampleAsciiStl = """
        solid bracket
          facet normal 0 0 1
            outer loop
              vertex 0 0 0
              vertex 120 0 0
              vertex 0 80 0
            endloop
          endfacet
          facet normal 0 0 1
            outer loop
              vertex 120 0 0
              vertex 120 80 0
              vertex 0 80 0
            endloop
          endfacet
        endsolid bracket
        """;

    [AvaloniaFact]
    public void StudioViewport_LoadsSandboxedStl_SwitchesCameraPresets_AndRejectsPathTraversal()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"studio_stl_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        File.WriteAllText(Path.Combine(dir, "bracket.stl"), SampleAsciiStl, Encoding.ASCII);

        using var vp = new AvaloniaScene3DViewportControl();
        var olp = new CadToSeamOlpWorkflow(viewport: vp);
        var mesh = olp.LoadWorkpieceStl(dir, "bracket.stl", "bracket_mesh");
        Assert.Equal(2, mesh.TriangleCount);
        Assert.Equal(1, vp.RegisteredMeshCount);
        Assert.Equal(1, vp.RenderedNodeCount);

        // Multi-view camera presets
        foreach (var preset in new[] { Scene3DCameraPreset.TopXY, Scene3DCameraPreset.FrontXZ, Scene3DCameraPreset.SideYZ, Scene3DCameraPreset.Perspective })
        {
            vp.SetCameraPreset(preset);
            Assert.Equal(preset, vp.CameraPreset);
        }

        // Sandbox must reject path traversal ("..")
        Assert.Throws<UnauthorizedAccessException>(() => olp.LoadWorkpieceStl(dir, "../escape.stl"));
    }

    [Fact]
    public void StudioDaemonSession_RealTcpZmtp_F058DisconnectUnder250Ms_AndStickyCia402Badge()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        Assert.True(session.Connect(mock.RepEndpoint, mock.PubEndpoint));
        Assert.Equal(IpcCodec.SchemaV11, session.NegotiatedSchemaVersion);
        Assert.Equal(StudioDaemonSession.BadgeSim, session.BackendDisplayBadge);
        Assert.Equal(SafetyBannerState.SafeReady, session.LastSafetyBanner.State);

        var sw = Stopwatch.StartNew();
        mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        var after = session.PollNow();
        sw.Stop();

        Assert.False(session.IsConnected);
        Assert.Equal(ConnectionFreshnessState.Disconnected, after.Freshness);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, session.LastSafetyBanner.State);
        Assert.True(session.LastSafetyBanner.MotionLocked);
        Assert.Equal(StudioDaemonSession.BadgeDisconnected, session.BackendDisplayBadge);
        Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Studio F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
    }
}
