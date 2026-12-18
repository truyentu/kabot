using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Text.Json;
using Avalonia.Headless.XUnit;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using Xunit;

namespace RobotHmi.Cobot.Tests;

public sealed class CobotStandaloneLaunchTests
{
    [Fact]
    public void CobotLaunchOptions_Parse_SupportsLoopbackIpv6AllowLanAndFailsClosedOnBadEndpoints()
    {
        var empty = CobotLaunchOptions.Parse([]);
        Assert.Null(empty.RepEndpoint);
        Assert.Null(empty.PubEndpoint);
        Assert.False(empty.AllowLan);
        Assert.False(empty.HasDaemonEndpoints);

        var loopback = CobotLaunchOptions.Parse(["--rep", "tcp://127.0.0.1:5555", "--pub=tcp://localhost:5556"]);
        Assert.Equal("tcp://127.0.0.1:5555", loopback.RepEndpoint);
        Assert.Equal("tcp://localhost:5556", loopback.PubEndpoint);
        Assert.False(loopback.AllowLan);
        Assert.True(loopback.HasDaemonEndpoints);

        var ipv6Loop = CobotLaunchOptions.Parse(["--rep=tcp://[::1]:5555", "--pub=tcp://[::1]:5556"]);
        Assert.True(ipv6Loop.HasDaemonEndpoints);

        var lanOk = CobotLaunchOptions.Parse(["--rep=tcp://192.168.10.20:5555", "--pub", "tcp://192.168.10.20:5556", "--allow-lan"]);
        Assert.True(lanOk.AllowLan);
        Assert.True(lanOk.HasDaemonEndpoints);

        var lanFlagVal = CobotLaunchOptions.Parse(["--rep=tcp://10.0.0.5:5555", "--pub=tcp://10.0.0.5:5556", "--allow-lan=true"]);
        Assert.True(lanFlagVal.AllowLan);

        // Fail-closed negative cases: half-pair, equal ports (incl. IPv4 vs IPv4-mapped IPv6), LAN without --allow-lan,
        // wildcards/broadcast, bad scheme/case/trailing-slash/delimiters/zone/ports, duplicates, unknown flags
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep", "tcp://127.0.0.1:5555"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--pub", "tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555", "--pub=tcp://127.0.0.1:5555"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555", "--pub=tcp://[::ffff:127.0.0.1]:5555"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://192.168.10.20:5555", "--pub=tcp://192.168.10.20:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://[::ffff:192.168.10.20]:5555", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://192.168.10.20:5555", "--pub=tcp://192.168.10.20:5556", "--allow-lan=false"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://0.0.0.0:5555", "--pub=tcp://127.0.0.1:5556", "--allow-lan"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://[::]:5555", "--pub=tcp://127.0.0.1:5556", "--allow-lan"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://[::ffff:0.0.0.0]:5555", "--pub=tcp://127.0.0.1:5556", "--allow-lan"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://255.255.255.255:5555", "--pub=tcp://127.0.0.1:5556", "--allow-lan"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://[::ffff:255.255.255.255]:5555", "--pub=tcp://127.0.0.1:5556", "--allow-lan"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://*:5555", "--pub=tcp://127.0.0.1:5556", "--allow-lan"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=http://127.0.0.1:5555", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=TCP://127.0.0.1:5555", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555/", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555/extra", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555?", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555#", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://@127.0.0.1:5555", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://[::1%25eth0]:5555", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:0", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:65536", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555", "--rep=tcp://127.0.0.1:5557", "--pub=tcp://127.0.0.1:5556"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--rep=tcp://127.0.0.1:5555", "--pub=tcp://127.0.0.1:5556", "--pub=tcp://127.0.0.1:5557"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--allow-lan", "--allow-lan=true"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--unknown-flag"]));
        Assert.Throws<ArgumentException>(() => CobotLaunchOptions.Parse(["--allow-lan=maybe"]));
    }

    [Fact]
    public void Program_HeadlessSmoke_NonLive_VerifiesExitCodes0_2_And3()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        Assert.Equal(0, Program.Main(["--headless-smoke"]));
        Assert.Equal(0, Program.Main(["--headless-smoke", "--rep", mock.RepEndpoint, "--pub", mock.PubEndpoint]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep", "tcp://192.168.1.50:5555", "--pub", "tcp://192.168.1.50:5556"]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep", "tcp://127.0.0.1:5555/", "--pub", "tcp://127.0.0.1:5556"]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep", "TCP://127.0.0.1:5555", "--pub", "tcp://127.0.0.1:5556"]));

        int closedPort1 = GetUnusedLoopbackPort(), closedPort2 = GetUnusedLoopbackPort();
        if (closedPort2 == closedPort1) closedPort2 = closedPort1 + 1;
        Assert.Equal(3, Program.Main(["--headless-smoke", "--rep", $"tcp://127.0.0.1:{closedPort1}", "--pub", $"tcp://127.0.0.1:{closedPort2}"]));
    }

    [AvaloniaFact]
    public async Task App_CreateStandaloneDesktopSession_OfflineByDefault_CancelClosingKeepsAlive_ExplicitCliConnect_AndRealDispose()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        // 1. Default standalone launch stays fail-closed OFFLINE yet wires CobotDaemonClient for Hamburger Reconnect
        var (winDefault, clientDefault, cleanupDefault) = App.CreateStandaloneDesktopSession();
        try
        {
            winDefault.Show();
            Dispatcher.UIThread.RunJobs();
            Assert.NotNull(winDefault.StudioJobBridge);
            Assert.Empty(winDefault.ShellHost.LoadedTechPacks); // D2-A fail-closed: 0 capability-gated TechPacks while offline
            Assert.False(clientDefault.IsConnected);
            Assert.Equal(SafetyBannerGuard.UnknownDisconnectedBanner, winDefault.DisplayedSafetyBanner);
            Assert.True(App.ApplyLaunchOptionsSafe(winDefault, CobotLaunchOptions.Empty, out string emptyErr), emptyErr);
            Assert.False(clientDefault.IsConnected);

            // Programmatically constructed non-loopback options without AllowLan MUST fail closed in ApplyLaunchOptionsSafe
            Assert.False(App.ApplyLaunchOptionsSafe(winDefault,
                new CobotLaunchOptions(null, null, "tcp://192.168.1.99:5555", "tcp://192.168.1.99:5556", AllowLan: false), out string lanErr));
            Assert.NotEmpty(lanErr);
            Assert.False(clientDefault.IsConnected);

            // User triggers Reconnect via HeaderBar (Hamburger -> Reconnect Daemon) -> ipc/1.2 dynamically loads 3 standard TechPacks
            Assert.True(winDefault.TryReconnectDaemon(mock.RepEndpoint, mock.PubEndpoint));
            Dispatcher.UIThread.RunJobs();
            Assert.True(clientDefault.IsConnected);
            Assert.Equal("ipc/1.2", clientDefault.NegotiatedSchemaVersion);
            Assert.Equal(3, winDefault.ShellHost.LoadedTechPacks.Count);
            Assert.Equal(SafetyBannerState.SafeReady, clientDefault.LastSafetyBanner.State);
            await winDefault.StudioJobView.RefreshAsync();
            Dispatcher.UIThread.RunJobs();
            Assert.DoesNotContain("Daemon client unavailable", winDefault.StudioJobView.Notice, StringComparison.Ordinal);

            // Cancelled Closing event MUST NOT disconnect or dispose clientDefault
            bool cancelOnce = true;
            winDefault.Closing += (_, e) => { if (cancelOnce) { cancelOnce = false; e.Cancel = true; } };
            winDefault.Close();
            Dispatcher.UIThread.RunJobs();
            Assert.True(clientDefault.IsConnected);
        }
        finally
        {
            winDefault.Close();
            cleanupDefault();
        }
        Assert.False(clientDefault.IsConnected);
        Assert.False(clientDefault.Connect(mock.RepEndpoint, mock.PubEndpoint)); // proves actual Dispose(), not merely Disconnect()

        // 2. Explicit --rep + --pub launch connects live, populates HeaderBar endpoints, and closes with idempotent Dispose()
        var cliOpt = CobotLaunchOptions.Parse(["--rep", mock.RepEndpoint, "--pub", mock.PubEndpoint]);
        var (winCli, clientCli, cleanupCli) = App.CreateStandaloneDesktopSession();
        try
        {
            winCli.Show();
            Assert.True(App.ApplyLaunchOptionsSafe(winCli, cliOpt, out string cliErr), cliErr);
            Dispatcher.UIThread.RunJobs();
            Assert.True(clientCli.IsConnected);
            Assert.Equal(mock.RepEndpoint, winCli.HeaderBar.RepEndpoint);
            Assert.Equal(mock.PubEndpoint, winCli.HeaderBar.PubEndpoint);
            Assert.Equal(SafetyBannerState.SafeReady, clientCli.LastSafetyBanner.State);
        }
        finally
        {
            winCli.Close();
            cleanupCli();
            cleanupCli();
        }
        Assert.False(clientCli.IsConnected);
        Assert.False(clientCli.Connect(mock.RepEndpoint, mock.PubEndpoint));
    }

    [AvaloniaFact]
    [Trait("Category", "Live3ProcessE2E")]
    public void LiveDaemon_HeadlessSmoke_AndStandaloneDesktopSession_ConnectToRealDaemon()
    {
        if (!string.Equals(Environment.GetEnvironmentVariable("ROBOTHMI_E2E_REQUIRE_LIVE"), "1", StringComparison.Ordinal))
            return;

        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string fixturesDir = Environment.GetEnvironmentVariable("ROBOTHMI_FIXTURES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(Directory.Exists(fixturesDir), $"ROBOTHMI_FIXTURES_DIR not found: {fixturesDir}");

        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep", "tcp://192.168.1.50:5555", "--pub", "tcp://192.168.1.50:5556"]));
        Assert.Equal(2, Program.Main(["--headless-smoke", "--rep", "tcp://127.0.0.1:5555"]));

        string runRoot = Path.Combine(Path.GetTempPath(), $"cobot_cli_live_{Guid.NewGuid():N}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"), dataDir = Path.Combine(runRoot, "data");
        Directory.CreateDirectory(jobsDir); Directory.CreateDirectory(toolsDir); Directory.CreateDirectory(dataDir);
        string readyFile = Path.Combine(runRoot, "ready.json"), stopFile = Path.Combine(runRoot, "stop.flag");

        Process? proc = null;
        int pid = 0;
        try
        {
            proc = Process.Start(new ProcessStartInfo(daemonExe)
            {
                UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true,
                Arguments = $"--rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"{fixturesDir}\" --jobs-dir \"{jobsDir}\" --tools-dir \"{toolsDir}\" --data-root \"{dataDir}\" --initial-model robot_package_e2_valid --ready-file \"{readyFile}\" --stop-file \"{stopFile}\" --cycle-sleep-us 100 --max-runtime-ms 180000"
            })!;
            pid = proc.Id;
            var errTask = proc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyField(readyFile, proc, errTask, "rep_endpoint", 10000);
            string pubEp = WaitReadyField(readyFile, proc, errTask, "pub_endpoint", 10000);

            Assert.Equal(0, Program.Main(["--headless-smoke", "--rep", repEp, "--pub", pubEp]));

            // Also verify standalone desktop session connects live to the exact same C++ daemon via ApplyLaunchOptionsSafe
            var cliOpt = CobotLaunchOptions.Parse(["--rep", repEp, "--pub", pubEp]);
            var (win, client, cleanup) = App.CreateStandaloneDesktopSession();
            try
            {
                win.Show();
                Assert.True(App.ApplyLaunchOptionsSafe(win, cliOpt, out string err), err);
                Dispatcher.UIThread.RunJobs();
                Assert.True(client.IsConnected);
                Assert.Equal("ipc/1.2", client.NegotiatedSchemaVersion);
                Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
                Assert.False(client.HardwareValidated);
                Assert.NotNull(client.LastCapabilities);
                Assert.Equal(3, win.ShellHost.LoadedTechPacks.Count);
            }
            finally
            {
                win.Close();
                cleanup();
            }
            Assert.False(client.IsConnected);
            Assert.False(client.Connect(repEp, pubEp));
        }
        finally
        {
            if (proc is not null)
            {
                try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop"); if (!proc.WaitForExit(2000)) { proc.Kill(true); proc.WaitForExit(2000); } } } catch { }
                proc.Dispose();
            }
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }

        int alive = 0;
        try { using var check = Process.GetProcessById(pid); if (!check.HasExited && check.ProcessName.Contains("robotcontroller_daemon", StringComparison.OrdinalIgnoreCase)) alive = 1; } catch { }
        Assert.Equal(0, alive);
    }

    private static int GetUnusedLoopbackPort()
    {
        using var l = new TcpListener(IPAddress.Loopback, 0);
        l.Start();
        int port = ((IPEndPoint)l.LocalEndpoint).Port;
        l.Stop();
        return port;
    }

    private static string WaitReadyField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited {proc.ExitCode}: {(errTask.Wait(500) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try
                {
                    using var doc = JsonDocument.Parse(File.ReadAllText(readyFile));
                    if (doc.RootElement.TryGetProperty(field, out var prop) && prop.GetString() is { Length: > 0 } val) return val;
                }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for {field}");
    }
}
