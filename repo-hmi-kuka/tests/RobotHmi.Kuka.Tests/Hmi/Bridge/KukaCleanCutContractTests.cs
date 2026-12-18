using System.IO;
using System.Reflection;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Bridge;

public sealed class KukaCleanCutContractTests
{
    [Fact]
    public async Task DisconnectedBootstrapIpcClient_BlocksLegacyCncAndFailsClosed()
    {
        using var ipc = new DisconnectedBootstrapIpcClient();
        Assert.False(ipc.IsConnected);
        Assert.False(await ipc.ConnectAsync("tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556"));
        Assert.Null(await ipc.GetStatusAsync());
        Assert.Null(await ipc.GetIoStateAsync());
        Assert.Null(await ipc.BackwardStepAsync());
        await Assert.ThrowsAsync<NotSupportedException>(() => ipc.LoadGcodeProgramAsync("G01 X10"));
        await Assert.ThrowsAsync<NotSupportedException>(() => ipc.ConnectStm32Async());
        await Assert.ThrowsAsync<NotSupportedException>(() => ipc.LoadStepAsync("part.stp"));
    }

    [Fact]
    public void SessionRestoreDraft_UsesLocalizedFoundationDtosAndNeverActivates()
    {
        var draft = SessionRestoreDraft.Capture(
            [new ExternalAxisStateData { UnitId = "E1", Active = true }],
            new WorkpieceMountData { TargetUnitId = "E1", OffsetZ = 25.0 });
        Assert.False(draft.Activated);
        Assert.Contains("requires explicit review", draft.Provenance);
    }

    [Fact]
    public void KukaAppAssembly_HasZeroNetMqAndZeroViewportServiceReferences()
    {
        var appAsm = typeof(HmiShellViewModel).Assembly;
        var refs = appAsm.GetReferencedAssemblies().Select(a => a.Name ?? "").ToArray();
        Assert.DoesNotContain(refs, r => r.Contains("NetMQ", StringComparison.OrdinalIgnoreCase));
        Assert.DoesNotContain(refs, r => r.Contains("RobotHmi.MockServer", StringComparison.OrdinalIgnoreCase));
        Assert.DoesNotContain(refs, r => r.Contains("Avalonia", StringComparison.OrdinalIgnoreCase));

        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !File.Exists(Path.Combine(dir.FullName, "RobotHmi.Kuka.sln"))) dir = dir.Parent;
        Assert.NotNull(dir);
        var appCsproj = File.ReadAllText(Path.Combine(dir!.FullName, "src", "RobotHmi.Kuka.App", "RobotHmi.Kuka.App.csproj"));
        Assert.Contains("PackageReference Include=\"RobotHmi.Protocol\" Version=\"0.1.6\"", appCsproj);
        Assert.Contains("PackageReference Include=\"RobotHmi.Scene3D.Core\" Version=\"0.1.6\"", appCsproj);
        Assert.Contains("PackageReference Include=\"RobotHmi.Abstractions\" Version=\"0.1.6\"", appCsproj);
        Assert.DoesNotContain("RobotHmi.MockServer", appCsproj);
        Assert.DoesNotContain("Avalonia", appCsproj, StringComparison.OrdinalIgnoreCase);

        var testsCsproj = File.ReadAllText(Path.Combine(dir!.FullName, "tests", "RobotHmi.Kuka.Tests", "RobotHmi.Kuka.Tests.csproj"));
        Assert.Contains("PackageReference Include=\"RobotHmi.MockServer\" Version=\"0.1.6\"", testsCsproj);
        Assert.DoesNotContain("Avalonia", testsCsproj, StringComparison.OrdinalIgnoreCase);

        foreach (var file in Directory.EnumerateFiles(Path.Combine(dir!.FullName, "src"), "*.*", SearchOption.AllDirectories))
        {
            if (file.Contains($"{Path.DirectorySeparatorChar}bin{Path.DirectorySeparatorChar}") ||
                file.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}")) continue;
            var ext = Path.GetExtension(file).ToLowerInvariant();
            if (ext is not (".cs" or ".xaml" or ".csproj")) continue;
            var text = File.ReadAllText(file);
            Assert.DoesNotContain("NetMQ", text, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("Avalonia", text, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("ViewportService", text, StringComparison.Ordinal);
            Assert.DoesNotContain("EngineeringWorkspaceViewModel", text, StringComparison.Ordinal);
            Assert.DoesNotContain("EngineeringIpcAdapter", text, StringComparison.Ordinal);
            Assert.DoesNotContain("repo-core-kernel", text, StringComparison.OrdinalIgnoreCase);
        }
    }
}
