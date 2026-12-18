using RobotController.UI.Hmi.Foundation;
using System.IO;

namespace RobotController.Tests.Hmi.Foundation;

public class HmiLaunchOptionsTests
{
    [Fact]
    public void DefaultSelectsApprovedCoreSimWithIsolatedWorkspaceAndDoesNotConnect()
    {
        var zeroArg = HmiLaunchOptions.Parse([]);
        Assert.Equal(HmiMode.Approved, zeroArg.Mode);
        Assert.Equal(HmiBackendKind.CoreSim, zeroArg.Backend);
        Assert.True(Path.IsPathFullyQualified(zeroArg.Workspace));
        Assert.DoesNotContain(Path.Combine("Assets", "VirtualRoot"), zeroArg.Workspace, StringComparison.OrdinalIgnoreCase);
        Assert.Equal("tcp://127.0.0.1:5555", zeroArg.RequestAddress);
        Assert.Equal("tcp://127.0.0.1:5556", zeroArg.SubscribeAddress);

        var explicitApproved = HmiLaunchOptions.Parse(["--hmi=approved"]);
        Assert.Equal(HmiMode.Approved, explicitApproved.Mode);
        Assert.Equal(HmiBackendKind.CoreSim, explicitApproved.Backend);
        Assert.Equal(zeroArg.Workspace, explicitApproved.Workspace);
    }

    [Fact]
    public void LegacyFallbackRemainsExplicitAndRejectsApprovedOnlyFlags()
    {
        var legacy = HmiLaunchOptions.Parse(["--hmi=legacy"]);
        Assert.Equal(HmiMode.Legacy, legacy.Mode);

        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi=legacy", "--hmi-backend=core-sim"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi=legacy", "--hmi-workspace=C:/Temp/HmiTest"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi=legacy", "--hmi-request=tcp://127.0.0.1:5555"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi=legacy", "--hmi-subscribe=tcp://127.0.0.1:5556"]));
    }

    [Theory]
    [InlineData("core-sim", HmiBackendKind.CoreSim)]
    [InlineData("feature-sim", HmiBackendKind.FeatureSim)]
    public void ApprovedBackendIsExplicitAndImmutable(string backend, HmiBackendKind expected)
    {
        var options = HmiLaunchOptions.Parse(["--hmi=approved", $"--hmi-backend={backend}", "--hmi-workspace=C:/Temp/HmiTest"]);
        Assert.Equal(HmiMode.Approved, options.Mode);
        Assert.Equal(expected, options.Backend);
        Assert.True(Path.IsPathFullyQualified(options.Workspace));
    }

    [Theory]
    [InlineData("--hmi=other")]
    [InlineData("--hmi-backend=hardware")]
    [InlineData("--hmi-request=tcp://192.168.0.10:5555")]
    [InlineData("--hmi-request=tcp://0.0.0.0:5555")]
    public void InvalidOrNonLoopbackOptionsFailBeforeStartup(string bad)
    {
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse([
            "--hmi=approved", "--hmi-backend=core-sim", "--hmi-workspace=C:/Temp/HmiTest", bad]));
    }

    [Fact]
    public void ApprovedRejectsRelativeOrLegacyVirtualRootWorkspace()
    {
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi=approved", "--hmi-workspace=relative/workspace"]));
        Assert.Throws<ArgumentException>(() => HmiLaunchOptions.Parse(["--hmi-workspace=C:/Repo/src/ui/RobotController.UI/Assets/VirtualRoot"]));
    }
}
