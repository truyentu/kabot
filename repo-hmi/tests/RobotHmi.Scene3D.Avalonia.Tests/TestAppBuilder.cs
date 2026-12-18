using Avalonia;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;

[assembly: AvaloniaTestApplication(typeof(RobotHmi.Scene3D.Avalonia.Tests.TestAppBuilder))]

namespace RobotHmi.Scene3D.Avalonia.Tests;

public sealed class HeadlessTestApp : Application { }

public sealed class TestAppBuilder
{
    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<HeadlessTestApp>()
            .UseHeadless(new AvaloniaHeadlessPlatformOptions());
}
