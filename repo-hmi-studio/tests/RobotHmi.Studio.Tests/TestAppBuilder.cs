using Avalonia;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using RobotHmi.Studio;

[assembly: AvaloniaTestApplication(typeof(RobotHmi.Studio.Tests.StudioTestAppBuilder))]

namespace RobotHmi.Studio.Tests;

public sealed class StudioTestAppBuilder
{
    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<App>()
            .UseHeadless(new AvaloniaHeadlessPlatformOptions());
}
