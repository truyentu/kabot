using Avalonia;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using RobotHmi.Cobot;

[assembly: AvaloniaTestApplication(typeof(RobotHmi.Cobot.Tests.CobotTestAppBuilder))]

namespace RobotHmi.Cobot.Tests;

public sealed class CobotTestAppBuilder
{
    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<App>()
            .UseHeadless(new AvaloniaHeadlessPlatformOptions());
}
