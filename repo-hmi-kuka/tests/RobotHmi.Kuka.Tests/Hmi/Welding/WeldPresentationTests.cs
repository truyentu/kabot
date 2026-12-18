using System.Diagnostics;
using System.IO;
using System.Text.Json.Nodes;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldPresentationTests
{
    internal static readonly object BindingTraceLock = new();

    private sealed class BindingErrorCollector : TraceListener
    {
        private readonly int _ownerThreadId = Environment.CurrentManagedThreadId;
        public List<string> Errors { get; } = [];
        public override void Write(string? message) { }
        public override void WriteLine(string? message)
        {
            if (Environment.CurrentManagedThreadId == _ownerThreadId && !string.IsNullOrWhiteSpace(message))
                Errors.Add(message);
        }
    }

    private static string ReadWeldingXaml()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src")))
            dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Welding/WeldingWorkspaceView.xaml"));
    }

    [Fact]
    public void XamlUsesOneWayOnAllRunsAndDeclaresProvenanceAndSoftkeyFooter()
    {
        var source = ReadWeldingXaml();
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";
        XNamespace wpf = "http://schemas.microsoft.com/winfx/2006/xaml/presentation";

        Assert.Contains("FEATURE_SIM", source);
        Assert.Contains("G08", source);
        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "WeldingFooter");
        foreach (var cmd in new[] { "CancelInlineCommand", "InspectParametersCommand", "ConfirmInlineCommand", "OpenCommandsMenuCommand", "SaveProgramCommand", "SelectCommand", "PreflightCommand", "CloseCommand", "StopCommand" })
        {
            Assert.Contains(cmd, footer.ToString());
        }

        foreach (var run in doc.Descendants(wpf + "Run"))
        {
            var textAttr = (string?)run.Attribute("Text");
            if (textAttr != null && textAttr.Contains("{Binding", StringComparison.Ordinal))
            {
                Assert.Contains("Mode=OneWay", textAttr);
            }
        }
    }

    [Fact]
    public void AllEighteenApprovedR10VariantsArrangeIn515x696WithZeroBindingErrorsAndPinnedSoftkeys() =>
        ShellLayoutTests.OnSta(() =>
        {
            Assert.Equal(18, WeldingWorkspaceViewModel.AllVariantIds.Count);
            using var f = new WeldTestFixture();
            lock (BindingTraceLock)
            {
                PresentationTraceSources.Refresh();
                var collector = new BindingErrorCollector();
                var trace = PresentationTraceSources.DataBindingSource;
                var previousLevel = trace.Switch.Level;
                trace.Listeners.Add(collector);
                trace.Switch.Level = SourceLevels.Warning | SourceLevels.Error;

                try
                {
                    var view = new WeldingWorkspaceView { DataContext = f.Vm };
                    foreach (var variantId in WeldingWorkspaceViewModel.AllVariantIds)
                    {
                        collector.Errors.Clear();
                        f.Vm.LoadVariantPreview(variantId);
                        view.Measure(new Size(515, 696));
                        view.Arrange(new Rect(0, 0, 515, 696));
                        view.UpdateLayout();

                        Assert.Equal(515, view.ActualWidth, 3);
                        Assert.Equal(696, view.ActualHeight, 3);
                        Assert.Empty(collector.Errors);

                        var expectedLabels = f.Vm.InlineOpen
                            ? new[] { "Cancel", "Parameters", "Cmd OK" }
                            : new[] { "Commands", "Save", "Select", "Preflight", "Close", "Stop" };

                        var footer = (FrameworkElement)view.FindName("WeldingFooter");
                        var activeBar = ShellLayoutTests.Descendants(footer)
                            .OfType<System.Windows.Controls.Primitives.UniformGrid>()
                            .Single(g => g.Visibility == Visibility.Visible);
                        var visibleButtons = ShellLayoutTests.Descendants(activeBar)
                            .OfType<Button>()
                            .Where(b => b.Visibility == Visibility.Visible && b.Content is string label && expectedLabels.Contains(label))
                            .ToArray();

                        Assert.Equal(expectedLabels.Length, visibleButtons.Length);
                        foreach (var button in visibleButtons)
                        {
                            var bounds = button.TransformToAncestor(view).TransformBounds(new Rect(button.RenderSize));
                            Assert.InRange(bounds.Top, 648, 658);
                            Assert.InRange(bounds.Bottom, 682, 696);
                            Assert.InRange(bounds.Left, 0, 515);
                            Assert.InRange(bounds.Right, 0, 515);
                        }
                    }
                }
                finally
                {
                    trace.Listeners.Remove(collector);
                    trace.Switch.Level = previousLevel;
                }
            }
        });

    [Fact]
    public void ConfigurationMenuFitsArcTechWeldingAboveRecentDividerWithoutOverlap() =>
        ShellLayoutTests.OnSta(() =>
        {
            using var f = new WeldTestFixture();
            using var shell = new HmiShellViewModel(f.Session, f.Options);
            shell.Menu.Open();
            Assert.True(shell.Menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == "configuration")));

            var view = new MainMenuView { DataContext = shell };
            view.Measure(new Size(560, 450));
            view.Arrange(new Rect(0, 0, 560, 450));
            view.UpdateLayout();

            var recent = ShellLayoutTests.Descendants(view).OfType<ScrollViewer>().Single();
            var recentBounds = recent.TransformToAncestor(view).TransformBounds(new Rect(recent.RenderSize));

            var arcTechButton = ShellLayoutTests.Descendants(view)
                .OfType<Button>()
                .Single(b => ShellLayoutTests.Descendants(b).OfType<TextBlock>().Any(t => t.Text == "ArcTech welding"));
            var arcTechBounds = arcTechButton.TransformToAncestor(view).TransformBounds(new Rect(arcTechButton.RenderSize));

            Assert.True(arcTechBounds.Bottom <= 390.0, $"ArcTech welding menu button bottom {arcTechBounds.Bottom} crossed divider at y=390");
            Assert.True(arcTechBounds.Bottom <= recentBounds.Top, $"ArcTech welding menu button bottom {arcTechBounds.Bottom} overlapped Recent strip at {recentBounds.Top}");
        });

    [Fact]
    public void RealCoreSha256RevisionsKeepSidebarAndContextButtonsFullyWithinBounds() =>
        ShellLayoutTests.OnSta(() =>
        {
            var shaTool = "9DA21DBE99E67C6E32663567940F58D47612B2AEBADCA72B73735A10081B92C1";
            var shaBase = "4CC51E10145F59BE2D760485A2AAF7DE8C0B812ECA6D8D48DA9603467E7F94E0";
            var shaStation = "E3706DF67DB643030A6A9E302C51EE7124CDEA5DA155D7B80981FE5AD8C92003";

            using var f = new WeldTestFixture(toolRev: shaTool, baseRev: shaBase, stationRev: shaStation);
            f.Vm.OpenPage("UI07-INLINE-R10");

            var view = new WeldingWorkspaceView { DataContext = f.Vm };
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();

            var contextBtn = ShellLayoutTests.Descendants(view)
                .OfType<Button>()
                .Single(b => b.Visibility == Visibility.Visible && Equals(b.Content, "Context / preflight"));
            var sidebar = ShellLayoutTests.Descendants(view)
                .OfType<Border>()
                .First(b => Grid.GetColumn(b) == 2 && ShellLayoutTests.Descendants(b).Contains(contextBtn));
            var sidebarBounds = sidebar.TransformToAncestor(view).TransformBounds(new Rect(sidebar.RenderSize));

            foreach (var label in new[] { "Recipe editor", "Context / preflight" })
            {
                var btn = ShellLayoutTests.Descendants(sidebar)
                    .OfType<Button>()
                    .Single(b => b.Visibility == Visibility.Visible && Equals(b.Content, label));
                var bounds = btn.TransformToAncestor(view).TransformBounds(new Rect(btn.RenderSize));
                Assert.True(btn.ActualHeight >= 24.0, $"{label} height {btn.ActualHeight} clipped");
                Assert.True(bounds.Top >= sidebarBounds.Top, $"{label} top {bounds.Top} < sidebar top {sidebarBounds.Top}");
                Assert.True(bounds.Bottom <= sidebarBounds.Bottom - 2.0, $"{label} bottom {bounds.Bottom} overflowed sidebar bottom {sidebarBounds.Bottom}");
            }

            // Also verify UI07-CONTEXT-R10 with Selected 64-char SHA-256 revisions keeps Back to editor / Deselect within Row 2 (<= 648)
            f.Vm.BeginArcStartCommand.Execute(null);
            f.Vm.ConfirmInlineCommand.Execute(null);
            f.Vm.BeginArcEndCommand.Execute(null);
            f.Vm.ConfirmInlineCommand.Execute(null);
            f.Vm.SaveProgramCommand.Execute(null);
            f.Vm.SimAckCommand.Execute(null);
            f.Vm.SelectCommand.Execute(null);
            f.Vm.SimAckCommand.Execute(null);
            f.Vm.PreflightCommand.Execute(null);
            f.Vm.SimAckCommand.Execute(null);
            f.Vm.OpenPage("UI07-CONTEXT-R10");

            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();

            foreach (var label in new[] { "Back to editor", "Deselect" })
            {
                var btn = ShellLayoutTests.Descendants(view)
                    .OfType<Button>()
                    .Single(b => b.Visibility == Visibility.Visible && Equals(b.Content, label));
                var bounds = btn.TransformToAncestor(view).TransformBounds(new Rect(btn.RenderSize));
                Assert.True(btn.ActualHeight >= 24.0, $"{label} height {btn.ActualHeight} clipped");
                Assert.True(bounds.Bottom <= 648.0, $"{label} bottom {bounds.Bottom} overflowed context sheet above footer (648)");
            }
        });

    [Fact]
    public void CoreSimG08SnapshotRendersKeyScreensIn515x696WithZeroBindingErrorsAndSavesOffscreenEvidence() =>
        ShellLayoutTests.OnSta(() =>
        {
            var root = new DirectoryInfo(AppContext.BaseDirectory);
            while (root != null && !File.Exists(Path.Combine(root.FullName, "RobotHmi.Kuka.sln")))
                root = root.Parent;
            Assert.NotNull(root);
            var outDir = Path.Combine(Path.GetTempPath(), "robothmi_kuka_h07b_offscreen_renders");
            Directory.CreateDirectory(outDir);

            using var f = new WeldTestFixture();
            var seamSource =
                "DEF Seam1()\n$TOOL = TOOL_DATA[1]\n$BASE = BASE_DATA[1]\n$VEL.CP = 0.05\nLIN P1\n" +
                "ArcStart(Job_ID:=1)\n$VEL.CP = 0.02\nLIN P2\nArcEnd\n$VEL.CP = 0.05\nLIN P3\nEND";

            JsonObject MakeWeldJson(string progState, string phase, bool preflight, bool complete, string fault, int line, string? nextEv, bool hasLoaded, bool withActuals)
            {
                var r1 = new JsonObject
                {
                    ["job_id"] = 1, ["recipe_id"] = "RCP-MAG-01", ["name"] = "Steel 1.0", ["revision"] = 2,
                    ["synergic_program"] = 17, ["travel_speed_mm_s"] = 20.0, ["current_a"] = 180.0, ["voltage_v"] = 22.0,
                    ["wire_speed_m_min"] = 8.0, ["pre_flow_s"] = 0.3, ["arc_timeout_s"] = 0.5, ["crater_fill_s"] = 0.5,
                    ["post_flow_s"] = 0.5, ["burn_back_s"] = 0.05,
                    ["timings_ms"] = new JsonObject { ["pre_flow_ms"] = 300, ["arc_timeout_ms"] = 500, ["crater_fill_ms"] = 500, ["post_flow_ms"] = 500, ["burn_back_ms"] = 50 }
                };
                var seamObj = new JsonObject
                {
                    ["valid_syntax"] = true, ["has_arc_start"] = true, ["has_arc_end"] = true,
                    ["job_id"] = 1, ["lin_speed_mm_s"] = 20.0,
                    ["approach_lin_line"] = 5, ["arc_start_line"] = 6, ["weld_lin_line"] = 8,
                    ["arc_end_line"] = 9, ["retreat_lin_line"] = 11, ["end_line"] = 12
                };
                JsonNode? loadedNode = null;
                if (hasLoaded)
                {
                    loadedNode = new JsonObject
                    {
                        ["loaded_token"] = "weld-load-1",
                        ["source"] = seamSource,
                        ["program_revision"] = 2,
                        ["seam"] = seamObj.DeepClone(),
                        ["recipe"] = r1.DeepClone(),
                        ["context"] = new JsonObject
                        {
                            ["role"] = "Expert", ["mode"] = "T1", ["model_id"] = "ma2010",
                            ["tool_id"] = "tool_1", ["tool_name"] = "WeldTorch", ["tool_revision"] = "revA",
                            ["base_id"] = "base_1", ["base_name"] = "FixtureTable", ["base_revision"] = "revB",
                            ["station_summary"] = "positioner_d500 · INDEPENDENT", ["station_revision"] = "revS"
                        }
                    };
                }
                return new JsonObject
                {
                    ["schema"] = 1,
                    ["adapter"] = "CORE_SIM_WELD_G08",
                    ["barrier_mode"] = "STEPPED_SIM",
                    ["program_state"] = progState,
                    ["process_phase"] = phase,
                    ["preflight_eligible"] = preflight,
                    ["process_complete"] = complete,
                    ["worker_active"] = progState == "RUNNING",
                    ["fault_code"] = fault,
                    ["current_line"] = line,
                    ["next_expected_event"] = nextEv,
                    ["run_token"] = progState == "NONE" ? "" : "weld-run-1",
                    ["stop_fence"] = 0,
                    ["program_revision"] = 2,
                    ["saved_source"] = seamSource,
                    ["saved_seam"] = seamObj,
                    ["recipes"] = new JsonArray(r1),
                    ["loaded"] = loadedNode,
                    ["telemetry"] = new JsonObject
                    {
                        ["arc_present"] = withActuals ? true : (fault == "ARC_LOST" ? false : null),
                        ["gas_flow_ok"] = withActuals ? true : null,
                        ["actual_current_a"] = withActuals ? 178.0 : null,
                        ["actual_voltage_v"] = withActuals ? 21.8 : null,
                        ["actual_wire_speed_m_min"] = withActuals ? 7.9 : null,
                        ["wire_feeding"] = null,
                        ["wire_consumed_m"] = null
                    }
                };
            }

            void RenderPng(FrameworkElement element, string fileName)
            {
                element.Measure(new Size(515, 696));
                element.Arrange(new Rect(0, 0, 515, 696));
                element.UpdateLayout();
                var bmp = new RenderTargetBitmap(515, 696, 96, 96, PixelFormats.Pbgra32);
                bmp.Render(element);
                var encoder = new PngBitmapEncoder();
                encoder.Frames.Add(BitmapFrame.Create(bmp));
                using var fs = File.Create(Path.Combine(outDir, fileName));
                encoder.Save(fs);
            }

            lock (BindingTraceLock)
            {
                PresentationTraceSources.Refresh();
                var collector = new BindingErrorCollector();
                var trace = PresentationTraceSources.DataBindingSource;
                var previousLevel = trace.Switch.Level;
                trace.Listeners.Add(collector);
                trace.Switch.Level = SourceLevels.Warning | SourceLevels.Error;

                try
                {
                    var view = new WeldingWorkspaceView { DataContext = f.Vm };

                    f.Facts["weld"] = MakeWeldJson("NONE", "IDLE", false, false, "—", 0, null, false, false);
                    f.Publish();
                    Assert.True(f.Vm.CoreWeldAvailable);
                    Assert.Contains("KRL G08 active", f.Vm.ProvenanceBanner);

                    f.Vm.OpenPage("UI07-INLINE-R10");
                    RenderPng(view, "01-inline-g08.png");
                    Assert.Empty(collector.Errors);

                    f.Vm.OpenPage("UI07-RECIPE-R10");
                    RenderPng(view, "02-recipe-g08.png");
                    Assert.Empty(collector.Errors);
                    f.Vm.CancelRecipeDialogCommand.Execute(null);

                    f.Facts["weld"] = MakeWeldJson("READY", "IDLE", true, false, "—", 0, null, true, false);
                    f.Publish();
                    f.Vm.OpenPage("UI07-CONTEXT-R10");
                    RenderPng(view, "03-context-eligible-g08.png");
                    Assert.Contains("ELIGIBLE SIM", f.Vm.PreflightHeadline);
                    Assert.Empty(collector.Errors);

                    f.Facts["weld"] = MakeWeldJson("RUNNING", "WELDING", true, false, "—", 8, "SEGMENT_COMPLETE", true, true);
                    f.Publish();
                    f.Vm.OpenPage("UI07-PROCESS-R10");
                    RenderPng(view, "04-process-welding-g08.png");
                    Assert.Empty(collector.Errors);

                    f.Facts["weld"] = MakeWeldJson("COMPLETED", "IDLE", false, true, "—", 12, null, true, false);
                    f.Publish();
                    RenderPng(view, "05-process-completed-g08.png");
                    Assert.Empty(collector.Errors);

                    f.Facts["weld"] = MakeWeldJson("ERROR", "FAULT", false, false, "ARC_LOST", 8, null, true, false);
                    f.Publish();
                    RenderPng(view, "06-process-fault-g08.png");
                    Assert.Empty(collector.Errors);
                }
                finally
                {
                    trace.Listeners.Remove(collector);
                    trace.Switch.Level = previousLevel;
                }
            }
        });
}
