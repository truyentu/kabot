using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Submit;

namespace RobotController.Tests.Hmi.Submit;

public class NavigatorEditorSubmitTests
{
    private static string TempWs(string prefix)
    {
        var dir = Path.Combine(Path.GetTempPath(),
            prefix + "-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static long _seedSeq;
    private static void SeedContext(
        HmiSessionContext session, string role, string mode,
        string submitState = "DESELECTED", string iconColor = "GRAY")
    {
        if (!session.State.IsConnected)
            session.State.BeginConnection();
        var seq = Interlocked.Increment(ref _seedSeq);
        var meta = new HmiMetadata
        {
            Schema = 1, SourceSession = "SIM", SourceSequence = seq,
            ContextRevision = 1, CapabilityRevision = 1, Quality = "VALID"
        };
        var facts = JsonSerializer.SerializeToElement(new
        {
            hmi_meta = meta, role, sim_mode = mode,
            driver_name = "FirmwareSimulator", model_id = "ma2010",
            active_tool_id = "t1", active_base_id = "b1",
            execution_state = "IDLE", jog_moving = false,
            worker_active = false, virtual_enable = false,
            loaded = (object?)null, loaded_usable = false,
            pose_valid = true, tools = Array.Empty<object>(),
            bases = Array.Empty<object>(),
            submit_manager = new
            {
                state = submitState, icon_color = iconColor,
                current_ip = submitState == "RUNNING" ? 8 : 0,
                revision = "submgr-1",
                source = SubmitValidation.GenerateTemplate("Submit", "SPS"),
                sps_path = @"R1\System\SPS.SUB",
                pro_i_o = "/R1/SPS()", last_error = "",
                config_dat_error_deselected = false,
                shared_output_conflicts = Array.Empty<int>()
            }
        });
        session.State.Accept("status", meta, facts, true);
        session.State.Accept("hmi", meta, facts);
        session.RefreshQuality();
    }

    [Fact]
    public void SubmitConfigRoute_RoutesToStageBWorkspaceHost_NotWelding()
    {
        var ipc = new Mock<IIpcClientService>();
        var opts = new HmiLaunchOptions(
            HmiMode.Approved, HmiBackendKind.CoreSim, "isolated", "a", "b");
        using var session = new HmiSessionContext(ipc.Object, opts, a => a());
        using var vm = new HmiShellViewModel(session, opts);

        vm.Router.Navigate(new("UI07-SUBMIT-CONFIG-R10/folds"));
        Assert.Equal("UI07-SUBMIT-CONFIG-R10", vm.Screen);
        Assert.True(vm.ShowSubmitConfig);
        Assert.Equal("Folds", vm.SubmitConfig.SelectedTab);

        vm.Router.Navigate(new("UI07-SUBMIT-CONFIG-R10/conflicts"));
        Assert.Equal("Conflicts", vm.SubmitConfig.SelectedTab);

        vm.Router.Navigate(new("UI07-INLINE-R10"));
        Assert.False(vm.ShowSubmitConfig);
    }

    [Fact]
    public void MainMenu_SubmitSubmenuMatchesB03AndRoutesWithZeroIpc()
    {
        var ipc = new Mock<IIpcClientService>();
        var opts = new HmiLaunchOptions(
            HmiMode.Approved, HmiBackendKind.CoreSim, "isolated", "a", "b");
        using var session = new HmiSessionContext(ipc.Object, opts, a => a());
        using var vm = new HmiShellViewModel(session, opts);

        var items = MainMenuModel.Tree["submit-interpreter"].Items;
        Assert.Equal(4, items.Count);
        Assert.Equal("Lifecycle (S · Start/Stop)", items[0].Label);
        Assert.Equal("SPS.SUB Protected folds", items[1].Label);
        Assert.Equal("Shared $OUT conflict audit", items[2].Label);
        Assert.Equal("System Navigator (SPS.SUB)", items[3].Label);
        Assert.Equal("UI03-NAVIGATOR-R05/system", items[3].Route);

        vm.Menu.Open();
        Assert.True(vm.Menu.Choose("root",
            MainMenuModel.Tree["root"].Items.Single(i => i.Child == "configuration")));
        Assert.True(vm.Menu.Choose("configuration",
            MainMenuModel.Tree["configuration"].Items.Single(i => i.Child == "submit-interpreter")));
        Assert.True(vm.Menu.Choose("submit-interpreter", items[1]));
        Assert.Equal("Folds", vm.SubmitConfig.SelectedTab);

        vm.Popovers.Open("submit");
        Assert.Equal(2, vm.Popovers.Routes.Count);
        Assert.Equal("UI07-SUBMIT-CONFIG-R10", vm.Popovers.Routes[0].ScreenId);
        Assert.Equal("UI03-NAVIGATOR-R05/system", vm.Popovers.Routes[1].ScreenId);
        vm.Popovers.Close();

        Assert.DoesNotContain(ipc.Invocations,
            x => x.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void Navigator_SystemFolderVisibleInExpert_HiddenInOperator_AndLocksDeleteRename()
    {
        var ws = TempWs("b2-nav-sys");
        try
        {
            var ipc = new Mock<IIpcClientService>();
            var opts = new HmiLaunchOptions(
                HmiMode.Approved, HmiBackendKind.CoreSim, ws, "a", "b");
            using var session = new HmiSessionContext(ipc.Object, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);

            // Operator: R1\System hidden
            SeedContext(session, "Operator", "T1", "DESELECTED", "GRAY");
            vm.Programs.OpenSystemFolder();
            Assert.False(vm.Programs.ShowSystemFolder);
            Assert.Equal("Program", vm.Programs.NavigatorFolder);

            // Expert: R1\System visible with SPS.sub
            SeedContext(session, "Expert", "T1", "RUNNING", "GREEN");
            vm.Programs.OpenSystemFolder();
            Assert.True(vm.Programs.ShowSystemFolder);
            Assert.Equal("System", vm.Programs.NavigatorFolder);
            Assert.Contains(vm.Programs.SystemRows,
                r => r.Name == "SPS" && r.Extension == "sub");

            // Delete and Rename locked on SPS.SUB
            vm.Programs.OpenNavigatorPopupCommand.Execute("Delete");
            Assert.Empty(vm.Programs.NavigatorPopup);
            Assert.Contains("protected", vm.Programs.Notice,
                StringComparison.OrdinalIgnoreCase);

            vm.Programs.OpenNavigatorPopupCommand.Execute("Rename");
            Assert.Empty(vm.Programs.NavigatorPopup);

            // Open blocked while RUNNING
            vm.Programs.OpenCommand.Execute(null);
            Assert.False(vm.Programs.EditorIsSpsSub);
            Assert.Contains("stopped or deselected", vm.Programs.Notice,
                StringComparison.OrdinalIgnoreCase);

            // Stopped -> Open allowed in fold-protected editor
            SeedContext(session, "Expert", "T1", "STOPPED", "RED");
            vm.Programs.OpenCommand.Execute(null);
            Assert.True(vm.Programs.EditorIsSpsSub);
            Assert.Equal("UI03-EDITOR-OPEN-R06", vm.Screen);
            Assert.Contains("DEF SPS()", vm.Programs.EditorText);
        }
        finally
        {
            if (Directory.Exists(ws)) Directory.Delete(ws, true);
        }
    }

    [Fact]
    public async Task NewDialog_CreatesIsolatedUserSub_AndBlocksReservedSps()
    {
        var ws = TempWs("b2-new-sub");
        try
        {
            var ipc = new Mock<IIpcClientService>();
            ipc.Setup(x => x.SendHmiRequestAsync(
                "HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
                .ReturnsAsync((string _, object payload, CancellationToken _) =>
                {
                    var el = JsonSerializer.SerializeToElement(payload);
                    Assert.Equal("SUBMIT_MGR_TEMPLATE", el.GetProperty("op").GetString());
                    var kind = el.GetProperty("template_kind").GetString()!;
                    var name = el.GetProperty("module_name").GetString()!;
                    return new IpcMessage
                    {
                        Type = "HMI_SIM",
                        Payload = JsonSerializer.SerializeToElement(new
                        {
                            success = true, accepted = true,
                            source = SubmitValidation.GenerateTemplate(kind, name)
                        })
                    };
                });

            var opts = new HmiLaunchOptions(
                HmiMode.Approved, HmiBackendKind.CoreSim, ws, "a", "b");
            using var session = new HmiSessionContext(ipc.Object, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);
            SeedContext(session, "Expert", "T1");

            // Select Submit template (index 1), attempt reserved SPS -> blocked
            vm.Programs.NewCommand.Execute(null);
            Assert.Equal("NewTemplate", vm.Programs.NavigatorPopup);
            vm.Programs.NewTemplateIndex = 1; // Submit
            await vm.Programs.ConfirmNavigatorPopupCommand.ExecuteAsync(null);
            Assert.Equal("New", vm.Programs.NavigatorPopup);

            vm.Programs.OperationName = "SPS";
            await vm.Programs.ConfirmNavigatorPopupCommand.ExecuteAsync(null);
            Assert.Contains("reserved", vm.Programs.Notice,
                StringComparison.OrdinalIgnoreCase);
            Assert.Empty(vm.Programs.UserSubRows);

            // Valid name -> creates isolated HmiSubmit/R1/Program/CELL_MON.SUB
            vm.Programs.OperationName = "CELL_MON";
            await vm.Programs.ConfirmNavigatorPopupCommand.ExecuteAsync(null);
            Assert.Empty(vm.Programs.NavigatorPopup);
            Assert.Single(vm.Programs.UserSubRows);
            Assert.Empty(vm.Programs.Modules); // ProgramPairStore untouched!
            var subPath = Path.Combine(ws, "HmiSubmit", "R1", "Program", "CELL_MON.SUB");
            Assert.True(File.Exists(subPath));
            var subText = File.ReadAllText(subPath);
            Assert.Contains("DEF CELL_MON()", subText);
            Assert.Contains(";FOLD USER PLC", subText);
            Assert.False(File.Exists(Path.Combine(ws, "Programs", "SPS.SUB")));
        }
        finally
        {
            if (Directory.Exists(ws)) Directory.Delete(ws, true);
        }
    }

    [Fact]
    public async Task Editor_SpsFoldViolationRejected_AndInterpreterZeroReadOnlyPreservesMotionDoc()
    {
        var ws = TempWs("b2-ed-sps");
        try
        {
            var ipc = new Mock<IIpcClientService>();
            var opts = new HmiLaunchOptions(
                HmiMode.Approved, HmiBackendKind.CoreSim, ws, "a", "b");
            using var session = new HmiSessionContext(ipc.Object, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);
            SeedContext(session, "Expert", "T1", "DESELECTED", "GRAY");

            // Open SPS.SUB and tamper with forbidden PTP -> Save rejects with 0 IPC
            vm.Programs.OpenSystemFolder();
            vm.Programs.OpenCommand.Execute(null);
            Assert.True(vm.Programs.EditorIsSpsSub);
            vm.Programs.EditorText = SubmitValidation.InjectUserSections(
                "$FLAG[1] = FALSE", "PTP P1");
            await vm.Programs.SaveCommand.ExecuteAsync(null);
            Assert.True(vm.Programs.HasSpsValidationError);
            Assert.Contains("forbidden", vm.Programs.SpsValidationError,
                StringComparison.OrdinalIgnoreCase);
            ipc.Verify(x => x.SendHmiRequestAsync(
                It.IsAny<string>(), It.IsAny<object>(),
                It.IsAny<CancellationToken>()), Times.Never);

            // Close SPS.SUB, create & open motion module, toggle $INTERPRETER == 0 -> read-only /R1/SPS()
            vm.Programs.CloseCommand.Execute(null);
            vm.Programs.NavigatorFolder = "Program";
            vm.Programs.NewCommand.Execute(null);
            vm.Programs.NewTemplateIndex = 0;
            await vm.Programs.ConfirmNavigatorPopupCommand.ExecuteAsync(null);
            vm.Programs.OperationName = "WELD_A";
            await vm.Programs.ConfirmNavigatorPopupCommand.ExecuteAsync(null);
            vm.Programs.OpenCommand.Execute(null);
            Assert.NotNull(vm.Programs.Document);
            Assert.Equal("WELD_A", vm.Programs.Document!.Saved.Name);

            vm.Programs.ToggleInterpreterViewCommand.Execute(null);
            Assert.Equal(0, vm.Programs.InterpreterVar);
            Assert.True(vm.Programs.IsInterpreterSubView);
            Assert.True(vm.Programs.EditorReadOnly);
            Assert.Contains("DEF SPS()", vm.Programs.EditorText);
            Assert.Equal("WELD_A", vm.Programs.Document!.Saved.Name); // preserved!

            vm.Programs.ToggleInterpreterViewCommand.Execute(null);
            Assert.Equal(1, vm.Programs.InterpreterVar);
            Assert.Contains("WELD_A", vm.Programs.EditorText);
        }
        finally
        {
            if (Directory.Exists(ws)) Directory.Delete(ws, true);
        }
    }
}
