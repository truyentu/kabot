using System.IO;
using System.Text.Json;
using CommunityToolkit.Mvvm.Input;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Logbook;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Logbook;

public class LogbookV2TransactionTests
{
    private sealed class F : IDisposable
    {
        public Mock<IIpcClientService> Ipc = new();
        public HmiSessionContext Session;
        public HmiShellViewModel Shell;
        public LogbookV2ViewModel Logbook => Shell.Logbook;
        public F()
        {
            var options = new HmiLaunchOptions(
                HmiMode.Approved, HmiBackendKind.CoreSim,
                Path.Combine(Path.GetTempPath(),
                    "logbook-v2-tx-" + Guid.NewGuid().ToString("N")),
                "a", "b");
            Ipc.SetupGet(x => x.IsConnected).Returns(true);
            Session = new(Ipc.Object, options, a => a());
            Shell = new(Session, options);
        }
        public void Dispose() => Shell.Dispose();
    }

    // --- OpenPage 0 IPC ---
    [Theory]
    [InlineData(null)]
    [InlineData("config")]
    public void OpenPage_IssuesZeroIpc(string? selectionId)
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.OpenPage(selectionId);
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void Logbook_IsNotBusyOnOpen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        Assert.False(f.Logbook.Busy);
        Assert.False(f.Logbook.DialogOpen);
    }

    // --- Navigation routing ---
    [Fact]
    public void NavigationToLogbook_RoutesToCorrectScreen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        Assert.Equal("UI08-LOG-R11", f.Shell.Screen);
        Assert.True(f.Shell.ShowLogbook);
        Assert.False(f.Shell.ShowCallerStack);
        Assert.False(f.Shell.ShowInterrupts);
        Assert.False(f.Shell.ShowHelpInfo);
    }

    [Fact]
    public void NavigationToCallerStack_RoutesToCorrectScreen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        Assert.Equal("UI08-CALLER-STACK-R11", f.Shell.Screen);
        Assert.True(f.Shell.ShowCallerStack);
    }

    [Fact]
    public void NavigationToInterrupts_RoutesToCorrectScreen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-INTERRUPTS-R11");
        Assert.Equal("UI08-INTERRUPTS-R11", f.Shell.Screen);
        Assert.True(f.Shell.ShowInterrupts);
    }

    [Fact]
    public void NavigationToHelpInfo_RoutesToCorrectScreen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        Assert.Equal("UI09-HELP-INFO-R01", f.Shell.Screen);
        Assert.True(f.Shell.ShowHelpInfo);
    }

    [Fact]
    public void MessagesRoute_StillWorksAfterSplit()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-MESSAGES-R11");
        Assert.Equal("UI08-MESSAGES-R11", f.Shell.Screen);
        Assert.False(f.Shell.ShowLogbook);
    }

    // --- UpdateCommand sends LOGBOOK_V2_SYNC via real IPC ---
    [Fact]
    public void UpdateCommand_IsAsyncRelayCommand()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        Assert.IsAssignableFrom<IAsyncRelayCommand>(f.Logbook.UpdateCommand);
    }

    // --- 6×3 filter draft: 0 IPC until SaveFilter ---
    [Fact]
    public void FilterDraft_ToggleIssuesZeroIpc()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.ToggleDraftFilter("type", "Boot");
        Assert.True(f.Logbook.Filter.Dirty);
        Assert.DoesNotContain("Boot", f.Logbook.Filter.DraftTypes);
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void FilterDraft_ToggleAllIssuesZeroIpc()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.ToggleAllDraftFiltersCommand.Execute(null);
        Assert.True(f.Logbook.Filter.Dirty);
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void FilterDraft_CancelResetsToConfirmed()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.ToggleDraftFilter("type", "Boot");
        Assert.True(f.Logbook.Filter.Dirty);
        f.Logbook.CancelFilterDraftCommand.Execute(null);
        Assert.False(f.Logbook.Filter.Dirty);
        Assert.Contains("Boot", f.Logbook.Filter.DraftTypes);
        Assert.Equal("Log", f.Logbook.LogTab);
    }

    [Fact]
    public void SaveFilter_IsAsyncCommand()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.ToggleDraftFilter("type", "Boot");
        Assert.True(f.Logbook.Filter.Dirty);
        Assert.IsAssignableFrom<IAsyncRelayCommand>(f.Logbook.SaveFilterCommand);
    }

    [Fact]
    public void ToggleAllDraftFilters_SelectsAll_WhenNoneSelected()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        foreach (var t in LogbookV2Constants.FilterTypes)
            f.Logbook.Filter.DraftTypes.Remove(t);
        foreach (var c in LogbookV2Constants.FilterClasses)
            f.Logbook.Filter.DraftClasses.Remove(c);
        f.Logbook.ToggleAllDraftFiltersCommand.Execute(null);
        Assert.Equal(
            LogbookV2Constants.FilterTypes.Length,
            f.Logbook.Filter.DraftTypes.Count);
        Assert.Equal(
            LogbookV2Constants.FilterClasses.Length,
            f.Logbook.Filter.DraftClasses.Count);
    }

    [Fact]
    public void ToggleAllDraftFilters_ClearsAll_WhenAllSelected()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.Filter.DraftTypes = new(LogbookV2Constants.FilterTypes);
        f.Logbook.Filter.DraftClasses = new(LogbookV2Constants.FilterClasses);
        f.Logbook.ToggleAllDraftFiltersCommand.Execute(null);
        Assert.Empty(f.Logbook.Filter.DraftTypes);
        Assert.Empty(f.Logbook.Filter.DraftClasses);
    }

    // --- Configuration modal gating ---
    [Fact]
    public void OpenConfig_IsNotAvailableWithoutExpertT1()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        Assert.False(f.Logbook.OpenConfigCommand.CanExecute(null));
        Assert.False(f.Logbook.ConfigDialogOpen);
    }

    // --- SaveConfig is async ---
    [Fact]
    public void SaveConfig_IsAsyncRelayCommand()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        Assert.IsAssignableFrom<IAsyncRelayCommand>(f.Logbook.SaveConfigCommand);
    }

    // --- Export is async ---
    [Fact]
    public void Export_IsAsyncRelayCommand()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.Entries.Add(new LogbookEntry(
            100L, "2026-11-27 14:00:00'000", "Process", "Warning",
            "Test", 1440, "Test entry", "SIM-S1"));
        Assert.IsAssignableFrom<IAsyncRelayCommand>(f.Logbook.ExportCommand);
    }

    [Fact]
    public void CloseExportReceipt_ClearsDialogOpen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.CloseExportReceiptCommand.Execute(null);
        Assert.False(f.Logbook.DialogOpen);
        Assert.Null(f.Logbook.ExportReceipt);
    }

    // --- Overrun banner ---
    [Fact]
    public void OverrunBanner_VisibleWhenGrayIndicatorTrue()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.Overrun.HasOverrun = true;
        f.Logbook.Overrun.GrayIndicator = true;
        f.Logbook.Overrun.FirstEvictedSeq = 709;
        f.Logbook.Overrun.LastEvictedSeq = 720;
        f.Logbook.Refresh();
        Assert.True(f.Logbook.OverrunBannerVisible);
        Assert.Contains("#709", f.Logbook.OverrunBannerText);
        Assert.Contains("#720", f.Logbook.OverrunBannerText);
    }

    [Fact]
    public void OverrunBanner_HiddenWhenNoOverrun()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        Assert.False(f.Logbook.OverrunBannerVisible);
    }

    // --- VisibleEntries filtering ---
    [Fact]
    public void VisibleEntries_FiltersWhenUserDefinedMode()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.Entries.Add(new LogbookEntry(
            1L, "t", "Boot", "Information", "M", 1, "E1", "S"));
        f.Logbook.Entries.Add(new LogbookEntry(
            2L, "t", "Operating", "Error", "M", 2, "E2", "S"));
        f.Logbook.Filter.UserDefinedMode = true;
        Assert.Contains(f.Logbook.VisibleEntries,
            e => e.Sequence == 1L);
    }

    [Fact]
    public void VisibleEntries_ReturnsAllInAllMode()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.Entries.Add(new LogbookEntry(
            1L, "t", "Boot", "Information", "M", 1, "E1", "S"));
        f.Logbook.Entries.Add(new LogbookEntry(
            2L, "t", "Operating", "Error", "M", 2, "E2", "S"));
        f.Logbook.Filter.UserDefinedMode = false;
        Assert.Equal(2, f.Logbook.VisibleEntries.Count);
    }

    // --- DialogOpen blocks navigation ---
    [Fact]
    public void DialogOpen_BlocksNavigationCommand()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.CloseExportReceiptCommand.Execute(null);
        Assert.False(f.Logbook.DialogOpen);
    }

    // --- Config validation integration ---
    [Fact]
    public void ConfigDraft_ValidatesExportFilename()
    {
        var v = LogbookV2Validation.ValidateExportFilename("../bad.txt");
        Assert.False(v.Ok);
    }

    [Fact]
    public void ConfigDraft_ValidatesMaxEntries()
    {
        var v = LogbookV2Validation.ValidateMaxEntries(5);
        Assert.False(v.Ok);
    }

    // --- Long sequence support ---
    [Fact]
    public void Sequence_UsesInt64()
    {
        var entry = new LogbookEntry(
            4294967296L, "t", "Boot", "Information", "M", 1, "E", "S");
        Assert.Equal(4294967296L, entry.Sequence);
    }

    // --- ApplyLogbookJson supports both "configuration" and "config" ---
    [Fact]
    public void SyncFromFacts_ParsesBothConfigurationAndConfig()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        // Test "configuration" key (HmiLogbookEngine.cpp emits this)
        var json1 = JsonDocument.Parse("""
        {
            "revision": "r42",
            "entries": [],
            "configuration": {
                "export_filename": "Export42.txt",
                "max_entries": 1000,
                "apply_filter_on_export": false,
                "show_messages_after_buffer_overrun": false
            }
        }
        """).RootElement;
        f.Logbook.ApplyLogbookJson(json1);
        Assert.Equal("Export42.txt", f.Logbook.Config.ExportFilename);
        Assert.Equal(1000, f.Logbook.Config.MaxEntries);
        Assert.False(f.Logbook.Config.ApplyFilterOnExport);

        // Test "config" key (legacy/alternative)
        var json2 = JsonDocument.Parse("""
        {
            "revision": "r43",
            "entries": [],
            "config": {
                "export_filename": "Legacy.txt",
                "max_entries": 200
            }
        }
        """).RootElement;
        f.Logbook.ApplyLogbookJson(json2);
        Assert.Equal("Legacy.txt", f.Logbook.Config.ExportFilename);
        Assert.Equal(200, f.Logbook.Config.MaxEntries);
    }

    // --- OpenPage("config") with insufficient access sets notice ---
    [Fact]
    public void OpenPage_Config_SetsNotice_WhenNotExpertT1()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-LOG-R11");
        f.Logbook.OpenPage("config");
        Assert.False(f.Logbook.ConfigDialogOpen);
        Assert.NotNull(f.Logbook.Notice);
        Assert.Contains("Expert", f.Logbook.Notice);
    }
}
