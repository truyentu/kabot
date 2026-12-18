using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Load;

namespace RobotController.Tests.Hmi.Load;

public class LoadLongTextTransactionTests
{
    [Fact]
    public async Task PayloadUnsetDisplaysDashDefaultIsZeroIpcAndStagedSaveSeparatesAcceptedFromComplete()
    {
        using var f = new LoadLongTextFixture(torchKnown: false);
        Assert.NotNull(f.Vm.SelectedTool);
        Assert.Equal("welding_torch", f.Vm.SelectedTool!.ToolId);
        Assert.Equal("—", f.Vm.PayloadMassInput);
        Assert.Equal("—", f.Vm.PayloadJxInput);

        // tool_default is strictly read-only
        f.Vm.SelectedTool = f.Vm.ToolItems.Single(t => t.ToolId == "tool_default");
        Assert.True(f.Vm.IsSelectedToolReadOnly);
        Assert.False(f.Vm.CanEditPayload);
        Assert.False(f.Vm.CanSavePayload);

        // Select welding_torch -> Default populates local UNSAVED draft (0 IPC)
        f.Vm.SelectedTool = f.Vm.ToolItems.Single(t => t.ToolId == "welding_torch");
        Assert.True(f.Vm.CanRestoreDefaultPayload);
        f.Vm.RestoreDefaultPayloadCommand.Execute(null);
        Assert.True(f.Vm.IsEditing);
        Assert.True(f.Vm.IsDefaultDraft);
        Assert.Equal("DEFAULT DRAFT (UNSAVED)", f.Vm.PayloadBadgeText);
        Assert.Equal("10.00", f.Vm.PayloadMassInput);
        Assert.Empty(f.Requests);
        Assert.False(f.Vm.ConfirmedLoad!.Tools.Single(t => t.ToolId == "welding_torch").LoadKnown);

        // Negative input blocks Save without clamping
        f.Vm.PayloadMassInput = "-1.5";
        Assert.False(f.Vm.CanSavePayload);
        Assert.Equal("-1.5", f.Vm.PayloadMassInput);

        // Valid values + OLDC staged save: Accepted before SYNC -> Complete after matching SYNC
        f.Vm.PayloadMassInput = "2.50";
        f.Vm.PayloadCogZInput = "90.00";
        f.Vm.PayloadBInput = "15.0";
        f.Vm.OldcEnabled = true;
        f.Vm.OldcOverloadReaction = "#STOPROBOT";
        f.Vm.OldcUnderloadReaction = "#WARNONLY";
        Assert.True(f.Vm.CanSavePayload);

        f.ApplyReadback = false;
        f.PendingSync = new();
        var saveTask = f.Vm.SavePayloadAsync();
        Assert.Equal(LoadEditState.Accepted, f.Vm.State);
        Assert.False(f.Vm.ConfirmedLoad!.Tools.Single(t => t.ToolId == "welding_torch").LoadKnown);

        // Deliver newer SYNC with saved revision
        var rev1 = 1.ToString("X").PadLeft(64, 'D');
        var ld = f.Facts["load_data"]!;
        ld["version"] = 2L;
        ld["revision"] = rev1;
        var torch = ld["tools"]!.AsArray().Single(t => t!["tool_id"]!.GetValue<string>() == "welding_torch")!;
        torch["load_known"] = true;
        torch["provenance"] = "MANUAL_CONFIG";
        torch["mass_kg"] = 2.5;
        torch["cog_mm"] = new System.Text.Json.Nodes.JsonArray(0.0, 0.0, 90.0);
        torch["inertia_abc_deg"] = new System.Text.Json.Nodes.JsonArray(0.0, 15.0, 0.0);
        torch["inertia_j_kgm2"] = new System.Text.Json.Nodes.JsonArray(0.050, 0.050, 0.050);
        torch["oldc"]!["enabled"] = true;
        torch["oldc"]!["overload_reaction"] = "#STOPROBOT";
        torch["oldc"]!["underload_reaction"] = "#WARNONLY";
        f.PendingSync.SetResult(f.SyncMessage());
        await saveTask;

        Assert.Equal(LoadEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.IsEditing);
        Assert.True(f.Vm.ConfirmedLoad!.Tools.Single(t => t.ToolId == "welding_torch").LoadKnown);
    }

    [Fact]
    public async Task LongTextExportUnavailableTargetRejectedAndDeleteExistingRequiresRedConfirmation()
    {
        using var f = new LoadLongTextFixture();
        f.Vm.SelectedVariant = LoadLongTextVariant.LongTexts;
        f.Vm.SelectedLongTextSubTab = LongTextSubTab.Export;

        // USB unavailable disables Export
        f.Vm.SelectedExportTargetId = "usb_kcp";
        Assert.False(f.Vm.CanExportLongTexts);

        // Workspace Exchange valid export
        f.Vm.SelectedExportTargetId = "workspace_exchange";
        f.Vm.ExportFileName = "my_testfile";
        f.Vm.SelectedExportLanguage = "de";
        f.Vm.SelectedExportFormat = "csv";
        Assert.Equal("exchange/my_testfile.de.csv", f.Vm.DerivedExportFullFileName);
        Assert.True(f.Vm.CanExportLongTexts);
        await f.Vm.ExportLongTextsAsync();
        Assert.Contains("Export successful.", f.Vm.Notice);

        // Switch to Import with Delete existing ON -> Preflight -> RequestCommit opens Red Confirm (does NOT send commit yet)
        f.Vm.SelectedLongTextSubTab = LongTextSubTab.Import;
        f.Vm.ImportFileName = "cell_clean";
        f.Vm.SelectedImportLanguage = "de";
        f.Vm.SelectedImportFormat = "csv";
        f.Vm.DeleteExisting = true;

        Assert.True(f.Vm.CanPreflightImport);
        Assert.False(f.Vm.CanCommitImport);
        await f.Vm.PreflightImportAsync();
        Assert.NotNull(f.Vm.ImportPreview);
        Assert.True(f.Vm.CanCommitImport);

        await f.Vm.RequestImportCommitAsync();
        Assert.True(f.Vm.DeleteConfirmOpen);
        Assert.Equal(0, f.Requests.Count(r => r.GetProperty("op").GetString() == "LONGTEXT_IMPORT_COMMIT"));

        await f.Vm.ConfirmDeleteAndCommitImportAsync();
        Assert.False(f.Vm.DeleteConfirmOpen);
        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "LONGTEXT_IMPORT_COMMIT"));
        Assert.Contains("Import successful.", f.Vm.Notice);
    }

    [Fact]
    public async Task MidFlightContextDriftEntersStickyUnknownWithZeroReplayAndOperatorIsReadOnly()
    {
        using var opFix = new LoadLongTextFixture(role: "Operator", mode: "AUT");
        Assert.False(opFix.Vm.CanEditPayload);
        Assert.False(opFix.Vm.CanSavePayload);
        Assert.False(opFix.Vm.CanEditSupplementary);

        using var f = new LoadLongTextFixture(role: "Expert", mode: "T1");
        f.Vm.RestoreDefaultPayloadCommand.Execute(null);
        Assert.True(f.Vm.CanSavePayload);

        f.Pending = new();
        var saveTask = f.Vm.SavePayloadAsync();
        Assert.Equal(LoadEditState.Requested, f.Vm.State);

        f.ContextRevision++;
        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.Publish();

        Assert.Equal(LoadEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.False(f.Vm.CanDiscard);
        Assert.True(f.Vm.BlocksStart);

        f.Pending.SetResult(new IpcMessage
        {
            Type = "HMI_SIM",
            Payload = JsonSerializer.SerializeToElement(new { success = false, error = "late" })
        });
        await saveTask;
        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "LOAD_PAYLOAD_SAVE"));
        Assert.True(f.Vm.NeedsReadback);

        await f.Vm.ReadbackAsync();
        Assert.True(f.Vm.CanDiscard);
        await f.Vm.DiscardAsync();
        Assert.False(f.Vm.NeedsReadback);
        Assert.False(f.Vm.IsEditing);
    }
}
