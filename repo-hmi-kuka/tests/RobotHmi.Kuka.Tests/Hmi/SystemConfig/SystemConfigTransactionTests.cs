using RobotController.UI.Hmi.SystemConfig;

namespace RobotController.Tests.Hmi.SystemConfig;

public class SystemConfigTransactionTests
{
    [Fact]
    public async Task VariablesConfig_InsertDeleteMonitorAndStagedCorrelatedSave()
    {
        using var f = new SystemConfigFixture();
        Assert.NotNull(f.Vm.ConfirmedVariables);
        Assert.Equal(2, f.Vm.VarGroups.Count);
        Assert.Equal(6, f.Vm.VarConfigRows.Count);

        // Toggle to Monitor read-only sends 0 IPC writes and shows UNSUPPORTED for $ECO_LEVEL (never 0)
        f.Vm.SwitchToMonitorCommand.Execute(null);
        Assert.Equal(VariableSubMode.Monitor, f.Vm.SelectedVarSubMode);
        Assert.Empty(f.Requests);
        var ecoRow = f.Vm.VarMonitorRows.Single(r => r.Path == "$ECO_LEVEL");
        Assert.Equal("UNSUPPORTED", ecoRow.StatusCode);
        Assert.Equal("—", ecoRow.ValueDisplay);

        f.Vm.SwitchToConfigCommand.Execute(null);
        Assert.Equal(VariableSubMode.Configuration, f.Vm.SelectedVarSubMode);

        // Insert a row and adjust mm metadata + independent roles
        f.Vm.InsertRowBelowCommand.Execute(null);
        Assert.True(f.Vm.IsVarEditing);
        Assert.Equal(7, f.Vm.VarConfigRows.Count);
        f.Vm.EditRowNameInput = "Base index";
        f.Vm.EditRowPathInput = "$BASE";
        f.Vm.EditColWidthMmInput = "120";
        f.Vm.EditVisibleRole = "Expert";
        f.Vm.EditEditableRole = "Operator";
        Assert.True(f.Vm.CanSaveVariables);

        // Stage SYNC to observe Accepted before Complete
        f.PendingSync = new();
        var saveTask = f.Vm.SaveVariablesAsync();
        Assert.Equal(SystemEditState.Accepted, f.Vm.State);

        var syncReply = f.SyncMessage();
        var pending = f.PendingSync;
        f.PendingSync = null;
        pending.SetResult(syncReply);
        await saveTask;

        Assert.Equal(SystemEditState.Complete, f.Vm.State);
        Assert.False(f.Vm.IsVarEditing);
    }

    [Fact]
    public async Task NetworkConfig_RedFrameBlockFixedAndDhcpSaveDirtyLeaveAndStickyUnknownZeroReplay()
    {
        using var f = new SystemConfigFixture();
        f.Vm.SelectedVariant = SystemConfigVariant.Network;
        Assert.NotNull(f.Vm.ConfirmedNetwork);

        // Enter Variant 04 invalid mask + EtherCAT collision -> Save blocked, no clamping
        f.Vm.Ip0Input = "10";
        f.Vm.Ip1Input = "10";
        f.Vm.Ip2Input = "0";
        f.Vm.Ip3Input = "42";
        f.Vm.Mask2Input = "208";
        Assert.True(f.Vm.IsNetEditing);
        Assert.True(f.Vm.HasIpError);
        Assert.True(f.Vm.HasMaskError);
        Assert.Contains("nic_ecat", f.Vm.CollidingRoles);
        Assert.False(f.Vm.CanSaveNetwork);
        Assert.Equal("208", f.Vm.Mask2Input);

        // Dirty leave prompts Keep / Discard
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        f.Vm.KeepCommand.Execute(null);
        Assert.False(f.Vm.LeavePrompt);

        // Fix to valid 10.20.30.15 / 255.255.255.0 / GW 10.20.30.1 / DNS 0.0.0.0
        f.Vm.Ip1Input = "20";
        f.Vm.Ip2Input = "30";
        f.Vm.Ip3Input = "15";
        f.Vm.Mask2Input = "255";
        f.Vm.Gw0Input = "10";
        f.Vm.Gw1Input = "20";
        f.Vm.Gw2Input = "30";
        f.Vm.Gw3Input = "1";
        Assert.True(f.Vm.CanSaveNetwork);
        await f.Vm.SaveNetworkAsync();
        Assert.Equal(SystemEditState.Complete, f.Vm.State);

        // Mid-flight context drift during DHCP save -> sticky UNKNOWN, 0 replay, Readback before Discard
        f.Vm.NetAddressType = "DHCP";
        f.Vm.Dns0Input = "8";
        f.Vm.Dns1Input = "8";
        f.Vm.Dns2Input = "8";
        f.Vm.Dns3Input = "8";
        Assert.True(f.Vm.IsDhcpMode);
        Assert.True(f.Vm.CanSaveNetwork);

        f.Pending = new();
        var driftTask = f.Vm.SaveNetworkAsync();
        Assert.Equal(SystemEditState.Requested, f.Vm.State);

        f.ContextRevision++;
        f.Facts["role"] = "Operator";
        f.Facts["sim_mode"] = "AUT";
        f.Publish();

        Assert.Equal(SystemEditState.Unknown, f.Vm.State);
        Assert.True(f.Vm.NeedsReadback);
        Assert.False(f.Vm.CanDiscard);

        var p = f.Pending;
        f.Pending = null;
        p.SetResult(null);
        await driftTask;

        int leaveEvents = 0;
        f.Vm.LeaveRequested += () => leaveEvents++;

        Assert.Equal(1, f.Requests.Count(r => r.GetProperty("op").GetString() == "NETWORK_CONFIG_SAVE" && r.GetProperty("address_type").GetString() == "DHCP"));
        await f.Vm.ReadbackAsync();
        Assert.True(f.Vm.CanDiscard);
        await f.Vm.DiscardAsync();
        Assert.False(f.Vm.NeedsReadback);
        Assert.Equal(0, leaveEvents);

        // Restore Expert/T1, dirty draft, RequestLeave -> Discard DOES invoke LeaveRequested
        f.ContextRevision++;
        f.Facts["role"] = "Expert";
        f.Facts["sim_mode"] = "T1";
        f.Publish();
        f.Vm.Dns3Input = "9";
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        await f.Vm.DiscardAsync();
        Assert.Equal(1, leaveEvents);
    }
}
