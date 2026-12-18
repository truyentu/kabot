using System.Globalization;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotController.UI.Hmi.SystemConfig;

public enum SystemConfigVariant
{
    Variables,
    Network,
    Safety,
    EcoAuth
}

public enum VariableSubMode
{
    Configuration,
    Monitor
}

public enum SystemEditState
{
    Draft,
    Validated,
    Requested,
    Accepted,
    Complete,
    Rejected,
    Unknown
}

public sealed record SystemValidationError(string Field, string Message);

public sealed record SystemChoiceOption(string Code, string Label)
{
    public override string ToString() => Label;
}

public sealed record ServiceHmiDraftValues(
    string NicId,
    string AddressType,
    string Ip,
    string SubnetMask,
    string Gateway,
    string Dns);

public sealed record VariableRowItem(
    int Number,
    string Id,
    string Name,
    string Path,
    bool AutoRefresh)
{
    public string StatusLabel => AutoRefresh ? "AUTO" : "MAN";
}

public sealed record VariableMonitorRowItem(
    int Number,
    string Id,
    string RefreshLabel,
    string Name,
    string Path,
    string ValueDisplay,
    string StatusCode,
    string Reason)
{
    public bool IsUnsupported => StatusCode == "UNSUPPORTED";
    public bool IsUnresolved => StatusCode == "UNRESOLVED";
    public bool IsResolved => StatusCode is "SYSVAR" or "EXEC_MAP";
    public string StatusDisplay => StatusCode == "EXEC_MAP" ? "EXEC MAP" : StatusCode;
}

public sealed record VariableGroupItem(
    int Index,
    string Id,
    string Name,
    string VisibleRole,
    string EditableRole,
    int ColWidthMm,
    int RowHeightMm,
    int RowCount,
    bool IsSelected)
{
    public string TabLabel => $"{Name} ({RowCount}/25)";
    public string MonitorTabLabel => Name;
}

public sealed record VariableRowSnapshot(
    string Id,
    string Name,
    string Path,
    bool AutoRefresh,
    string ResolvedStatus,
    double? ResolvedValue,
    string ResolvedDisplay,
    string ResolvedReason);

public sealed record VariableGroupSnapshot(
    string Id,
    string Name,
    string VisibleRole,
    string EditableRole,
    int ColWidthMm,
    int RowHeightMm,
    IReadOnlyList<VariableRowSnapshot> Rows);

public sealed record VariableOverviewSnapshot(
    string Adapter,
    bool Initialized,
    string Error,
    long Version,
    string Revision,
    int MaxGroups,
    int MaxRowsPerGroup,
    bool HasExecutor,
    string LoadedProgramId,
    string ExecutorProgramName,
    string ExecutionState,
    string RefreshTransport,
    bool RuntimeVarWriteSupported,
    bool MmIsMetadataOnly,
    bool DeleteIsConfigOnly,
    IReadOnlyList<VariableGroupSnapshot> Groups)
{
    public static VariableOverviewSnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("variable_overview", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var rev = root.GetProperty("revision").GetString() ?? "";
            if (rev.Length != 64 || !rev.All(Uri.IsHexDigit)) return null;

            var groups = new List<VariableGroupSnapshot>();
            foreach (var g in root.GetProperty("groups").EnumerateArray())
            {
                var rows = new List<VariableRowSnapshot>();
                foreach (var r in g.GetProperty("rows").EnumerateArray())
                {
                    var res = r.GetProperty("resolved");
                    double? val = null;
                    if (res.TryGetProperty("value", out var vEl) && vEl.ValueKind == JsonValueKind.Number && vEl.TryGetDouble(out var dv) && double.IsFinite(dv))
                    {
                        val = dv;
                    }
                    rows.Add(new VariableRowSnapshot(
                        r.GetProperty("id").GetString() ?? "",
                        r.GetProperty("name").GetString() ?? "",
                        r.GetProperty("path").GetString() ?? "",
                        r.GetProperty("auto_refresh").GetBoolean(),
                        res.GetProperty("status").GetString() ?? "UNRESOLVED",
                        val,
                        res.TryGetProperty("display_value", out var dvStr) ? dvStr.GetString() ?? "—" : "—",
                        res.TryGetProperty("reason", out var rs) ? rs.GetString() ?? "" : ""));
                }
                groups.Add(new VariableGroupSnapshot(
                    g.GetProperty("id").GetString() ?? "",
                    g.GetProperty("name").GetString() ?? "",
                    g.GetProperty("visible_role").GetString() ?? "Operator",
                    g.GetProperty("editable_role").GetString() ?? "Expert",
                    g.GetProperty("col_width_mm").GetInt32(),
                    g.GetProperty("row_height_mm").GetInt32(),
                    rows));
            }

            var rt = root.GetProperty("runtime_context");
            var cap = root.GetProperty("capabilities");
            return new VariableOverviewSnapshot(
                root.TryGetProperty("adapter", out var ad) ? ad.GetString() ?? "CONFIG_SIM" : "CONFIG_SIM",
                root.TryGetProperty("initialized", out var init) && init.GetBoolean(),
                root.TryGetProperty("error", out var err) ? err.GetString() ?? "" : "",
                root.GetProperty("version").GetInt64(),
                rev,
                root.TryGetProperty("max_groups", out var mg) ? mg.GetInt32() : 10,
                root.TryGetProperty("max_rows_per_group", out var mr) ? mr.GetInt32() : 25,
                rt.TryGetProperty("has_executor", out var he) && he.GetBoolean(),
                rt.TryGetProperty("loaded_program_id", out var lp) ? lp.GetString() ?? "" : "",
                rt.TryGetProperty("executor_program_name", out var ep) ? ep.GetString() ?? "" : "",
                rt.TryGetProperty("execution_state", out var es) ? es.GetString() ?? "IDLE" : "IDLE",
                rt.TryGetProperty("refresh_transport", out var rf) ? rf.GetString() ?? "POLL_1HZ" : "POLL_1HZ",
                cap.TryGetProperty("runtime_var_write_supported", out var rw) && rw.GetBoolean(),
                !cap.TryGetProperty("mm_is_metadata_only", out var mm) || mm.GetBoolean(),
                !cap.TryGetProperty("delete_is_config_only", out var dc) || dc.GetBoolean(),
                groups);
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }
}

public sealed record NetworkNicRowItem(
    string Id,
    string Role,
    bool Editable,
    bool Locked,
    string SavedMode,
    string SavedScope,
    string ReservedCidr,
    string Status);

public sealed record ReservedSubnetRowItem(
    string Id,
    string Role,
    string Cidr,
    string Octet0,
    string Octet1,
    string Octet2,
    string Octet3,
    bool IsColliding)
{
    public string RoleLabel => $"{Role} ({Id})";
}

public sealed record ServiceHmiSavedState(
    string NicId,
    string AddressType,
    string Ip,
    string SubnetMask,
    string Gateway,
    string Dns,
    bool IpActive,
    bool MaskActive,
    bool GatewayActive,
    bool DnsActive);

public sealed record ActiveTransportState(
    string Mode,
    string BindAddress,
    int RepPort,
    int PubPort,
    bool HostOsNicUntouched);

public sealed record NetworkConfigSnapshot(
    string Adapter,
    bool Initialized,
    string Error,
    long Version,
    string Revision,
    bool SavedPendingLinuxApply,
    bool ActiveOnOsNic,
    IReadOnlyList<NetworkNicRowItem> Nics,
    IReadOnlyList<ReservedSubnetRowItem> ReservedSubnets,
    ServiceHmiSavedState ServiceHmi,
    ActiveTransportState ActiveTransport,
    bool NicApplySupported,
    bool ProfinetSupported,
    bool NatFilterSupported,
    int NatMaxPortsRef,
    bool RealtimeIpSupported)
{
    public static NetworkConfigSnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("network_config", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var rev = root.GetProperty("revision").GetString() ?? "";
            if (rev.Length != 64 || !rev.All(Uri.IsHexDigit)) return null;

            var nics = new List<NetworkNicRowItem>();
            foreach (var n in root.GetProperty("nics").EnumerateArray())
            {
                nics.Add(new NetworkNicRowItem(
                    n.GetProperty("id").GetString() ?? "",
                    n.GetProperty("role").GetString() ?? "",
                    n.GetProperty("editable").GetBoolean(),
                    n.GetProperty("locked").GetBoolean(),
                    n.GetProperty("saved_mode").GetString() ?? "",
                    n.GetProperty("saved_scope").GetString() ?? "",
                    n.TryGetProperty("reserved_cidr", out var rc) ? rc.GetString() ?? "" : "",
                    n.GetProperty("status").GetString() ?? ""));
            }

            var reserved = new List<ReservedSubnetRowItem>();
            foreach (var r in root.GetProperty("reserved_subnets").EnumerateArray())
            {
                var disp = r.GetProperty("display_subnet").GetString() ?? "0.0.0.x";
                var parts = disp.Split('.');
                reserved.Add(new ReservedSubnetRowItem(
                    r.GetProperty("id").GetString() ?? "",
                    r.GetProperty("role").GetString() ?? "",
                    r.GetProperty("cidr").GetString() ?? "",
                    parts.Length > 0 ? parts[0] : "0",
                    parts.Length > 1 ? parts[1] : "0",
                    parts.Length > 2 ? parts[2] : "0",
                    parts.Length > 3 ? parts[3] : "x",
                    false));
            }

            var sh = root.GetProperty("service_hmi");
            var serviceHmi = new ServiceHmiSavedState(
                sh.GetProperty("nic_id").GetString() ?? "nic_hmi",
                sh.GetProperty("address_type").GetString() ?? "FIXED",
                sh.GetProperty("ip").GetString() ?? "192.168.50.10",
                sh.GetProperty("subnet_mask").GetString() ?? "255.255.255.0",
                sh.GetProperty("gateway").GetString() ?? "192.168.50.1",
                sh.GetProperty("dns").GetString() ?? "0.0.0.0",
                sh.GetProperty("ip_active").GetBoolean(),
                sh.GetProperty("mask_active").GetBoolean(),
                sh.GetProperty("gateway_active").GetBoolean(),
                sh.GetProperty("dns_active").GetBoolean());

            var at = root.GetProperty("active_transport");
            var active = new ActiveTransportState(
                at.GetProperty("mode").GetString() ?? "LOOPBACK_SIM",
                at.GetProperty("bind_address").GetString() ?? "127.0.0.1",
                at.GetProperty("rep_port").GetInt32(),
                at.GetProperty("pub_port").GetInt32(),
                !at.TryGetProperty("host_os_nic_untouched", out var h) || h.GetBoolean());

            var cap = root.GetProperty("capabilities");
            return new NetworkConfigSnapshot(
                root.TryGetProperty("adapter", out var ad) ? ad.GetString() ?? "CONFIG_SIM" : "CONFIG_SIM",
                root.TryGetProperty("initialized", out var init) && init.GetBoolean(),
                root.TryGetProperty("error", out var err) ? err.GetString() ?? "" : "",
                root.GetProperty("version").GetInt64(),
                rev,
                !root.TryGetProperty("saved_pending_linux_apply", out var sp) || sp.GetBoolean(),
                root.TryGetProperty("active_on_os_nic", out var ao) && ao.GetBoolean(),
                nics,
                reserved,
                serviceHmi,
                active,
                cap.TryGetProperty("nic_apply_supported", out var na) && na.GetBoolean(),
                cap.TryGetProperty("profinet_supported", out var pf) && pf.GetBoolean(),
                cap.TryGetProperty("nat_filter_supported", out var nf) && nf.GetBoolean(),
                cap.TryGetProperty("nat_max_ports_source_ref", out var mp) ? mp.GetInt32() : 40,
                cap.TryGetProperty("realtime_ip_supported", out var rt) && rt.GetBoolean());
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }
}

public sealed record SafetyReferenceParamRow(string Name, string LiveDisplay, string SourceRef);
public sealed record EcoApplicabilityRow(string MotionType, string Effect, string SimStatus);

public sealed record SystemCapabilitiesSnapshot(
    bool ConfigSimOnly,
    bool NicApplySupported,
    bool ProfinetSupported,
    bool NatFilterSupported,
    bool DriverReconfigureSupported,
    bool SafetyControllerConnected,
    bool SafetyAuthorityVerified,
    bool IndependentSafetyReadbackSupported,
    bool RuntimeVarWriteSupported,
    bool EcoLevelSupported,
    bool ProductionAuthSupported);

public sealed record SystemHonestySnapshot(
    SystemCapabilitiesSnapshot Capabilities,
    string SafetyControllerStatus,
    string RequiredSafetyRole,
    bool SafetyRoleAvailable,
    string ChecksumStatus,
    string ChecksumSourceDiscrepancy,
    string BrakingMonitorNote,
    double T1CartesianCapMms,
    bool IoDriverReconfigureSupported,
    IReadOnlyList<SafetyReferenceParamRow> SafetyRefRows,
    string EcoLevelStatus,
    IReadOnlyList<EcoApplicabilityRow> EcoMatrixRows,
    string AuthContextMechanism,
    string LegacyUsersRoute,
    string ProductionAuthGate)
{
    public static SystemHonestySnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("system_config", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var c = root.GetProperty("capabilities");
            var caps = new SystemCapabilitiesSnapshot(
                c.TryGetProperty("config_sim_only", out var c1) && c1.GetBoolean(),
                c.TryGetProperty("nic_apply_supported", out var c2) && c2.GetBoolean(),
                c.TryGetProperty("profinet_supported", out var c3) && c3.GetBoolean(),
                c.TryGetProperty("nat_filter_supported", out var c4) && c4.GetBoolean(),
                c.TryGetProperty("driver_reconfigure_supported", out var c5) && c5.GetBoolean(),
                c.TryGetProperty("safety_controller_connected", out var c6) && c6.GetBoolean(),
                c.TryGetProperty("safety_authority_verified", out var c7) && c7.GetBoolean(),
                c.TryGetProperty("independent_safety_readback_supported", out var c8) && c8.GetBoolean(),
                c.TryGetProperty("runtime_var_write_supported", out var c9) && c9.GetBoolean(),
                c.TryGetProperty("eco_level_supported", out var c10) && c10.GetBoolean(),
                c.TryGetProperty("production_auth_supported", out var c11) && c11.GetBoolean());

            var sf = root.GetProperty("safety_io_honesty");
            var fnames = sf.GetProperty("checksum_source_filenames").EnumerateArray()
                .Select(e => e.GetString() ?? "").Where(s => s != "").ToArray();
            var refRows = new List<SafetyReferenceParamRow>();
            foreach (var r in sf.GetProperty("reference_parameters").EnumerateArray())
            {
                var live = r.TryGetProperty("live_value", out var lv) && lv.ValueKind == JsonValueKind.Number
                    ? lv.GetDouble().ToString("0.###", CultureInfo.InvariantCulture)
                    : "—";
                refRows.Add(new SafetyReferenceParamRow(
                    r.GetProperty("name").GetString() ?? "",
                    live,
                    r.GetProperty("source_ref").GetString() ?? ""));
            }

            var eco = root.GetProperty("eco_auth_honesty");
            var ecoRows = new List<EcoApplicabilityRow>();
            foreach (var r in eco.GetProperty("applicability_matrix").EnumerateArray())
            {
                ecoRows.Add(new EcoApplicabilityRow(
                    r.GetProperty("motion_type").GetString() ?? "",
                    r.GetProperty("effect").GetString() ?? "",
                    r.GetProperty("sim_status").GetString() ?? ""));
            }
            var auth = eco.GetProperty("auth_boundary");

            return new SystemHonestySnapshot(
                caps,
                sf.GetProperty("safety_controller_status").GetString() ?? "UNKNOWN",
                sf.GetProperty("required_role").GetString() ?? "Safety recovery",
                sf.GetProperty("safety_role_available").GetBoolean(),
                sf.GetProperty("checksum_status").GetString() ?? "UNKNOWN",
                string.Join(" vs ", fnames),
                sf.GetProperty("braking_time_monitor_note").GetString() ?? "",
                sf.GetProperty("t1_cartesian_cap_mms").GetDouble(),
                sf.GetProperty("io_driver_reconfigure").GetProperty("supported").GetBoolean(),
                refRows,
                eco.GetProperty("eco_level_status").GetString() ?? "UNSUPPORTED",
                ecoRows,
                auth.GetProperty("current_context_mechanism").GetString() ?? "",
                auth.GetProperty("legacy_users_route").GetString() ?? "UI08-USERS-R12",
                auth.GetProperty("production_gate").GetString() ?? "G10");
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }
}

internal sealed class MutableVariableRow
{
    public string Id { get; set; } = "";
    public string Name { get; set; } = "";
    public string Path { get; set; } = "";
    public bool AutoRefresh { get; set; } = true;
}

internal sealed class MutableVariableGroup
{
    public string Id { get; set; } = "";
    public string Name { get; set; } = "";
    public string VisibleRole { get; set; } = "Operator";
    public string EditableRole { get; set; } = "Expert";
    public string ColWidthMmText { get; set; } = "100";
    public string RowHeightMmText { get; set; } = "40";
    public List<MutableVariableRow> Rows { get; } = [];
}

public static class SystemConfigDocuments
{
    internal static JsonElement VariablesTarget(IReadOnlyList<MutableVariableGroup> groups)
    {
        var arr = new JsonArray();
        foreach (var g in groups)
        {
            int.TryParse(g.ColWidthMmText.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out var cw);
            int.TryParse(g.RowHeightMmText.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out var rh);
            var rows = new JsonArray();
            foreach (var r in g.Rows)
            {
                rows.Add(new JsonObject
                {
                    ["id"] = r.Id,
                    ["name"] = r.Name.Trim(),
                    ["path"] = r.Path.Trim(),
                    ["auto_refresh"] = r.AutoRefresh
                });
            }
            arr.Add(new JsonObject
            {
                ["id"] = g.Id,
                ["name"] = g.Name.Trim(),
                ["visible_role"] = g.VisibleRole,
                ["editable_role"] = g.EditableRole,
                ["col_width_mm"] = cw,
                ["row_height_mm"] = rh,
                ["rows"] = rows
            });
        }
        return JsonDocument.Parse(new JsonObject { ["groups"] = arr }.ToJsonString()).RootElement.Clone();
    }

    public static JsonElement NetworkTarget(ServiceHmiDraftValues v)
    {
        var obj = new JsonObject
        {
            ["nic_id"] = v.NicId,
            ["address_type"] = v.AddressType,
            ["ip"] = v.Ip,
            ["subnet_mask"] = v.SubnetMask,
            ["gateway"] = v.Gateway,
            ["dns"] = v.Dns
        };
        return JsonDocument.Parse(obj.ToJsonString()).RootElement.Clone();
    }
}
