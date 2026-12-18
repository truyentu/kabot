using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Workspace;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.SystemConfig;

namespace RobotController.Tests.Hmi.SystemConfig;

public static class SystemConfigTestData
{
    public static JsonNode VariableOverviewJson(long version = 1, string? revision = null, string loadedProg = "WELD_01.src") =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            initialized = true,
            error = "",
            version,
            revision = revision ?? new string('A', 64),
            max_groups = 10,
            max_rows_per_group = 25,
            supported_roles = new[] { "Operator", "Expert" },
            supported_sysvars = new[] { "$OV_PRO", "$VEL.CP", "$ACC.CP", "$APO.CDIS", "$APO.CPTP", "$TOOL", "$BASE" },
            runtime_context = new
            {
                has_executor = true,
                loaded_program_id = loadedProg,
                executor_program_name = "WELD_01",
                execution_state = "PAUSED",
                refresh_transport = "POLL_1HZ"
            },
            groups = new object[]
            {
                new
                {
                    id = "grp_info",
                    name = "Info",
                    visible_role = "Operator",
                    editable_role = "Expert",
                    col_width_mm = 100,
                    row_height_mm = 40,
                    rows = new object[]
                    {
                        new { id = "row_1", name = "Program override", path = "$OV_PRO", auto_refresh = true, resolved = new { status = "SYSVAR", value = (double?)100.0, display_value = "100", reason = "" } },
                        new { id = "row_2", name = "CP velocity", path = "$VEL.CP", auto_refresh = true, resolved = new { status = "SYSVAR", value = (double?)2.0, display_value = "2.000", reason = "" } },
                        new { id = "row_3", name = "Seam counter", path = "/R1/WELD_01/seam_cnt", auto_refresh = false, resolved = new { status = "EXEC_MAP", value = (double?)4.0, display_value = "4", reason = "" } },
                        new { id = "row_4", name = "Active tool index", path = "$TOOL", auto_refresh = true, resolved = new { status = "SYSVAR", value = (double?)1.0, display_value = "1", reason = "" } },
                        new { id = "row_5", name = "Other prog var", path = "/R1/PART_B/offset_z", auto_refresh = false, resolved = new { status = "UNRESOLVED", value = (double?)null, display_value = "—", reason = "Program 'PART_B' is not currently loaded" } },
                        new { id = "row_6", name = "ECO mode", path = "$ECO_LEVEL", auto_refresh = true, resolved = new { status = "UNSUPPORTED", value = (double?)null, display_value = "—", reason = "Unsupported in SIM Executor (never faked as numeric 0)" } }
                    }
                },
                new
                {
                    id = "grp_weld",
                    name = "WeldMon",
                    visible_role = "Operator",
                    editable_role = "Expert",
                    col_width_mm = 100,
                    row_height_mm = 40,
                    rows = new object[]
                    {
                        new { id = "w_1", name = "CP acceleration", path = "$ACC.CP", auto_refresh = true, resolved = new { status = "SYSVAR", value = (double?)1.0, display_value = "1.000", reason = "" } }
                    }
                }
            },
            capabilities = new
            {
                config_sim_only = true,
                mm_is_metadata_only = true,
                delete_is_config_only = true,
                runtime_var_write_supported = false,
                eco_level_supported = false
            }
        }))!;

    public static JsonNode NetworkConfigJson(long version = 1, string? revision = null, string addressType = "FIXED") =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            initialized = true,
            error = "",
            version,
            revision = revision ?? new string('B', 64),
            target_hardware = "HP IPC + Intel i350 (4-NIC role model; no KUKA virtual5/virtual6)",
            saved_pending_linux_apply = true,
            active_on_os_nic = false,
            nics = new object[]
            {
                new { id = "nic_hmi", role = "Service-HMI", editable = true, locked = false, saved_mode = addressType == "FIXED" ? "Fixed IP" : "DHCP", saved_scope = addressType == "FIXED" ? "192.168.50.10/24" : "DHCP (DNS 8.8.8.8)", reserved_cidr = "", status = "EDITABLE" },
                new { id = "nic_ecat", role = "EtherCAT", editable = false, locked = true, saved_mode = "Isolated L2", saved_scope = "10.10.0.0/24 (reserved)", reserved_cidr = "10.10.0.0/24", status = "LOCK" },
                new { id = "nic_scan", role = "Scanner", editable = false, locked = true, saved_mode = "Sensor LAN", saved_scope = "10.10.1.0/24 (reserved)", reserved_cidr = "10.10.1.0/24", status = "LOCK" },
                new { id = "nic_spare", role = "Spare", editable = false, locked = true, saved_mode = "Unassigned", saved_scope = "—", reserved_cidr = "", status = "UNUSED" }
            },
            reserved_subnets = new object[]
            {
                new { id = "nic_ecat", role = "EtherCAT", cidr = "10.10.0.0/24", display_subnet = "10.10.0.x" },
                new { id = "nic_scan", role = "Scanner", cidr = "10.10.1.0/24", display_subnet = "10.10.1.x" },
                new { id = "loopback_sim", role = "Loopback SIM", cidr = "127.0.0.0/8", display_subnet = "127.0.0.x" }
            },
            service_hmi = new
            {
                nic_id = "nic_hmi",
                address_type = addressType,
                ip = "192.168.50.10",
                subnet_mask = "255.255.255.0",
                gateway = "192.168.50.1",
                dns = addressType == "DHCP" ? "8.8.8.8" : "0.0.0.0",
                ip_active = addressType == "FIXED",
                mask_active = addressType == "FIXED",
                gateway_active = addressType == "FIXED",
                dns_active = true
            },
            active_transport = new
            {
                mode = "LOOPBACK_SIM",
                bind_address = "127.0.0.1",
                rep_port = 5555,
                pub_port = 5556,
                host_os_nic_untouched = true
            },
            capabilities = new
            {
                config_sim_only = true,
                nic_apply_supported = false,
                profinet_supported = false,
                nat_filter_supported = false,
                nat_max_ports_source_ref = 40,
                realtime_ip_supported = false
            }
        }))!;

    public static JsonNode SystemHonestyJson(string role = "Expert", string mode = "T1") =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            capabilities = new
            {
                config_sim_only = true,
                nic_apply_supported = false,
                profinet_supported = false,
                nat_filter_supported = false,
                driver_reconfigure_supported = false,
                safety_controller_connected = false,
                safety_authority_verified = false,
                independent_safety_readback_supported = false,
                runtime_var_write_supported = false,
                eco_level_supported = false,
                production_auth_supported = false
            },
            safety_io_honesty = new
            {
                safety_controller_status = "UNKNOWN",
                required_role = "Safety recovery",
                safety_role_available = false,
                checksum_status = "UNKNOWN",
                checksum_source_filenames = new[] { "SGTLCRC.XML", "SCTLCRC.XML" },
                braking_time_monitor_note = "Monitoring ramp only (106% -> 10.6% + 300ms hold) != trajectory deceleration (STOP 1/2 open BUG#16)",
                t1_cartesian_cap_mms = 250.0,
                t1_cartesian_cap_independent = true,
                reference_parameters = new object[]
                {
                    new { name = "Braking time", live_value = (double?)null, source_ref = "1,500 ms (max axis)" },
                    new { name = "Max vel T1 (rot)", live_value = (double?)null, source_ref = "1..100 deg/s (30)" },
                    new { name = "Max vel T1 (lin)", live_value = (double?)null, source_ref = "1..1500 mm/s (250)" },
                    new { name = "Pos tol (rot/lin)", live_value = (double?)null, source_ref = "0.01 deg / 0.1 mm" }
                },
                io_driver_reconfigure = new
                {
                    supported = false,
                    transient_outputs_zero_warning = true,
                    r11_sim_map_untouched = true,
                    io_bits_mutated = false
                }
            },
            eco_auth_honesty = new
            {
                eco_level_status = "UNSUPPORTED",
                zero_equals_off = false,
                eco_enum_values = new[] { "#OFF", "#LOW", "#MIDDLE", "#HIGH" },
                preconditions = new[] { "$ADAP_ACC <> #NONE", "$OPT_MOVE <> #NONE" },
                applicability_matrix = new object[]
                {
                    new { motion_type = "PTP / PTP spline (block & individual)", effect = "Yes", sim_status = "UNSUPPORTED" },
                    new { motion_type = "LIN / CIRC / CP spline (w/o higher profile)", effect = "No", sim_status = "NOT AFFECTED" },
                    new { motion_type = "CP spline (with higher motion profile)", effect = "Yes", sim_status = "UNSUPPORTED" },
                    new { motion_type = "BCO / Const-vel spline / Time block / Reset", effect = "Inactive / Auto-OFF", sim_status = "SPEC RULE" }
                },
                auth_boundary = new
                {
                    current_sim_role = role,
                    current_sim_mode = mode,
                    current_context_mechanism = "HMI_SIM CONTEXT (test switch, not crypto auth)",
                    legacy_users_route = "UI08-USERS-R12",
                    production_gate = "G10"
                }
            }
        }))!;
}

internal sealed class SystemConfigFixture : IDisposable
{
    public long Clock = 0;
    public long Sequence = 30;
    public long ContextRevision = 1;
    private int _revTick = 1;

    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiSessionContext Session { get; }
    public SystemConfigViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public bool ApplyReadback = true;
    public string? RejectNextMessage;

    public SystemConfigFixture(string role = "Expert", string mode = "T1")
    {
        Facts = JsonNode.Parse(JsonSerializer.Serialize(new
        {
            success = true,
            hmi_api = 1,
            hmi_meta = Meta(),
            driver_name = "FirmwareSimulator",
            role,
            sim_mode = mode,
            loaded = (object?)null,
            loaded_usable = false,
            worker_active = false,
            jog_moving = false,
            pose_valid = true,
            virtual_enable = false,
            start_held = false,
            execution_state = "IDLE",
            run_token = "",
            hold_token = "",
            jog_error = "",
            phase = "NONE",
            sample_frame = "TCP_IN_BASE",
            stop_fence = 0,
            jog_fence = 0,
            current_line = 0,
            model_id = "ma2010",
            active_tool_id = "welding_torch",
            active_tool_name = "MIG Welding Torch",
            active_base_id = "welding_table",
            active_base_name = "Welding Table",
            joints = new double[8],
            tcp_in_base = new double[6],
            tools = Array.Empty<object>(),
            bases = Array.Empty<object>(),
            workspace = WorkspaceTestData.Json,
            variable_overview = SystemConfigTestData.VariableOverviewJson(),
            network_config = SystemConfigTestData.NetworkConfigJson(),
            system_config = SystemConfigTestData.SystemHonestyJson(role, mode)
        }))!;

        Session = new(Ipc.Object, new(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b"), a => a(), new(() => Clock));
        Session.State.BeginConnection();
        Session.State.Accept("status", Meta(), JsonSerializer.SerializeToElement(new { ready = true }), true);
        Publish();

        Ipc.Setup(x => x.SendHmiRequestAsync("HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
            .Returns((string _, object payload, CancellationToken _) => Reply(JsonSerializer.SerializeToElement(payload)));
        Vm = new(Session, new(() => Clock));
    }

    public HmiMetadata Meta() => new()
    {
        Schema = 1,
        SourceSession = "SIM",
        SourceSequence = ++Sequence,
        ContextRevision = ContextRevision,
        CapabilityRevision = 1,
        Quality = "VALID"
    };

    public void Publish()
    {
        var meta = Meta();
        Facts["hmi_meta"] = JsonSerializer.SerializeToNode(meta);
        Session.State.Accept("hmi", meta, JsonSerializer.SerializeToElement(Facts));
    }

    private Task<IpcMessage?> Reply(JsonElement payload)
    {
        Requests.Add(payload.Clone());
        var op = payload.GetProperty("op").GetString()!;
        if (op == "SYNC")
        {
            if (PendingSync != null) return PendingSync.Task;
            return Task.FromResult<IpcMessage?>(SyncMessage());
        }
        if (Pending != null) return Pending.Task;
        if (RejectNextMessage != null)
        {
            var err = RejectNextMessage;
            RejectNextMessage = null;
            return Task.FromResult<IpcMessage?>(new IpcMessage
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = false, accepted = false, error = err })
            });
        }
        return Task.FromResult<IpcMessage?>(HandleOp(op, payload));
    }

    public IpcMessage SyncMessage()
    {
        Facts["hmi_meta"] = JsonSerializer.SerializeToNode(Meta());
        return new() { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(Facts) };
    }

    private IpcMessage HandleOp(string op, JsonElement payload)
    {
        var revHex = (_revTick++).ToString("X").PadLeft(64, 'E');
        if (op == "VARIABLE_OVERVIEW_SYNC")
        {
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = true, adapter = "CONFIG_SIM", variable_overview = Facts["variable_overview"], hmi_meta = Meta() })
            };
        }
        if (op == "VARIABLE_OVERVIEW_SAVE")
        {
            var vo = Facts["variable_overview"]!.DeepClone();
            vo["version"] = vo["version"]!.GetValue<long>() + 1;
            vo["revision"] = revHex;
            var newGroups = new JsonArray();
            foreach (var g in payload.GetProperty("groups").EnumerateArray())
            {
                var gObj = JsonNode.Parse(g.GetRawText())!.AsObject();
                foreach (var r in gObj["rows"]!.AsArray())
                {
                    r!.AsObject()["resolved"] = JsonNode.Parse("""{"status":"SYSVAR","value":1.0,"display_value":"1","reason":""}""");
                }
                newGroups.Add(gObj);
            }
            vo["groups"] = newGroups;
            if (ApplyReadback) Facts["variable_overview"] = vo.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true, domain = "variable_overview", revision = revHex, hmi_meta = Meta(), variable_overview = vo })
            };
        }
        if (op == "NETWORK_CONFIG_SAVE")
        {
            var nc = Facts["network_config"]!.DeepClone();
            nc["version"] = nc["version"]!.GetValue<long>() + 1;
            nc["revision"] = revHex;
            var addrType = payload.GetProperty("address_type").GetString()!;
            var sh = nc["service_hmi"]!.AsObject();
            sh["address_type"] = addrType;
            sh["ip"] = payload.GetProperty("ip").GetString()!;
            sh["subnet_mask"] = payload.GetProperty("subnet_mask").GetString()!;
            sh["gateway"] = payload.GetProperty("gateway").GetString()!;
            sh["dns"] = payload.GetProperty("dns").GetString()!;
            sh["ip_active"] = addrType == "FIXED";
            sh["mask_active"] = addrType == "FIXED";
            sh["gateway_active"] = addrType == "FIXED";
            if (ApplyReadback) Facts["network_config"] = nc.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true, domain = "network_config", revision = revHex, hmi_meta = Meta(), network_config = nc })
            };
        }
        return new() { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(new { success = false, accepted = false, error = "unknown op" }) };
    }

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
