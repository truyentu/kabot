using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Workspace;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Load;

namespace RobotController.Tests.Hmi.Load;

public static class LoadLongTextTestData
{
    public static JsonNode LoadJson(long version = 1, string? revision = null, bool torchKnown = false) =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            initialized = true,
            error = "",
            version,
            revision = revision ?? new string('A', 64),
            model_id = "ma2010",
            rated_payload_kg = 10.0,
            tools = new object[]
            {
                new
                {
                    tool_id = "tool_default",
                    tool_name = "No Tool",
                    read_only = true,
                    tcp_xyz_mm = new[] { 0.0, 0.0, 0.0 },
                    tcp_abc_deg = new[] { 0.0, 0.0, 0.0 },
                    load_known = false,
                    provenance = "SYSTEM_LOCKED",
                    advisory_over_rated = false,
                    mass_kg = (double?)null,
                    cog_mm = (double[]?)null,
                    inertia_abc_deg = (double[]?)null,
                    inertia_j_kgm2 = (double[]?)null,
                    oldc = new
                    {
                        enabled = false,
                        overload_reaction = "#NONE",
                        underload_reaction = "#NONE",
                        ldc_result = "#NONE",
                        nullframe_source_rule = new
                        {
                            overload_reaction = "#STOPROBOT",
                            underload_reaction = "#WARNONLY",
                            note = "KSS 8.3 PDF 151 NULLFRAME fixed rule (tool_default != hardware KUKA NULLFRAME)"
                        }
                    }
                },
                new
                {
                    tool_id = "welding_torch",
                    tool_name = "MIG Welding Torch",
                    read_only = false,
                    tcp_xyz_mm = new[] { 0.0, 0.0, 180.0 },
                    tcp_abc_deg = new[] { 0.0, 15.0, 0.0 },
                    load_known = torchKnown,
                    provenance = torchKnown ? "MANUAL_CONFIG" : "UNSET",
                    advisory_over_rated = false,
                    mass_kg = torchKnown ? (double?)2.5 : null,
                    cog_mm = torchKnown ? new[] { 0.0, 0.0, 90.0 } : null,
                    inertia_abc_deg = torchKnown ? new[] { 0.0, 15.0, 0.0 } : null,
                    inertia_j_kgm2 = torchKnown ? new[] { 0.012, 0.018, 0.006 } : null,
                    oldc = new
                    {
                        enabled = torchKnown,
                        overload_reaction = torchKnown ? "#STOPROBOT" : "#NONE",
                        underload_reaction = torchKnown ? "#WARNONLY" : "#NONE",
                        ldc_result = "#NONE"
                    }
                },
                new
                {
                    tool_id = "gripper_2finger",
                    tool_name = "2-Finger Gripper",
                    read_only = false,
                    tcp_xyz_mm = new[] { 0.0, 0.0, 120.0 },
                    tcp_abc_deg = new[] { 0.0, 0.0, 0.0 },
                    load_known = false,
                    provenance = "UNSET",
                    advisory_over_rated = false,
                    mass_kg = (double?)null,
                    cog_mm = (double[]?)null,
                    inertia_abc_deg = (double[]?)null,
                    inertia_j_kgm2 = (double[]?)null,
                    oldc = new
                    {
                        enabled = false,
                        overload_reaction = "#NONE",
                        underload_reaction = "#NONE",
                        ldc_result = "#NONE"
                    }
                }
            },
            supplementary_loads = new object[]
            {
                new { mount_axis = "A1", reference_frame = "ROBROOT @ A1=0°", posture_definition_only = true, load_known = false, provenance = "UNSET", mass_kg = (double?)null, cog_mm = (double[]?)null, inertia_abc_deg = (double[]?)null, inertia_j_kgm2 = (double[]?)null },
                new { mount_axis = "A2", reference_frame = "ROBROOT @ A2=-90°", posture_definition_only = true, load_known = false, provenance = "UNSET", mass_kg = (double?)null, cog_mm = (double[]?)null, inertia_abc_deg = (double[]?)null, inertia_j_kgm2 = (double[]?)null },
                new { mount_axis = "A3", reference_frame = "FLANGE @ A4=A5=A6=0°", posture_definition_only = true, load_known = false, provenance = "UNSET", mass_kg = (double?)null, cog_mm = (double[]?)null, inertia_abc_deg = (double[]?)null, inertia_j_kgm2 = (double[]?)null }
            },
            robot_default = new
            {
                mass_kg = 10.0,
                cog_mm = new[] { 0.0, 0.0, 100.0 },
                inertia_abc_deg = new[] { 0.0, 0.0, 0.0 },
                inertia_j_kgm2 = new[] { 0.050, 0.050, 0.050 },
                provenance = "ROBOT_DEFAULT_SIM"
            },
            supplementary_default = new
            {
                mass_kg = 0.0,
                cog_mm = new[] { 0.0, 0.0, 0.0 },
                inertia_abc_deg = new[] { 0.0, 0.0, 0.0 },
                inertia_j_kgm2 = new[] { 0.0, 0.0, 0.0 },
                provenance = "ROBOT_DEFAULT_SIM"
            },
            capabilities = new
            {
                config_sim_only = true,
                rated_payload_kg = 10.0,
                inertia_unit = "kg*m^2",
                inertia_unit_proposal = true,
                kuka_load_signoff_verified = false,
                load_determination_supported = false,
                dynamic_torque_model_active = false,
                stop2_braking_supported = false,
                ldc_loaded = false,
                krl_ldc_runtime_syntax_supported = false,
                tool_default_is_hardware_nullframe = false
            }
        }))!;

    public static JsonNode LongTextsJson(long version = 1, string? revision = null) =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            initialized = true,
            error = "",
            version,
            revision = revision ?? new string('B', 64),
            languages = new[] { "en", "de", "vi" },
            locale_counts = new { en = 4, de = 4, vi = 4 },
            targets = new object[]
            {
                new { id = "workspace_exchange", label = "Workspace Exchange (SIM)", available = true, reason = "" },
                new { id = "usb_kcp", label = "USB (KCP)", available = false, reason = "USB (KCP) storage not mounted in SIM" },
                new { id = "network", label = "Network", available = false, reason = "Network share not configured in SIM" }
            },
            exchange_files = new[] { "exchange/line2_labels.de.csv" },
            catalog = new object[]
            {
                new { category = "DI", index = 0, r11_owner = "SYS (RO)", labels = new { en = "E-Stop (unverified)", de = "Not-Halt", vi = "Dừng khẩn" } },
                new { category = "DO", index = 6, r11_owner = "PROCESS", labels = new { en = "Wire feed", de = "Drahtvorschub", vi = "Cấp dây hàn" } },
                new { category = "DO", index = 13, r11_owner = "SPARE (SIM)", labels = new { en = "Spare 1", de = "Reserve 1", vi = "Dự phòng 1" } },
                new { category = "FLAG", index = 1, r11_owner = "LABEL", labels = new { en = "WeldPermit", de = "SchweissFreigabe", vi = "Cho phép hàn" } }
            },
            last_export = (object?)null,
            last_import = (object?)null,
            capabilities = new
            {
                config_sim_only = true,
                io_bits_mutated = false,
                r11_sim_map_untouched = true,
                usb_available = false,
                network_available = false,
                sandbox_dir = "HmiLongTexts/exchange"
            }
        }))!;
}

internal sealed class LoadLongTextFixture : IDisposable
{
    public long Clock = 0;
    public long Sequence = 20;
    public long ContextRevision = 1;
    private int _revTick = 1;

    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiSessionContext Session { get; }
    public LoadLongTextViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public bool ApplyReadback = true;
    public string? RejectNextMessage;

    public LoadLongTextFixture(string role = "Expert", string mode = "T1", bool torchKnown = false)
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
            load_data = LoadLongTextTestData.LoadJson(torchKnown: torchKnown),
            long_texts = LoadLongTextTestData.LongTextsJson()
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
                Payload = JsonSerializer.SerializeToElement(new { success = false, accepted = false, valid = false, error = err })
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
        var revHex = (_revTick++).ToString("X").PadLeft(64, 'D');
        if (op == "LOAD_PAYLOAD_SAVE")
        {
            var ld = Facts["load_data"]!.DeepClone();
            ld["version"] = ld["version"]!.GetValue<long>() + 1;
            ld["revision"] = revHex;
            var toolId = payload.GetProperty("tool_id").GetString()!;
            foreach (var t in ld["tools"]!.AsArray())
            {
                if (t!["tool_id"]!.GetValue<string>() != toolId) continue;
                var known = payload.GetProperty("load_known").GetBoolean();
                t["load_known"] = known;
                t["provenance"] = known ? payload.GetProperty("provenance").GetString() : "UNSET";
                t["mass_kg"] = known ? payload.GetProperty("mass_kg").GetDouble() : null;
                t["cog_mm"] = known ? JsonNode.Parse(payload.GetProperty("cog_mm").GetRawText()) : null;
                t["inertia_abc_deg"] = known ? JsonNode.Parse(payload.GetProperty("inertia_abc_deg").GetRawText()) : null;
                t["inertia_j_kgm2"] = known ? JsonNode.Parse(payload.GetProperty("inertia_j_kgm2").GetRawText()) : null;
                var o = payload.GetProperty("oldc");
                t["oldc"]!["enabled"] = o.GetProperty("enabled").GetBoolean();
                t["oldc"]!["overload_reaction"] = o.GetProperty("overload_reaction").GetString();
                t["oldc"]!["underload_reaction"] = o.GetProperty("underload_reaction").GetString();
                t["oldc"]!["ldc_result"] = "#NONE";
            }
            if (ApplyReadback) Facts["load_data"] = ld.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true, domain = "load_payload", revision = revHex, hmi_meta = Meta(), load_data = ld })
            };
        }
        if (op == "LOAD_SUPPLEMENTARY_SAVE")
        {
            var ld = Facts["load_data"]!.DeepClone();
            ld["version"] = ld["version"]!.GetValue<long>() + 1;
            ld["revision"] = revHex;
            var axis = payload.GetProperty("mount_axis").GetString()!;
            foreach (var s in ld["supplementary_loads"]!.AsArray())
            {
                if (s!["mount_axis"]!.GetValue<string>() != axis) continue;
                var known = payload.GetProperty("load_known").GetBoolean();
                s["load_known"] = known;
                s["provenance"] = known ? payload.GetProperty("provenance").GetString() : "UNSET";
                s["mass_kg"] = known ? payload.GetProperty("mass_kg").GetDouble() : null;
                s["cog_mm"] = known ? JsonNode.Parse(payload.GetProperty("cog_mm").GetRawText()) : null;
                s["inertia_abc_deg"] = known ? JsonNode.Parse(payload.GetProperty("inertia_abc_deg").GetRawText()) : null;
                s["inertia_j_kgm2"] = known ? JsonNode.Parse(payload.GetProperty("inertia_j_kgm2").GetRawText()) : null;
            }
            if (ApplyReadback) Facts["load_data"] = ld.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true, domain = "load_supplementary", revision = revHex, hmi_meta = Meta(), load_data = ld })
            };
        }
        if (op == "LONGTEXT_EXPORT")
        {
            var lt = Facts["long_texts"]!.DeepClone();
            lt["version"] = lt["version"]!.GetValue<long>() + 1;
            lt["revision"] = revHex;
            var lang = payload.GetProperty("language").GetString()!;
            var fmt = payload.GetProperty("format").GetString()!;
            var fn = payload.GetProperty("file_name").GetString()!;
            var rel = $"exchange/{fn}.{lang}.{fmt}";
            var exp = JsonNode.Parse(JsonSerializer.Serialize(new
            {
                target = "workspace_exchange",
                file_name = fn,
                relative_path = rel,
                language = lang,
                format = fmt,
                row_count = lang == "all" ? 12 : 4,
                file_sha256 = new string('F', 64)
            }));
            lt["last_export"] = exp!.DeepClone();
            if (ApplyReadback) Facts["long_texts"] = lt.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true, domain = "longtext_export", revision = revHex, hmi_meta = Meta(), export_result = exp, long_texts = lt })
            };
        }
        if (op == "LONGTEXT_IMPORT_PREVIEW")
        {
            var del = payload.GetProperty("delete_existing").GetBoolean();
            var lang = payload.GetProperty("language").GetString()!;
            var fmt = payload.GetProperty("format").GetString()!;
            var fn = payload.GetProperty("file_name").GetString()!;
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new
                {
                    success = true,
                    accepted = true,
                    valid = true,
                    adapter = "CONFIG_SIM",
                    catalog_revision = Facts["long_texts"]!["revision"]!.GetValue<string>(),
                    preview_token = new string('9', 64),
                    relative_path = $"exchange/{fn}.{lang}.{fmt}",
                    file_sha256 = new string('8', 64),
                    language = lang,
                    format = fmt,
                    delete_existing = del,
                    requires_delete_confirmation = del,
                    existing_scope_count = 4,
                    incoming_count = 2,
                    overwrite_count = 1,
                    add_count = 1,
                    retain_count = del ? 0 : 3,
                    delete_count = del ? 4 : 0,
                    diff_rows = new object[]
                    {
                        new { category = "DO", index = 13, language = lang == "all" ? "de" : lang, action = "OVERWRITE", current_text = "Reserve 1", incoming_text = "Spanner_Auf" },
                        new { category = "FLAG", index = 2, language = lang == "all" ? "de" : lang, action = "ADD", current_text = (string?)null, incoming_text = "TeilGespannt" }
                    },
                    hmi_meta = Meta()
                })
            };
        }
        if (op == "LONGTEXT_IMPORT_COMMIT")
        {
            var lt = Facts["long_texts"]!.DeepClone();
            lt["version"] = lt["version"]!.GetValue<long>() + 1;
            lt["revision"] = revHex;
            var del = payload.GetProperty("delete_existing").GetBoolean();
            var lang = payload.GetProperty("language").GetString()!;
            var fmt = payload.GetProperty("format").GetString()!;
            var fn = payload.GetProperty("file_name").GetString()!;
            var sum = JsonNode.Parse(JsonSerializer.Serialize(new
            {
                source = "workspace_exchange",
                file_name = fn,
                relative_path = $"exchange/{fn}.{lang}.{fmt}",
                language = lang,
                format = fmt,
                delete_existing = del,
                file_sha256 = new string('8', 64),
                incoming_count = 2,
                overwrite_count = 1,
                add_count = 1,
                retain_count = del ? 0 : 3,
                delete_count = del ? 4 : 0
            }));
            lt["last_import"] = sum!.DeepClone();
            if (ApplyReadback) Facts["long_texts"] = lt.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true, domain = "longtext_import", revision = revHex, hmi_meta = Meta(), applied_summary = sum, long_texts = lt })
            };
        }
        return new() { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(new { success = false, error = "unknown op" }) };
    }

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
