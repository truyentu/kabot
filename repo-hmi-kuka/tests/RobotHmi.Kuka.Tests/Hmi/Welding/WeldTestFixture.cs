using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Welding;
using RobotController.Tests.Hmi.Workspace;

namespace RobotController.Tests.Hmi.Welding;

internal sealed class WeldTestFixture : IDisposable
{
    public long ClockMs = 1000;
    public long Sequence = 10;
    public long ContextRevision = 1;
    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiLaunchOptions Options { get; }
    public HmiSessionContext Session { get; }
    public WeldingWorkspaceViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];

    public WeldTestFixture(
        HmiBackendKind backend = HmiBackendKind.CoreSim,
        bool connectAndPublish = true,
        string role = "Expert",
        string mode = "T1",
        string toolRev = "revA",
        string baseRev = "revB",
        string stationRev = "revS")
    {
        Options = new HmiLaunchOptions(
            HmiMode.Approved,
            backend,
            Path.Combine(Path.GetTempPath(), "weld-test-" + Guid.NewGuid().ToString("N")),
            "tcp://127.0.0.1:15555",
            "tcp://127.0.0.1:15556");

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
            active_tool_id = "tool_1",
            active_tool_name = "WeldTorch",
            active_tool_revision = toolRev,
            active_base_id = "base_1",
            active_base_name = "FixtureTable",
            active_base_revision = baseRev,
            joints = new double[8],
            tcp_in_base = new double[6],
            tools = new object[]
            {
                new { id = "tool_1", name = "WeldTorch", revision = toolRev }
            },
            bases = new object[]
            {
                new { id = "base_1", name = "FixtureTable", revision = baseRev }
            },
            station = new
            {
                execution_ready = true,
                error = "",
                saved_revision = stationRev,
                applied_revision = stationRev,
                last_selected_binding = (object?)null,
                units = new object[]
                {
                    new
                    {
                        id = "positioner_d500",
                        name = "D500",
                        type = "positioner",
                        registry_active = false,
                        config_supported = true,
                        axes = new object[]
                        {
                            new { slot = 6, name = "E1", type = "rotary", unit = "deg", min = -180.0, max = 180.0 }
                        }
                    }
                },
                saved = new
                {
                    policy = "INDEPENDENT",
                    unit_id = "positioner_d500",
                    included = new[] { "positioner_d500" },
                    frames = new { }
                },
                applied = new
                {
                    policy = "INDEPENDENT",
                    unit_id = "positioner_d500",
                    included = new[] { "positioner_d500" },
                    frames = new { }
                }
            },
            workspace = WorkspaceTestData.Json
        }))!;

        Ipc.Setup(x => x.SendHmiRequestAsync("HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
            .Returns((string _, object payload, CancellationToken _) =>
            {
                var el = JsonSerializer.SerializeToElement(payload);
                Requests.Add(el.Clone());
                Facts["hmi_meta"] = JsonSerializer.SerializeToNode(Meta());
                return Task.FromResult<IpcMessage?>(new IpcMessage
                {
                    Type = "HMI_SIM",
                    Payload = JsonSerializer.SerializeToElement(Facts)
                });
            });

        Session = new HmiSessionContext(Ipc.Object, Options, a => a(), new ControllerStateStore(() => ClockMs));
        if (connectAndPublish)
        {
            Session.State.BeginConnection();
            Session.State.Accept("status", Meta(), JsonSerializer.SerializeToElement(new { ready = true }), true);
            Publish();
        }

        Vm = new WeldingWorkspaceViewModel(Session, Options, () => ClockMs);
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

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
