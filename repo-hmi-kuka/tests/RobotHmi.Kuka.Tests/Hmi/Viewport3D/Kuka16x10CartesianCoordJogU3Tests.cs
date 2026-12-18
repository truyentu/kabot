using System.Diagnostics;
using System.IO;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Threading;
using RobotController.UI;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Jog;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Viewport3D;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.Viewport3D;

[Collection("Live3ProcessE2E")]
public sealed class Kuka16x10CartesianCoordJogU3Tests
{
    private sealed class InterceptingTransport : IHmiIpcTransport
    {
        private readonly InMemoryMockTransport _inner;
        public Func<string, string, JsonObject?, IpcEnvelopeDto?>? OverrideHandler { get; set; }
        public List<(string Type, string CorrelationId, JsonObject? Payload)> RecordedRequests { get; } = [];

        public InterceptingTransport(MockServerOptions? options = null) => _inner = new InMemoryMockTransport(options);
        public bool IsConnected => _inner.IsConnected;
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => _inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            RecordedRequests.Add((type, correlationId, payload is null ? null : (JsonObject)payload.DeepClone()));
            if (OverrideHandler?.Invoke(type, correlationId, payload) is { } custom) return custom;
            return _inner.SendRequest(type, correlationId, payload, timeoutMs);
        }
    }

    private static Task RunStaAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var th = new Thread(() =>
        {
            Exception? captured = null;
            try
            {
                var disp = Dispatcher.CurrentDispatcher;
                SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
                var frame = new DispatcherFrame();
                _ = RunAsync();
                try { if (frame.Continue) Dispatcher.PushFrame(frame); } catch (Exception ex) { captured ??= ex; }
                try { disp.InvokeShutdown(); } catch (Exception ex) { captured ??= ex; }
                async Task RunAsync()
                {
                    try { await action(); }
                    catch (Exception ex) { captured = ex; }
                    finally { frame.Continue = false; }
                }
            }
            catch (Exception ex) { captured ??= ex; }
            if (captured is not null) tcs.TrySetException(captured);
            else tcs.TrySetResult();
        }) { IsBackground = true };
        th.SetApartmentState(ApartmentState.STA);
        th.Start();
        return tcs.Task;
    }

    private static T? FindDescendant<T>(DependencyObject root) where T : DependencyObject
    {
        int n = VisualTreeHelper.GetChildrenCount(root);
        for (int i = 0; i < n; i++)
        {
            var c = VisualTreeHelper.GetChild(root, i);
            if (c is T hit) return hit;
            if (FindDescendant<T>(c) is { } sub) return sub;
        }
        return null;
    }

    [Fact]
    public async Task JogCartesian_ProjectsVectorsByIdentity_RWorldBase_AndRWorldTcp_AndRejectsOrientationAndInvalidArgs()
    {
        using var tr = new InterceptingTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 6, ArmDof: 6));
        double[] tcpRpy = [0.0, Math.PI / 2.0, Math.PI / 2.0]; // R_world_tcp = Rz(90)*Ry(90)
        // Rotated base: Rz(+90 deg) around Z, origin (100, 200, 50): +X_base -> +Y_world, +Y_base -> -X_world, +Z_base -> +Z_world
        double[] rotBase16 = [0, -1, 0, 100, 1, 0, 0, 200, 0, 0, 1, 50, 0, 0, 0, 1];
        bool serveCalibBase = true;
        tr.OverrideHandler = (type, cid, _) =>
        {
            if (type == "GET_JOINT_POSITIONS")
            {
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "JOINT_POSITIONS", cid, 100, new JsonObject
                {
                    ["ok"] = true, ["q_rad"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), ["qd_rad_s"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                    ["active_joints"] = 6, ["arm_dof"] = 6, ["joint_kind_mask11"] = 0,
                    ["q11"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                    ["qd11"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                    ["q_min11"] = new JsonArray(-3.14, -3.14, -3.14, -3.14, -3.14, -3.14, 0.0, 0.0, 0.0, 0.0, 0.0),
                    ["q_max11"] = new JsonArray(3.14, 3.14, 3.14, 3.14, 3.14, 3.14, 0.0, 0.0, 0.0, 0.0, 0.0),
                    ["tcp_id"] = "welding_torch", ["frame_id"] = "base",
                    ["tcp_xyz_mm"] = new JsonArray(500.0, 100.0, 400.0),
                    ["tcp_rpy_rad"] = new JsonArray(tcpRpy[0], tcpRpy[1], tcpRpy[2])
                });
            }
            if (type == "GET_CALIBRATION_STATE" && serveCalibBase)
            {
                var arr = new JsonArray();
                foreach (var v in rotBase16) arr.Add(v);
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "CALIBRATION_STATE", cid, 100, new JsonObject
                {
                    ["ok"] = true, ["configured"] = true, ["frame_revision"] = 2UL,
                    ["frames"] = new JsonArray(new JsonObject { ["frame_id"] = "wp_rot90", ["parent_id"] = "base", ["transform_parent_to_frame"] = arr })
                });
            }
            return null;
        };

        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
        Assert.NotNull(await adapter.GetStatusAsync());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());

        // 1) WORLD: v_world = I * (20, 0, 0) = (20, 0, 0)
        var rWorld = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", axis = 0, direction = 1, step_mm = 20.0 });
        Assert.True(rWorld!.Payload.GetProperty("success").GetBoolean(), rWorld.Payload.ToString());
        Assert.InRange(rWorld.Payload.GetProperty("dx_mm").GetDouble(), 19.999, 20.001);
        Assert.InRange(Math.Abs(rWorld.Payload.GetProperty("dy_mm").GetDouble()), 0.0, 1e-6);
        Assert.InRange(Math.Abs(rWorld.Payload.GetProperty("dz_mm").GetDouble()), 0.0, 1e-6);
        await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_STOP" });

        // 2) TOOL: R_world_tcp = Rz(90)*Ry(90) -> tool +Z=(0,0,1) maps to R*(0,0,1)=(0,1,0); tool +X=(1,0,0) maps to (0,0,-1)
        var rToolZ = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "TOOL", axis = 2, direction = 1, step_mm = 15.0 });
        Assert.True(rToolZ!.Payload.GetProperty("success").GetBoolean(), rToolZ.Payload.ToString());
        var expectedToolZ = Mat3d.FromRpy(new Vec3d(tcpRpy[0], tcpRpy[1], tcpRpy[2])).Multiply(new Vec3d(0, 0, 15.0));
        Assert.True(Math.Abs(rToolZ.Payload.GetProperty("dx_mm").GetDouble() - expectedToolZ.X) < 1e-6);
        Assert.True(Math.Abs(rToolZ.Payload.GetProperty("dy_mm").GetDouble() - expectedToolZ.Y) < 1e-6);
        Assert.True(Math.Abs(rToolZ.Payload.GetProperty("dz_mm").GetDouble() - expectedToolZ.Z) < 1e-6);
        await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_STOP" });

        // 3) BASE: select wp_rot90 -> +X_base=(10,0,0) maps to +Y_world=(0,10,0), and SYNC tcp_in_base != tcp_in_world
        var selBase = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "BASE", id = "wp_rot90" });
        Assert.True(selBase!.Payload.GetProperty("success").GetBoolean());
        var sync = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SYNC" });
        var tib = sync!.Payload.GetProperty("tcp_in_base").EnumerateArray().Select(x => x.GetDouble()).ToArray();
        var tiw = sync.Payload.GetProperty("tcp_in_world").EnumerateArray().Select(x => x.GetDouble()).ToArray();
        // World TCP=(500,100,400), Base origin=(100,200,50) Rz(+90): delta=(400,-100,350), R^T*delta=(-100,-400,350)
        Assert.InRange(tiw[0], 499.99, 500.01);
        Assert.InRange(tib[0], -100.01, -99.99);
        Assert.InRange(tib[1], -400.01, -399.99);
        Assert.InRange(tib[2], 349.99, 350.01);

        var rBaseX = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "BASE", axis = 0, direction = 1, step_mm = 10.0 });
        Assert.True(rBaseX!.Payload.GetProperty("success").GetBoolean(), rBaseX.Payload.ToString());
        Assert.InRange(Math.Abs(rBaseX.Payload.GetProperty("dx_mm").GetDouble()), 0.0, 1e-6);
        Assert.InRange(rBaseX.Payload.GetProperty("dy_mm").GetDouble(), 9.999, 10.001);
        Assert.InRange(Math.Abs(rBaseX.Payload.GetProperty("dz_mm").GetDouble()), 0.0, 1e-6);
        await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_STOP" });

        // 4) BASE missing on daemon -> fail-closed ACTIVE_BASE_TRANSFORM_UNAVAILABLE (0 JOG_CARTESIAN sent)
        //    and SYNC reports active_base_transform_valid=false; FRAME_USE to nonexistent base also fails closed
        serveCalibBase = false;
        var badFrameUse = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "BASE", id = "nonexistent_base" });
        Assert.False(badFrameUse!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("ACTIVE_BASE_TRANSFORM_UNAVAILABLE", badFrameUse.Payload.GetProperty("error").GetString());
        int sentBefore = tr.RecordedRequests.Count(r => r.Type == "JOG_CARTESIAN");
        var rBaseMissing = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "BASE", axis = 0, direction = 1, step_mm = 10.0 });
        Assert.False(rBaseMissing!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("ACTIVE_BASE_TRANSFORM_UNAVAILABLE", rBaseMissing.Payload.GetProperty("error").GetString());
        Assert.Equal(sentBefore, tr.RecordedRequests.Count(r => r.Type == "JOG_CARTESIAN"));
        var syncAfterLostBase = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SYNC" });
        Assert.False(syncAfterLostBase!.Payload.GetProperty("active_base_transform_valid").GetBoolean());

        // 5) Direct vector mode (dx_mm/dy_mm/dz_mm) in WORLD + conflict checks (hasAxis && hasVec, step_mm && distance_mm)
        var rVec = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", dx_mm = 3.0, dy_mm = 4.0, dz_mm = 0.0 });
        Assert.True(rVec!.Payload.GetProperty("success").GetBoolean(), rVec.Payload.ToString());
        Assert.InRange(rVec.Payload.GetProperty("dx_mm").GetDouble(), 2.999, 3.001);
        Assert.InRange(rVec.Payload.GetProperty("dy_mm").GetDouble(), 3.999, 4.001);
        await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_STOP" });
        int sentAfterVec = tr.RecordedRequests.Count(r => r.Type == "JOG_CARTESIAN");

        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", axis = 0, direction = 1, dx_mm = 5.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", axis = 0, direction = 1, step_mm = 10.0, distance_mm = 50.0 }))!.Payload.GetProperty("success").GetBoolean());

        // 6) ORI LOCK (axes 3/4/5 and da_deg/db_deg/dc_deg) & invalid args -> fail-closed (0 JOG_CARTESIAN sent)
        foreach (int oriAxis in new[] { 3, 4, 5 })
        {
            var rOri = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", axis = oriAxis, direction = 1, step_mm = 5.0 });
            Assert.False(rOri!.Payload.GetProperty("success").GetBoolean());
            Assert.Equal("CARTESIAN_ORIENTATION_JOG_UNSUPPORTED", rOri.Payload.GetProperty("error").GetString());
        }
        var rDa = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", dx_mm = 5.0, da_deg = 2.0 });
        Assert.False(rDa!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("CARTESIAN_ORIENTATION_JOG_UNSUPPORTED", rDa.Payload.GetProperty("error").GetString());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "JOINT", axis = 0, direction = 1 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", axis = 0, direction = 1, speed_scale = 0.5 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_CARTESIAN", frame = "WORLD", axis = 0, direction = 1, step_mm = 250.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal(sentAfterVec, tr.RecordedRequests.Count(r => r.Type == "JOG_CARTESIAN"));
    }

    [Fact]
    public void FrameTransform_PropertyAndAdversarial_NormInvarianceRoundTripAndRowMajor16Guards()
    {
        var rng = new Random(20261213);
        for (int i = 0; i < 40; i++)
        {
            var baseRpy = new Vec3d((rng.NextDouble() - 0.5) * 3.0, (rng.NextDouble() - 0.5) * 1.4, (rng.NextDouble() - 0.5) * 6.0);
            var tcpRpy = new Vec3d((rng.NextDouble() - 0.5) * 3.0, (rng.NextDouble() - 0.5) * 1.4, (rng.NextDouble() - 0.5) * 6.0);
            var basePos = new Vec3d((rng.NextDouble() - 0.5) * 800, (rng.NextDouble() - 0.5) * 800, rng.NextDouble() * 400);
            var tcpPos = new Vec3d((rng.NextDouble() - 0.5) * 900, (rng.NextDouble() - 0.5) * 900, 100 + rng.NextDouble() * 600);
            var tWb = RigidTransform3d.FromXyzRpy(basePos, baseRpy);
            var tWt = RigidTransform3d.FromXyzRpy(tcpPos, tcpRpy);

            var vLocal = new Vec3d((rng.NextDouble() - 0.5) * 100, (rng.NextDouble() - 0.5) * 100, (rng.NextDouble() - 0.5) * 100);
            Assert.True(Math.Abs(tWb.R.Multiply(vLocal).Length - vLocal.Length) < 1e-9);
            Assert.True(Math.Abs(tWt.R.Multiply(vLocal).Length - vLocal.Length) < 1e-9);

            var tBt = tWb.Inverse().Multiply(tWt);
            var reconstructed = tWb.Multiply(RigidTransform3d.FromXyzRpy(tBt.P, tBt.R.ToRpy()));
            Assert.True((reconstructed.P - tWt.P).Length < 1e-6);

            var m16 = new JsonArray(
                tWb.R.M00, tWb.R.M01, tWb.R.M02, tWb.P.X,
                tWb.R.M10, tWb.R.M11, tWb.R.M12, tWb.P.Y,
                tWb.R.M20, tWb.R.M21, tWb.R.M22, tWb.P.Z,
                0.0, 0.0, 0.0, 1.0);
            Assert.True(HmiSimOpTranslator.TryParseRowMajor16(m16, out var parsed));
            Assert.True((parsed.P - tWb.P).Length < 1e-9);
        }

        // Adversarial TryParseRowMajor16 cases: reflection det=-1, non-orthonormal scale, bad bottom row, translation > 1e6
        Assert.False(HmiSimOpTranslator.TryParseRowMajor16(new JsonArray(-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1), out _));
        Assert.False(HmiSimOpTranslator.TryParseRowMajor16(new JsonArray(1.01, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1), out _));
        Assert.False(HmiSimOpTranslator.TryParseRowMajor16(new JsonArray(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1), out _));
        Assert.False(HmiSimOpTranslator.TryParseRowMajor16(new JsonArray(1, 0, 0, 2e6, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1), out _));
        Assert.False(HmiSimOpTranslator.TryParseRowMajor16(new JsonArray(1, 0, 0, 0), out _));
    }

    [Fact]
    public async Task JogRtcpCoordinated_ForwardsValidArgsAndEnforcesFailClosedSafetyGuards()
    {
        using var tr = new InterceptingTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 8, ArmDof: 6));
        tr.OverrideHandler = (type, cid, pl) => type == "JOG_RTCP_COORDINATED"
            ? new IpcEnvelopeDto(IpcCodec.SchemaV11, "RTCP_COORDINATED_JOG_STARTED", cid, 200, new JsonObject
            {
                ["ok"] = true, ["mode"] = pl?["mode"]?.GetValue<string>() ?? "LOCKED_TCP_POSITIONER",
                ["total_steps"] = 350, ["max_base_tcp_speed_mm_s"] = 42.0, ["max_wp_tcp_speed_mm_s"] = 0.0, ["max_locked_tcp_pos_err_mm"] = 0.012
            })
            : null;
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        Assert.True(await adapter.ConnectAsync("inmem://rep", "inmem://pub"));
        Assert.NotNull(await adapter.GetStatusAsync());

        // Requires virtual Enable (T1 deadman)
        var noEn = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 5.0 });
        Assert.False(noEn!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", noEn.Payload.GetProperty("error").GetString());

        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());

        // Valid LOCKED_TCP_POSITIONER with degrees converted to radians
        var ok = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 10.0, delta_e2_deg = -5.0, duration_s = 0.5, speed_scale = 0.2 });
        Assert.True(ok!.Payload.GetProperty("success").GetBoolean(), ok.Payload.ToString());
        Assert.Equal(350, ok.Payload.GetProperty("total_steps").GetInt32());
        var sent = tr.RecordedRequests.Last(r => r.Type == "JOG_RTCP_COORDINATED");
        Assert.InRange(sent.Payload!["delta_e1_rad"]!.GetValue<double>(), HmiUnits.DegToRad(10.0) - 1e-9, HmiUnits.DegToRad(10.0) + 1e-9);
        Assert.InRange(sent.Payload["delta_e2_rad"]!.GetValue<double>(), HmiUnits.DegToRad(-5.0) - 1e-9, HmiUnits.DegToRad(-5.0) + 1e-9);

        // Valid WORKPIECE_TWIST with twist_wp_mm_rad_s + unit seam_normal_wp
        var okTwist = await adapter.SendHmiRequestAsync("HMI_SIM", new
        {
            op = "JOG_RTCP_COORDINATED", mode = "WORKPIECE_TWIST", duration_s = 0.4, speed_scale = 0.2,
            twist_wp_mm_rad_s = new[] { 10.0, 0.0, 0.0, 0.0, 0.0, 0.1 }, seam_normal_wp = new[] { 0.0, 0.0, 1.0 }
        });
        Assert.True(okTwist!.Payload.GetProperty("success").GetBoolean(), okTwist.Payload.ToString());

        // Invalid: zero delta / twist in LOCKED_TCP_POSITIONER, duration_s > 2.0, speed_scale > 0.25, bad mode, T2 mode
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 0.0, delta_e2_deg = 0.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 0.0, twist_wp_mm_rad_s = new[] { 0.0, 0, 0, 0, 0, 0 } }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 5.0, duration_s = 2.5 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 5.0, speed_scale = 0.4 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "UNKNOWN_MODE", delta_e1_deg = 5.0 }))!.Payload.GetProperty("success").GetBoolean());
        Assert.False((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "WORKPIECE_TWIST" }))!.Payload.GetProperty("success").GetBoolean());

        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SET_MODE", sim_mode = "T2" }))!.Payload.GetProperty("success").GetBoolean());
        var t2Rej = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 5.0 });
        Assert.False(t2Rej!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("MODE_FORBIDDEN_REQUIRES_T1", t2Rej.Payload.GetProperty("error").GetString());
    }

    [Fact]
    public async Task RightJogRail_Coord1To1CartesianMode_SyncsXyzLiveJog_AbcOriLock_E1_AndF058()
    {
        string tmpWs = Path.Combine(Path.GetTempPath(), $"kuka_u3_rail_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpWs);
        try
        {
            await RunStaAsync(async () =>
            {
                using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 7, ArmDof: 6, JointKindMask11: 1 << 6));
                using var ipc = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, tmpWs, "inmem://rep", "inmem://pub");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, ipc);
                try
                {
                    var host = (Grid)shell.Content;
                    host.Measure(new Size(1312, 904));
                    host.Arrange(new Rect(0, 0, 1312, 904));
                    host.UpdateLayout();

                    var native = (Grid)shell.FindName("NativeViewport");
                    var rail = FindDescendant<RightJogRailView>(native)!;

                    await session.ConnectAsync();
                    await EnsureFreshSyncAsync(ipc, session);
                    await vm.SyncTechPackHostTickAsync();
                    ipc.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    await EnsureFreshSyncAsync(ipc, session);
                    rail.Render();
                    Assert.Equal("JOINT", vm.JogFrameLabel);
                    Assert.Equal("J1", rail.GetAxisNameText(1));
                    Assert.Equal("1:1 JOG OK", rail.StatusHeaderText.Text);

                    // Switch COORD 1:1 -> WORLD: slots 1..3 = X/Y/Z (mm, hit-testable), slots 4..6 = A/B/C (deg, ORI LOCK), slot 7 = E1
                    vm.CycleJogFrameCommand.Execute(null);
                    rail.Render();
                    Assert.Equal("WORLD", vm.JogFrameLabel);
                    Assert.Equal("WORLD · XYZ", rail.StatusHeaderText.Text);
                    Assert.Equal(["X", "Y", "Z", "A", "B", "C", "E1"], Enumerable.Range(1, 7).Select(rail.GetAxisNameText).ToArray());
                    Assert.Contains("mm", rail.GetAxisValueText(1), StringComparison.Ordinal);
                    Assert.Contains("°", rail.GetAxisValueText(4), StringComparison.Ordinal);
                    Assert.True(rail.IsSlotHitTestable(1) && rail.IsSlotHitTestable(2) && rail.IsSlotHitTestable(3) && rail.IsSlotHitTestable(7));
                    Assert.False(rail.IsSlotHitTestable(4) || rail.IsSlotHitTestable(5) || rail.IsSlotHitTestable(6));
                    Assert.Equal("ORI LOCK", rail.GetAxisBadgeText(4));
                    Assert.Equal("ORI LOCK", rail.GetAxisBadgeText(5));
                    Assert.Equal("ORI LOCK", rail.GetAxisBadgeText(6));

                    // Live Cartesian jog on slot 1 (X+) -> dispatches JOG_CARTESIAN + JOG_KEEPALIVE + JOG_STOP
                    await rail.PressHoldSlotAsync(1, +1);
                    Assert.True(vm.Jog.HasIntent);
                    Assert.True(vm.Jog.IsCartesianHold);
                    Assert.Equal("WORLD", vm.Jog.HeldFrame);
                    Assert.Equal(0, vm.Jog.HeldAxis);
                    await vm.Jog.TickAsync();
                    Assert.Contains("JOG_CARTESIAN", tr.SentCommands);
                    Assert.Contains("JOG_KEEPALIVE", tr.SentCommands);

                    // Cycling COORD 1:1 mid-jog -> immediately stops jog (JOG_STOP) and moves to BASE
                    int stopBefore = tr.SentCommands.Count(c => c == "JOG_STOP");
                    vm.CycleJogFrameCommand.Execute(null);
                    await Task.Delay(30);
                    rail.Render();
                    Assert.Equal("BASE", vm.JogFrameLabel);
                    Assert.Equal("BASE · XYZ", rail.StatusHeaderText.Text);
                    Assert.False(vm.Jog.HasIntent);
                    Assert.True(tr.SentCommands.Count(c => c == "JOG_STOP") > stopBefore);

                    // Programmatic press on ORI LOCK slot 4 (A+) -> fail-closed, 0 RPC
                    int cartBefore = tr.SentCommands.Count(c => c == "JOG_CARTESIAN");
                    await rail.PressHoldSlotAsync(4, +1);
                    Assert.False(vm.Jog.HasIntent);
                    Assert.Contains("ORI LOCK", vm.JogError, StringComparison.Ordinal);
                    Assert.Equal(cartBefore, tr.SentCommands.Count(c => c == "JOG_CARTESIAN"));

                    // Slot 7 (E1) still joint-jogs while COORD 1:1 is BASE
                    int jointBefore = tr.SentCommands.Count(c => c == "JOG_JOINT");
                    await rail.PressHoldSlotAsync(7, +1);
                    Assert.True(vm.Jog.HasIntent);
                    Assert.False(vm.Jog.IsCartesianHold);
                    Assert.Equal(6, vm.Jog.HeldAxis);
                    Assert.Equal(jointBefore + 1, tr.SentCommands.Count(c => c == "JOG_JOINT"));
                    await rail.ReleaseSlotAsync();

                    // Verify CELL LOCK (UI06-CELL-PACKAGE-16X10) blocks Cartesian jog on RightJogRailView
                    vm.OpenCellPackageCommand.Execute(null);
                    rail.Render();
                    Assert.Equal("CELL LOCK", rail.StatusHeaderText.Text);
                    Assert.False(rail.IsSlotHitTestable(1));
                    int cartInCell = tr.SentCommands.Count(c => c == "JOG_CARTESIAN");
                    await rail.PressHoldSlotAsync(1, +1);
                    Assert.False(vm.Jog.HasIntent);
                    Assert.Equal(cartInCell, tr.SentCommands.Count(c => c == "JOG_CARTESIAN"));
                    vm.NavigateCommand.Execute("UI03-NAVIGATOR-R05");
                    await EnsureFreshSyncAsync(ipc, session);
                    ipc.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    await EnsureFreshSyncAsync(ipc, session);

                    // Sudden F058 disconnect <= 250 ms while in TOOL Cartesian mode
                    vm.CycleJogFrameCommand.Execute(null);
                    rail.Render();
                    Assert.Equal("TOOL", vm.JogFrameLabel);
                    await rail.PressHoldSlotAsync(3, -1);
                    Assert.True(vm.Jog.IsCartesianHold);
                    var sw = Stopwatch.StartNew();
                    tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
                    _ = await ipc.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await vm.SyncTechPackHostTickAsync();
                    rail.Render();
                    sw.Stop();
                    Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"F058 took {sw.Elapsed.TotalMilliseconds:F2} ms");
                    Assert.Equal("F058 LOCK", rail.StatusHeaderText.Text);
                    Assert.Equal("—", rail.GetAxisValueText(1));
                    Assert.False(rail.IsSlotHitTestable(1));
                    Assert.False(vm.Jog.HasIntent);
                }
                finally { shell.Close(); vm.Dispose(); }
            });
        }
        finally { try { if (Directory.Exists(tmpWs)) Directory.Delete(tmpWs, true); } catch { } }
    }

    [Fact]
    public async Task RightJogRail_AbcExactMapping_InvalidBaseFailClosed_AndStopDuringBeginCompensatingJogStop()
    {
        string tmpWs = Path.Combine(Path.GetTempPath(), $"kuka_u3_abc_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpWs);
        try
        {
            await RunStaAsync(async () =>
            {
                using var tr = new InterceptingTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 6, ArmDof: 6));
                double rx = HmiUnits.DegToRad(12.3), ry = HmiUnits.DegToRad(-24.5), rz = HmiUnits.DegToRad(67.8);
                bool serveBase = true;
                double[] base16 = [1, 0, 0, 50, 0, 1, 0, 20, 0, 0, 1, 10, 0, 0, 0, 1];
                tr.OverrideHandler = (type, cid, _) =>
                {
                    if (type == "GET_JOINT_POSITIONS")
                    {
                        return new IpcEnvelopeDto(IpcCodec.SchemaV11, "JOINT_POSITIONS", cid, 100, new JsonObject
                        {
                            ["ok"] = true, ["q_rad"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), ["qd_rad_s"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                            ["active_joints"] = 6, ["arm_dof"] = 6, ["joint_kind_mask11"] = 0,
                            ["q11"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                            ["qd11"] = new JsonArray(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                            ["q_min11"] = new JsonArray(-3.14, -3.14, -3.14, -3.14, -3.14, -3.14, 0.0, 0.0, 0.0, 0.0, 0.0),
                            ["q_max11"] = new JsonArray(3.14, 3.14, 3.14, 3.14, 3.14, 3.14, 0.0, 0.0, 0.0, 0.0, 0.0),
                            ["tcp_id"] = "torch", ["frame_id"] = "base",
                            ["tcp_xyz_mm"] = new JsonArray(410.2, -55.4, 320.6), ["tcp_rpy_rad"] = new JsonArray(rx, ry, rz)
                        });
                    }
                    if (type == "GET_CALIBRATION_STATE" && serveBase)
                    {
                        var arr = new JsonArray(); foreach (var v in base16) arr.Add(v);
                        return new IpcEnvelopeDto(IpcCodec.SchemaV11, "CALIBRATION_STATE", cid, 100, new JsonObject
                        {
                            ["ok"] = true, ["configured"] = true, ["frame_revision"] = 1UL,
                            ["frames"] = new JsonArray(
                                new JsonObject { ["frame_id"] = 12345, ["parent_id"] = "base", ["transform_parent_to_frame"] = arr.DeepClone() },
                                new JsonObject { ["frame_id"] = "wp_bad_parent", ["parent_id"] = "tool0", ["transform_parent_to_frame"] = arr.DeepClone() },
                                new JsonObject { ["frame_id"] = "wp_ok", ["parent_id"] = "base", ["transform_parent_to_frame"] = arr })
                        });
                    }
                    return null;
                };

                using var ipc = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, tmpWs, "inmem://rep", "inmem://pub");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, ipc);
                try
                {
                    var host = (Grid)shell.Content;
                    host.Measure(new Size(1312, 904)); host.Arrange(new Rect(0, 0, 1312, 904)); host.UpdateLayout();
                    var rail = FindDescendant<RightJogRailView>((Grid)shell.FindName("NativeViewport"))!;

                    await session.ConnectAsync();
                    await EnsureFreshSyncAsync(ipc, session);
                    ipc.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    await EnsureFreshSyncAsync(ipc, session);

                    // 1) Exact A/B/C ZYX mapping on RightJogRailView: A=rz(67.8°), B=ry(-24.5°), C=rx(12.3°)
                    vm.CycleJogFrameCommand.Execute(null); // WORLD
                    rail.Render();
                    Assert.Equal("410.2 mm", rail.GetAxisValueText(1));
                    Assert.Equal("-55.4 mm", rail.GetAxisValueText(2));
                    Assert.Equal("320.6 mm", rail.GetAxisValueText(3));
                    Assert.Equal("67.8°", rail.GetAxisValueText(4));
                    Assert.Equal("-24.5°", rail.GetAxisValueText(5));
                    Assert.Equal("12.3°", rail.GetAxisValueText(6));

                    // 2) Non-identity parent_id rejected; valid wp_ok accepted; if daemon loses wp_ok -> HUD fails closed ("—", not hit-testable)
                    Assert.False((await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "FRAME_USE", kind = "BASE", id = "wp_bad_parent" }))!.Payload.GetProperty("success").GetBoolean());
                    Assert.True((await session.Runtime.SendAsync("FRAME_USE", new() { ["kind"] = "BASE", ["id"] = "wp_ok" })).GetProperty("success").GetBoolean());
                    vm.CycleJogFrameCommand.Execute(null); // BASE
                    rail.Render();
                    Assert.Equal("360.2 mm", rail.GetAxisValueText(1));
                    Assert.True(rail.IsSlotHitTestable(1));

                    serveBase = false;
                    await rail.PressHoldSlotAsync(1, +1);
                    Assert.False(vm.Jog.HasIntent);
                    await EnsureFreshSyncAsync(ipc, session);
                    rail.Render();
                    Assert.Equal("—", rail.GetAxisValueText(1));
                    Assert.False(rail.IsSlotHitTestable(1));

                    // 3) Stop-during-Begin race -> compensating JOG_STOP dispatched even if StopAsync ran while BeginCartesianAsync was in flight
                    vm.CycleJogFrameCommand.Execute(null); // TOOL
                    await EnsureFreshSyncAsync(ipc, session);
                    int stopsBefore = tr.RecordedRequests.Count(r => r.Type == "JOG_STOP");
                    Task beginTask = vm.Jog.BeginCartesianAsync("TOOL", 0, +1);
                    await vm.Jog.StopAsync();
                    await beginTask;
                    Assert.False(vm.Jog.HasIntent);
                    Assert.True(tr.RecordedRequests.Count(r => r.Type == "JOG_STOP") >= stopsBefore + 2, "Expected compensating JOG_STOP after Stop-during-Begin race");
                }
                finally { shell.Close(); vm.Dispose(); }
            });
        }
        finally { try { if (Directory.Exists(tmpWs)) Directory.Delete(tmpWs, true); } catch { } }
    }

    [Fact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_CartesianJogWorldToolBase_OriLock_RtcpGuard_AndF058Kill()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string realPkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR")
            ?? Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(realPkgDir), $"Packages dir not found: {realPkgDir}");

        string runRoot = Path.Combine(Path.GetTempPath(), $"kuka_u3_3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools"), dataDir = Path.Combine(runRoot, "data");
        string pinDir = Path.Combine(runRoot, "pins"), hmiWs = Path.Combine(runRoot, "hmi_ws"), percDir = Path.Combine(dataDir, "perc");
        string ctlReady = Path.Combine(runRoot, "ctl_ready.json"), ctlStop = Path.Combine(runRoot, "ctl.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { jobsDir, toolsDir, dataDir, pinDir, hmiWs, percDir }) Directory.CreateDirectory(d);

        string dName = Path.GetFileNameWithoutExtension(daemonExe), pName = Path.GetFileNameWithoutExtension(percExe);
        Process? percProc = null, daemonProc = null;
        int percPid = -1, daemonPid = -1;
        try
        {
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" }) percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to start perception daemon.");
            percPid = percProc.Id;
            string percEp = WaitReadyJsonField(percReady, percProc, percProc.StandardError.ReadToEndAsync(), "rep_endpoint", 8000);

            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", realPkgDir,
                "--initial-model", "kuka_kr10r1420", "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataDir,
                "--session-id", "sess_kuka_u3", "--operator-id", "op_kuka_u3", "--ready-file", ctlReady, "--stop-file", ctlStop,
                "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500", "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            }) ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            daemonPid = daemonProc.Id;
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(ctlReady, daemonProc, ctlErr, "pub_endpoint", 8000);

            await RunStaAsync(async () =>
            {
                using var adapter = new GenericDaemonIpcAdapter(staleTimeoutMs: 250, requestTimeoutMs: 2500);
                var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, hmiWs, repEp, pubEp, realPkgDir, "kuka_kr10r1420.yaml");
                var (shell, vm, session) = App.CreateApprovedShell(opts, Dispatcher.CurrentDispatcher, adapter);
                try
                {
                    var host = (Grid)shell.Content;
                    host.Measure(new Size(1312, 904)); host.Arrange(new Rect(0, 0, 1312, 904)); host.UpdateLayout();
                    var twin = (KukaTwinObserverView)shell.FindName("TwinObserver");
                    var rail = FindDescendant<RightJogRailView>((Grid)shell.FindName("NativeViewport"))!;

                    await session.ConnectAsync();
                    await EnsureFreshSyncAsync(adapter, session);
                    await vm.SyncTechPackHostTickAsync();
                    var startHome = adapter.Client.SendRaw("START_HOMING", new JsonObject { ["speed_scale"] = 0.2 });
                    Assert.True(startHome.IsOk, $"START_HOMING failed: {startHome.ErrorCode} {startHome.ErrorDetail}");
                    await WaitIdleAsync(adapter, session, 12000);

                    // 0.000 mm FK parity check
                    await vm.SyncTechPackHostTickAsync();
                    var wireTcp = adapter.LastSnapshot.JointPositions!.TcpXyzMm!;
                    double fkErr = (vm.TechPackHost.LastFk!.WorldTcp.P - new Vec3d(wireTcp[0], wireTcp[1], wireTcp[2])).Length;
                    Assert.True(fkErr <= 1e-4, $"FK parity error: {fkErr:E3} mm");

                    // Calibrate a 90 deg Z-rotated Base frame on daemon: +X_base -> +Y_world, +Y_base -> -X_world, +Z_base -> +Z_world
                    var cad4 = new JsonArray(new JsonArray(0.0, 0.0, 0.0), new JsonArray(60.0, 0.0, 0.0), new JsonArray(0.0, 60.0, 0.0), new JsonArray(20.0, 20.0, 25.0));
                    var tcp4 = new JsonArray(
                        new JsonArray(wireTcp[0], wireTcp[1], wireTcp[2] - 40.0),
                        new JsonArray(wireTcp[0], wireTcp[1] + 60.0, wireTcp[2] - 40.0),
                        new JsonArray(wireTcp[0] - 60.0, wireTcp[1], wireTcp[2] - 40.0),
                        new JsonArray(wireTcp[0] - 20.0, wireTcp[1] + 20.0, wireTcp[2] - 15.0));
                    var calEnv = adapter.Client.SendRaw("CALIBRATE_BASE_INDIRECT_4PT", new JsonObject { ["frame_id"] = "wp_u3_rot90", ["cad_points_wp_mm"] = cad4, ["tcp_points_base_mm"] = tcp4, ["max_error_mm"] = 1.5 });
                    Assert.True(calEnv.IsOk, $"CALIBRATE_BASE_INDIRECT_4PT failed: {calEnv.ErrorCode} {calEnv.ErrorDetail}");
                    await EnsureFreshSyncAsync(adapter, session);
                    var useBase = await session.Runtime.SendAsync("FRAME_USE", new() { ["kind"] = "BASE", ["id"] = "wp_u3_rot90" });
                    Assert.True(useBase.GetProperty("success").GetBoolean());

                    // Engage T1 Deadman
                    await EnsureFreshSyncAsync(adapter, session);
                    adapter.SetWindowFocus(true);
                    await vm.ToggleDeadmanEnableAsync();
                    Assert.True(vm.IsDeadmanHeld, $"ToggleDeadmanEnable failed: banner={adapter.LastSafetyBanner.State}:{adapter.LastSafetyBanner.Reason}");
                    await EnsureFreshSyncAsync(adapter, session);

                    // 1) WORLD +Z jog via RightJogRailView -> actual TCP moves along World +Z
                    vm.CycleJogFrameCommand.Execute(null); // WORLD
                    rail.Render();
                    Assert.Equal("WORLD", vm.JogFrameLabel);
                    var p0 = VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!);
                    await rail.PressHoldSlotAsync(3, +1);
                    Assert.True(vm.Jog.HasIntent, $"WORLD +Z jog failed: {vm.Jog.Error}");
                    for (int k = 0; k < 5; k++) { await Task.Delay(35); await session.Runtime.SyncAsync(); await vm.Jog.TickAsync(); }
                    await rail.ReleaseSlotAsync();
                    await WaitIdleAsync(adapter, session, 4000);
                    var dWorld = VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!) - p0;
                    Assert.True(dWorld.Z > 0.5 && Math.Abs(dWorld.X) < 0.25 && Math.Abs(dWorld.Y) < 0.25, $"Unexpected WORLD +Z delta: {dWorld}");

                    // 2) BASE +X jog on wp_u3_rot90 -> actual TCP moves along World +Y!
                    vm.CycleJogFrameCommand.Execute(null); // BASE
                    rail.Render();
                    Assert.Equal("BASE", vm.JogFrameLabel);
                    var p1 = VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!);
                    await rail.PressHoldSlotAsync(1, +1);
                    Assert.True(vm.Jog.HasIntent, $"BASE +X jog failed: err='{vm.Jog.Error}', locked={vm.IsRightRailLocked}, dm={vm.IsDeadmanHeld}, fresh={session.Runtime.Fresh}, qual={session.Quality}, hmiErr='{session.Runtime.LastError}', banner={adapter.LastSafetyBanner.State}:{adapter.LastSafetyBanner.Reason}");
                    for (int k = 0; k < 5; k++) { await Task.Delay(35); await session.Runtime.SyncAsync(); await vm.Jog.TickAsync(); }
                    await rail.ReleaseSlotAsync();
                    await WaitIdleAsync(adapter, session, 4000);
                    var dBase = VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!) - p1;
                    Assert.True(dBase.Y > 0.5 && Math.Abs(dBase.X) < 0.25 && Math.Abs(dBase.Z) < 0.25, $"Unexpected BASE(rot90) +X delta: {dBase}");

                    // 3) TOOL +Z jog -> actual TCP moves along R_world_tcp * (0,0,1)
                    vm.CycleJogFrameCommand.Execute(null); // TOOL
                    rail.Render();
                    Assert.Equal("TOOL", vm.JogFrameLabel);
                    var p2 = VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!);
                    var rpy2 = adapter.LastSnapshot.JointPositions!.TcpRpyRad!;
                    var expectedToolDir = Mat3d.FromRpy(new Vec3d(rpy2[0], rpy2[1], rpy2[2])).Multiply(new Vec3d(0, 0, 1)).Normalize();
                    await rail.PressHoldSlotAsync(3, +1);
                    Assert.True(vm.Jog.HasIntent, $"TOOL +Z jog failed: err='{vm.Jog.Error}', locked={vm.IsRightRailLocked}, dm={vm.IsDeadmanHeld}, fresh={session.Runtime.Fresh}, qual={session.Quality}, hmiErr='{session.Runtime.LastError}', banner={adapter.LastSafetyBanner.State}:{adapter.LastSafetyBanner.Reason}");
                    for (int k = 0; k < 5; k++) { await Task.Delay(35); await session.Runtime.SyncAsync(); await vm.Jog.TickAsync(); }
                    await rail.ReleaseSlotAsync();
                    await WaitIdleAsync(adapter, session, 4000);
                    var dTool = VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!) - p2;
                    Assert.True(dTool.Length > 0.5, $"Expected TOOL +Z movement > 0.5 mm, got {dTool.Length:F3} mm");
                    double toolCos = Vec3d.Dot(dTool.Normalize(), expectedToolDir);
                    Assert.True(toolCos > 0.995, $"TOOL +Z direction mismatch: cos={toolCos:F4}, dTool={dTool}, expectedDir={expectedToolDir}");

                    // 4) ORI LOCK on slot 4 (A+) -> 0 motion; JOG_RTCP_COORDINATED on 6-DOF -> fail-closed PREFLIGHT_FAILED
                    var p3 = VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!);
                    await rail.PressHoldSlotAsync(4, +1);
                    Assert.False(vm.Jog.HasIntent);
                    await session.Runtime.SyncAsync();
                    Assert.True((VecOf(adapter.LastSnapshot.JointPositions!.TcpXyzMm!) - p3).Length < 1e-6);
                    var rtcp6 = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "JOG_RTCP_COORDINATED", mode = "LOCKED_TCP_POSITIONER", delta_e1_deg = 5.0 });
                    Assert.False(rtcp6!.Payload.GetProperty("success").GetBoolean());

                    // 5) Sudden kill -> F058 <= 250 ms
                    await rail.PressHoldSlotAsync(1, +1);
                    var killSw = Stopwatch.StartNew();
                    daemonProc.Kill(entireProcessTree: true);
                    Assert.True(daemonProc.WaitForExit(3000));
                    _ = await adapter.GetStatusAsync();
                    await session.Runtime.SyncAsync();
                    await vm.SyncTechPackHostTickAsync();
                    rail.Render();
                    killSw.Stop();
                    Assert.Equal("F058 LOCK", rail.StatusHeaderText.Text);
                    Assert.True(twin.IsOfflineBadgeVisible);
                    Assert.True(killSw.Elapsed.TotalMilliseconds <= 250.0, $"F058 exceeded 250 ms: {killSw.Elapsed.TotalMilliseconds:F2} ms");
                    Console.WriteLine($"[KUKA_16X10_U3_3PROC_E2E_PASS] fk_err_mm={fkErr:E3} world_dz={dWorld.Z:F2} base_rot90_dy={dBase.Y:F2} tool_cos={toolCos:F5} f058_ms={killSw.Elapsed.TotalMilliseconds:F2}");
                }
                finally { shell.Close(); vm.Dispose(); }
            });
        }
        finally
        {
            StopProcessGracefully(daemonProc, ctlStop);
            StopProcessGracefully(percProc, percStop);
            try { if (Directory.Exists(runRoot)) Directory.Delete(runRoot, true); } catch { }
        }
        int leaked = IsPidAlive(daemonPid, dName) + IsPidAlive(percPid, pName);
        Assert.Equal(0, leaked);
    }

    private static Vec3d VecOf(double[] a) => new(a[0], a[1], a[2]);
    private static int IsPidAlive(int pid, string expectedName)
    {
        if (pid <= 0) return 0;
        try { using var p = Process.GetProcessById(pid); return !p.HasExited && string.Equals(p.ProcessName, expectedName, StringComparison.OrdinalIgnoreCase) ? 1 : 0; }
        catch { return 0; }
    }
    private static async Task EnsureFreshSyncAsync(GenericDaemonIpcAdapter adapter, HmiSessionContext session)
    {
        for (int attempt = 0; attempt < 5 && (attempt == 0 || !session.Runtime.Fresh); attempt++)
        {
            if (!session.State.IsConnected) await session.ConnectAsync(); else _ = await adapter.GetStatusAsync();
            await Dispatcher.Yield(DispatcherPriority.Send);
            await session.Runtime.SyncAsync();
            await Dispatcher.Yield(DispatcherPriority.Send);
        }
        Assert.True(session.State.IsConnected && session.Runtime.Fresh, $"Live sync not fresh: {session.Message} / {session.Runtime.LastError}");
    }
    private static async Task WaitIdleAsync(GenericDaemonIpcAdapter adapter, HmiSessionContext session, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            _ = await adapter.GetStatusAsync();
            await Dispatcher.Yield(DispatcherPriority.Send);
            if (adapter.LastSnapshot.Status is { IsHomed: true, RunnerState: "IDLE" })
            {
                await EnsureFreshSyncAsync(adapter, session);
                return;
            }
            await Task.Delay(50);
        }
        Assert.True(adapter.LastSnapshot.Status is { IsHomed: true, RunnerState: "IDLE" },
            $"Timed out waiting for homed IDLE: homed={adapter.LastSnapshot.Status?.IsHomed}, state={adapter.LastSnapshot.Status?.RunnerState}");
    }
    private static void StopProcessGracefully(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try { if (!proc.HasExited) { try { File.WriteAllText(stopFile, "stop", Encoding.ASCII); } catch { } if (!proc.WaitForExit(3000)) { try { proc.Kill(true); } catch { } proc.WaitForExit(3000); } } }
        catch { try { if (!proc.HasExited) { proc.Kill(true); proc.WaitForExit(2000); } } catch { } }
        finally { proc.Dispose(); }
    }
    private static string WaitReadyJsonField(string readyFile, Process proc, Task<string> errTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) throw new InvalidOperationException($"Daemon exited {proc.ExitCode}: {(errTask.Wait(1000) ? errTask.Result : "")}");
            if (File.Exists(readyFile))
            {
                try { using var doc = JsonDocument.Parse(File.ReadAllText(readyFile, Encoding.UTF8)); if (doc.RootElement.TryGetProperty(field, out var p) && p.ValueKind == JsonValueKind.String && !string.IsNullOrWhiteSpace(p.GetString())) return p.GetString()!; }
                catch { }
            }
            Thread.Sleep(25);
        }
        throw new TimeoutException($"Timed out waiting for '{field}' in {readyFile}.");
    }
}
