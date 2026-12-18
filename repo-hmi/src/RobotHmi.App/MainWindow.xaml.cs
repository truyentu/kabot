using System.Globalization;
using System.Text;
using System.Text.Json.Nodes;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Threading;
using RobotHmi.Protocol;

namespace RobotHmi.App;

public partial class MainWindow : Window
{
    private static readonly SolidColorBrush BrushSafe = CreateFrozenBrush(0x1B, 0x5E, 0x3A);
    private static readonly SolidColorBrush BrushWarn = CreateFrozenBrush(0x6E, 0x4B, 0x16);
    private static readonly SolidColorBrush BrushDanger = CreateFrozenBrush(0x7A, 0x27, 0x1A);
    private readonly DispatcherTimer _pollTimer;
    private bool _suppressUiSync, _disposed;

    public PendantViewModel ViewModel { get; }

    public MainWindow(PendantViewModel? vm = null, bool startTimer = true)
    {
        InitializeComponent();
        ViewModel = vm ?? new PendantViewModel(staleTimeoutMs: 600, keepaliveIntervalMs: 90);
        WireJogButtons(JointJogGrid);
        WireJogButtons(NdofJogBar);
        WireJogButtons(CartJogGrid);
        Deactivated += (_, _) => HandleWindowSafetyLoss();
        PreviewLostKeyboardFocus += OnWindowPreviewLostKeyboardFocus;
        Closing += (_, _) => ShutdownCleanly();
        Closed += (_, _) => ShutdownCleanly();
        _pollTimer = new DispatcherTimer(DispatcherPriority.Normal, Dispatcher) { Interval = TimeSpan.FromMilliseconds(50) };
        _pollTimer.Tick += (_, _) => { if (_disposed) return; ViewModel.PollTelemetryCycle(); RefreshUi(); };
        RefreshUi();
        if (startTimer) _pollTimer.Start();
    }

    public void HandleWindowSafetyLoss()
    {
        Mouse.Capture(null);
        ViewModel.OnWindowDeactivated();
        RefreshUi();
    }

    public void ShutdownCleanly()
    {
        if (_disposed) return;
        _disposed = true;
        _pollTimer.Stop();
        ViewModel.OnWindowDeactivated();
        ViewModel.Dispose();
    }

    public bool BeginJogByTag(string? tag)
    {
        if (string.IsNullOrEmpty(tag)) return false;
        string[] p = tag.Split(':');
        bool ok = false;
        if (p.Length == 3 && p[0] == "J" && int.TryParse(p[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int j) &&
            double.TryParse(p[2], NumberStyles.Float, CultureInfo.InvariantCulture, out double deg))
            ok = ViewModel.PressJointJog(j, ViewModel.IsJointPrismatic(j) ? Math.CopySign(10.0, deg) : deg, 0.10);
        else if (p.Length == 2 && p[0] == "N" && int.TryParse(p[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int ndir))
            ok = BeginSelectedNdofJog(ndir);
        else if (p.Length == 4 && p[0] == "C" &&
                 double.TryParse(p[1], NumberStyles.Float, CultureInfo.InvariantCulture, out double dx) &&
                 double.TryParse(p[2], NumberStyles.Float, CultureInfo.InvariantCulture, out double dy) &&
                 double.TryParse(p[3], NumberStyles.Float, CultureInfo.InvariantCulture, out double dz))
            ok = ViewModel.PressCartesianJog(dx, dy, dz, 0.10);
        RefreshUi();
        return ok;
    }

    public void SyncCatalogCombos()
    {
        CatalogCombo.ItemsSource = ViewModel.CatalogModels.Select(m => m.ModelId).ToList();
        if (CatalogCombo.Items.Count > 0 && CatalogCombo.SelectedIndex < 0) CatalogCombo.SelectedIndex = 0;
        ToolCombo.ItemsSource = ViewModel.ToolItems.Select(t => t.TcpId).ToList();
        if (!string.IsNullOrEmpty(ViewModel.ActiveTcpId)) ToolCombo.SelectedItem = ViewModel.ActiveTcpId;
    }

    public void RefreshUi()
    {
        _suppressUiSync = true;
        try
        {
            var vm = ViewModel;
            bool fresh = vm.IsTelemetryFresh;
            ConnBadgeText.Text = fresh ? "CONNECTED" : (vm.Freshness == ConnectionFreshnessState.Disconnected ? "DISCONNECTED" : "STALE");
            ConnBadgeBorder.Background = fresh ? BrushSafe : BrushDanger;
            SafetyBannerText.Text = vm.SafetyBanner;
            SafetyBannerBorder.Background = vm.IsSystemSafeReady ? BrushSafe
                : (!fresh || vm.EstopActive || vm.DriveFaultActive || vm.RunnerState == "FAULT_LATCHED" || vm.IsWeldFaultLatched ? BrushDanger : BrushWarn);
            ModeBadgeText.Text = fresh ? $"MODE: {vm.OperationMode}" : "MODE: UNKNOWN";
            RunnerBadgeText.Text = fresh ? $"STATE: {vm.RunnerState}" : "STATE: UNKNOWN";
            HomedBadgeText.Text = (!fresh || !vm.Configured) ? "HOMED: UNKNOWN" : (vm.IsHomed ? "HOMED: YES" : "HOMED: NO");
            HomedBadgeBorder.Background = vm.IsHomed ? BrushSafe : BrushWarn;
            OverrideBadgeText.Text = fresh ? $"OVR: {vm.SpeedOverridePercent}%" : "OVR: ---%";
            OverrideSlider.IsEnabled = vm.CanModifyModeOrOverride;
            if (!fresh) OverrideSlider.Value = 0;
            else if (!OverrideSlider.IsMouseCaptureWithin) OverrideSlider.Value = vm.SpeedOverridePercent;

            JogPadPanel.IsEnabled = vm.CanJog;
            bool hasExt1 = vm.CanJog && vm.ExternalAxisCount >= 1, hasExt2 = vm.CanJog && vm.ExternalAxisCount >= 2;
            E1JogNegBtn.IsEnabled = hasExt1; E1JogPosBtn.IsEnabled = hasExt1;
            E2JogNegBtn.IsEnabled = hasExt2; E2JogPosBtn.IsEnabled = hasExt2;
            StartHomingBtn.IsEnabled = vm.IsSystemSafeReady && vm.OperationMode == "MANUAL_T1";
            DryRunT1Btn.IsEnabled = vm.IsSystemSafeReady && vm.OperationMode == "MANUAL_T1";
            PlanContWeldBtn.IsEnabled = vm.IsSystemSafeReady && vm.HasValidJointPose && !vm.IsWeldFaultLatched;
            bool canPos = vm.CanControlPositionerInT1;
            PosBaseStartBtn.IsEnabled = canPos; PosWpStartBtn.IsEnabled = canPos; PosVerifyStartBtn.IsEnabled = canPos;
            PosRecordPtBtn.IsEnabled = canPos; PosFinishBtn.IsEnabled = canPos; PosZeroBtn.IsEnabled = canPos;
            PlanRtcpWeldBtn.IsEnabled = vm.CanPlanRtcpWeld;
            DeadmanStatusText.Text = $"Deadman: {vm.DeadmanPosition} | Jog: {(vm.IsJogActive ? "ACTIVE" : "STOPPED")}";
            JobStatusText.Text = $"Waypoints: {vm.RecordedWaypoints} | Job: {vm.JobState} ({vm.CurrentSegment}/{vm.TotalSegments})";

            if (vm.HasValidJointPose)
            {
                double[] xyz = vm.TcpXyzMm, rpy = vm.TcpRpyDeg;
                JointReadoutText.Text = vm.FormatNdofJointReadout();
                TcpReadoutText.Text = string.Format(CultureInfo.InvariantCulture,
                    "X: {0,8:F2} mm   R: {3,7:F2} deg\nY: {1,8:F2} mm   P: {4,7:F2} deg\nZ: {2,8:F2} mm   Y: {5,7:F2} deg\nFrame: {6} | TCP: {7}",
                    xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2], vm.ActiveFrameId, vm.ActiveTcpId);
            }
            else
            {
                JointReadoutText.Text = "J1..J6: --- (TELEMETRY UNKNOWN / UNCONFIGURED)";
                TcpReadoutText.Text = "X/Y/Z/R/P/Y: --- (TELEMETRY UNKNOWN / UNCONFIGURED)";
            }
            RefreshNdofUi();

            WeldArcBadgeText.Text = vm.WeldArcBadgeText;
            WeldBadgeBorder.Background = !vm.HasValidWeldState ? BrushWarn
                : (vm.IsWeldFaultLatched || vm.WeldState is { ArcOn: true } || vm.WeldState is { PowerSourceFault: true } ? BrushDanger
                : (vm.WeldState is { GasPressureOk: false } ? BrushWarn : BrushSafe));
            WeldReadoutText.Text = vm.WeldReadoutText;

            SeamTrackBadgeText.Text = vm.SeamTrackBadgeText;
            SeamTrackBadgeBorder.Background = !vm.HasValidSeamTracking ? BrushWarn
                : (vm.SeamTrackingState is { TrackingState: "FAULT_ABORTED" or "PERCEPTION_OFFLINE" } ? BrushDanger
                : (vm.SeamTrackingState is { TrackingState: "LOST_DECAY" } ? BrushWarn : BrushSafe));
            SeamTrackReadoutText.Text = vm.SeamTrackReadoutText;
            SeamTrackEnableBtn.IsEnabled = vm.CanEnableSeamTracking;
            SeamTrackDisableBtn.IsEnabled = vm.CanDisableOrResetSeamTracking;
            SeamTrackResetBtn.IsEnabled = vm.CanDisableOrResetSeamTracking;

            ExtAxesBadgeText.Text = vm.ExtAxesBadgeText;
            ExtAxesBadgeBorder.Background = !vm.HasValidExternalAxes ? BrushWarn
                : (vm.IsPosCalibError || vm.ExternalAxesState is { LastCollisionVerdict: not "CLEAR" } ? BrushDanger
                : (vm.ExternalAxesState is { Verified: true, CalibState: "IDLE" or "COMPLETED" } ? BrushSafe : BrushWarn));
            ExtAxesReadoutText.Text = vm.ExtAxesReadoutText;

            PerceptionBadgeText.Text = vm.PerceptionBadgeText;
            PerceptionBadgeBorder.Background = !vm.HasValidScanState || vm.ScanState is { PerceptionOnline: false } ? BrushWarn
                : (vm.ScanState is { LastCollisionVerdict: not "CLEAR" } ? BrushDanger : BrushSafe);
            ScanReadoutText.Text = vm.ScanReadoutText;
            bool canCal = vm.CanCalibrateInT1;
            TcpCalibStartBtn.IsEnabled = canCal; TcpCalibPtBtn.IsEnabled = canCal; TcpCalibFinBtn.IsEnabled = canCal;
            BaseCalibStartBtn.IsEnabled = canCal; BaseCalibPtBtn.IsEnabled = canCal; BaseCalibFinBtn.IsEnabled = canCal;
            TriggerScanBtn.IsEnabled = vm.CanTriggerScan;
            AcceptSeamBtn.IsEnabled = vm.CanAcceptSeamProposal;
            RejectSeamBtn.IsEnabled = vm.CanRejectSeamProposal;

            Workcell6dBadgeText.Text = vm.Workcell6dBadgeText;
            Workcell6dBadgeBorder.Background = !vm.HasValidWorkcell6d ? BrushWarn
                : (vm.Workcell6dState is { HandEyeCorrupt: true } or { LastCollisionVerdict: not "CLEAR" } ? BrushDanger
                : (vm.Workcell6dState is { PerceptionConfigured: true, PerceptionOnline: false } or { HasPoseProposal: true } ? BrushWarn : BrushSafe));
            Workcell6dReadoutText.Text = vm.Workcell6dReadoutText;
            Locate6dBtn.IsEnabled = vm.CanLocateWorkpiece6d;
            AcceptPose6dBtn.IsEnabled = vm.CanAcceptWorkpiecePose;
            RejectPose6dBtn.IsEnabled = vm.CanRejectWorkpiecePose;
            OptimizeDpRtcpBtn.IsEnabled = vm.CanOptimizeDpRtcpWeld;

            CadMultiSeamBadgeText.Text = vm.CadMultiSeamBadgeText;
            CadMultiSeamBadgeBorder.Background = !vm.HasValidMultiSeamZone ? BrushWarn
                : (vm.MultiSeamZoneState is { ZoneCorrupt: true } or { LastZoneVerdict: not "CLEAR" } ? BrushDanger
                : (vm.MultiSeamZoneState is { PerceptionConfigured: true, PerceptionOnline: false } or { HasCadProposal: true } ? BrushWarn : BrushSafe));
            CadMultiSeamReadoutText.Text = vm.CadMultiSeamReadoutText;
            ExtractCadBtn.IsEnabled = vm.CanExtractCadWeldSeams;
            AcceptCadBtn.IsEnabled = vm.CanAcceptCadSeamProposals;
            RejectCadBtn.IsEnabled = vm.CanRejectCadSeamProposals;
            PlanMultiSeamBtn.IsEnabled = vm.CanPlanMultiSeamWeld;
            JogLockedTcpBtn.IsEnabled = vm.CanJogRtcpCoordinatedInT1;

            Wave7CellBadgeText.Text = vm.Wave7CellBadgeText;
            Wave7CellBadgeBorder.Background = !vm.HasValidWave7Cell ? BrushWarn
                : (vm.Wave7CellState is { PayloadCorrupt: true } or { PayloadGateOk: false } or { UserSafClosed: false } ? BrushDanger
                : (vm.Wave7CellState is { PerceptionConfigured: true, PerceptionOnline: false } or { HasGrooveProposal: true } or { CanRetraceOrRestart: true } ? BrushWarn : BrushSafe));
            Wave7CellReadoutText.Text = vm.Wave7CellReadoutText;
            PayloadCfgBtn.IsEnabled = vm.CanConfigureToolPayloadInT1;
            AnalyzeGrooveBtn.IsEnabled = vm.CanAnalyzeCurvedGroove;
            AcceptGrooveBtn.IsEnabled = vm.CanAcceptCurvedGrooveProposal;
            RejectGrooveBtn.IsEnabled = vm.CanRejectCurvedGrooveProposal;
            PlanSplineBtn.IsEnabled = vm.CanPlanSplineMultipassWeld;
            AckBackwardBtn.IsEnabled = vm.CanAckBackwardWarningInT1;
            StepBackwardBtn.IsEnabled = vm.CanStepBackwardOnPathInT1;
            OverlapRestartBtn.IsEnabled = vm.CanPrepareSeamOverlapRestart;
            ExportBundleBtn.IsEnabled = vm.CanExportSupportBundle;
            RefreshWave8Ui();
            DataPlaneBadgeText.Text = vm.DataPlaneBadgeText;
            DataPlaneBadgeBorder.Background = !vm.HasValidDataPlane ? BrushWarn
                : (vm.DataPlaneState is { SafetyLoggingProtected: false } or { DiskProbeValid: false } or { D1SheddingActive: true } ? BrushDanger
                : (vm.IsDiskWarningActive ? BrushWarn : BrushSafe));
            DataPlaneReadoutText.Text = vm.DataPlaneReadoutText;
            RefreshRegistryBtn.IsEnabled = fresh && vm.Configured;
            ModelRolloutCheckBox.IsEnabled = vm.CanConfirmModelRollout;
            ModelRolloutCheckBox.IsChecked = vm.OperatorModelRolloutConfirmed;
            PromoteCanaryBtn.IsEnabled = vm.CanPromoteCanaryModel;
            RollbackModelBtn.IsEnabled = vm.CanRollbackModel;

            IoFlagsText.Text = (!fresh || !vm.Configured)
                ? "ESTOP: UNKNOWN\nDRIVE: UNKNOWN\nRUNNING: UNKNOWN\nVERDICT: UNKNOWN\nSEQ: ---"
                : $"ESTOP: {vm.EstopBadgeText}\nDRIVE: {vm.DriveFaultBadgeText}\nRUNNING: {(vm.DriveRunning ? "YES" : "NO")}\nVERDICT: {vm.SafetyVerdict}\nSEQ: {vm.LastFeedbackSeq}";

            PhysicalCheckBox.IsEnabled = vm.CanCheckFaultStep1;
            PhysicalCheckBox.IsChecked = vm.OperatorPhysicalCheckConfirmed;
            AckFaultBtn.IsEnabled = vm.CanAcknowledgeFault;
            AlarmDetailText.Text = !fresh
                ? $"TELEMETRY OFFLINE / STALE | Err: {(string.IsNullOrEmpty(vm.LastCommandError) ? "STATE UNKNOWN" : vm.LastCommandError)}"
                : $"Code: {vm.ViolationCode} | Hint: {(string.IsNullOrEmpty(vm.LastRecoveryHint) ? "None" : vm.LastRecoveryHint)} | Err: {(string.IsNullOrEmpty(vm.LastCommandError) ? "OK" : vm.LastCommandError)}";
        }
        finally { _suppressUiSync = false; }
    }

    private void WireJogButtons(Panel panel)
    {
        foreach (UIElement el in panel.Children)
        {
            if (el is not Button btn || btn.Tag is not string tag) continue;
            btn.PreviewMouseLeftButtonDown += (s, e) =>
            {
                var u = (UIElement)s!;
                if (!u.CaptureMouse() || !BeginJogByTag(tag)) { if (u.IsMouseCaptured) u.ReleaseMouseCapture(); StopJogUi(); }
                e.Handled = true;
            };
            btn.PreviewMouseLeftButtonUp += (s, e) => { var u = (UIElement)s!; if (u.IsMouseCaptured) u.ReleaseMouseCapture(); StopJogUi(); e.Handled = true; };
            btn.LostMouseCapture += (_, _) => StopJogUi();
            btn.MouseLeave += (s, _) => { var u = (UIElement)s!; if (u.IsMouseCaptured) u.ReleaseMouseCapture(); if (ViewModel.IsJogActive) StopJogUi(); };
            btn.LostKeyboardFocus += (_, _) => StopJogUi();
            btn.IsEnabledChanged += (_, _) => { if (!btn.IsEnabled && ViewModel.IsJogActive) StopJogUi(); };
            btn.PreviewKeyDown += (_, e) => { if (e.Key is Key.Space or Key.Enter) { if (!e.IsRepeat) BeginJogByTag(tag); e.Handled = true; } };
            btn.PreviewKeyUp += (_, e) => { if (e.Key is Key.Space or Key.Enter) { StopJogUi(); e.Handled = true; } };
        }
    }

    private void StopJogUi() { ViewModel.ReleaseJog(); RefreshUi(); }

    private void OnWindowPreviewLostKeyboardFocus(object sender, KeyboardFocusChangedEventArgs e)
    {
        if (e.NewFocus is not DependencyObject dep || !ReferenceEquals(GetWindow(dep), this)) HandleWindowSafetyLoss();
        else if (!_suppressUiSync && ViewModel.IsJogActive) StopJogUi();
    }

    private void OnConnectClick(object s, RoutedEventArgs e) { if (ViewModel.Connect(RepEndpointBox.Text.Trim(), PubEndpointBox.Text.Trim()) && ViewModel.RefreshCatalogAndTools()) SyncCatalogCombos(); RefreshUi(); }
    private void OnDisconnectClick(object s, RoutedEventArgs e) { ViewModel.Disconnect(); RefreshUi(); }
    private void OnRefreshCatalogClick(object s, RoutedEventArgs e) { if (ViewModel.RefreshCatalogAndTools()) SyncCatalogCombos(); RefreshUi(); }
    private void OnSelectModelClick(object s, RoutedEventArgs e) { if (CatalogCombo.SelectedItem is string mid && ViewModel.SelectRobotModel(mid)) SyncCatalogCombos(); RefreshUi(); }
    private void OnSelectToolClick(object s, RoutedEventArgs e) { if (ToolCombo.SelectedItem is string tid) ViewModel.SelectActiveTool(tid); RefreshUi(); }
    private void OnUpsertToolClick(object s, RoutedEventArgs e)
    {
        if (double.TryParse(ToolZMmBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double z) && ViewModel.UpsertTool(ToolIdBox.Text.Trim(), [0.0, 0.0, z], [0.0, 0.0, 0.0], "HMI Tool"))
            SyncCatalogCombos();
        RefreshUi();
    }
    private void OnModeT1Click(object s, RoutedEventArgs e) { ViewModel.SetOperationMode("MANUAL_T1"); RefreshUi(); }
    private void OnModeAutoClick(object s, RoutedEventArgs e) { ViewModel.SetOperationMode("AUTO"); RefreshUi(); }
    private void OnOverridePresetClick(object s, RoutedEventArgs e)
    { if (s is Button b && b.Tag is string t && double.TryParse(t, NumberStyles.Float, CultureInfo.InvariantCulture, out double v)) { ViewModel.SetSpeedOverride(v); RefreshUi(); } }
    private void OnOverrideSliderCommit(object s, MouseButtonEventArgs e) { if (!_suppressUiSync) { ViewModel.SetSpeedOverride(OverrideSlider.Value / 100.0); OverrideSlider.Value = ViewModel.SpeedOverridePercent; RefreshUi(); } }
    private void OnOverrideSliderKeyUp(object s, KeyEventArgs e) { if (!_suppressUiSync) { ViewModel.SetSpeedOverride(OverrideSlider.Value / 100.0); OverrideSlider.Value = ViewModel.SpeedOverridePercent; RefreshUi(); } }
    private void OnStartHomingClick(object s, RoutedEventArgs e) { ViewModel.StartHoming(0.10); RefreshUi(); }
    private void OnStopHomingClick(object s, RoutedEventArgs e) { ViewModel.StopHoming(); RefreshUi(); }
    private void OnDeadmanReleasedClick(object s, RoutedEventArgs e) { ViewModel.SetDeadmanPosition(DeadmanSwitchPosition.Released); RefreshUi(); }
    private void OnDeadmanCenterClick(object s, RoutedEventArgs e) { ViewModel.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled); RefreshUi(); }
    private void OnDeadmanPanicClick(object s, RoutedEventArgs e) { ViewModel.SetDeadmanPosition(DeadmanSwitchPosition.PanicPressed); RefreshUi(); }
    private void OnTeachJointClick(object s, RoutedEventArgs e) { ViewModel.RecordWaypoint("JOINT", 0.25); RefreshUi(); }
    private void OnTeachCartClick(object s, RoutedEventArgs e) { ViewModel.RecordWaypoint("CARTESIAN", 0.25); RefreshUi(); }
    private void OnSaveJobClick(object s, RoutedEventArgs e) { ViewModel.SaveTeachPath(JobIdBox.Text.Trim(), false); RefreshUi(); }
    private void OnLoadJobClick(object s, RoutedEventArgs e) { ViewModel.LoadJob(JobIdBox.Text.Trim()); RefreshUi(); }
    private void OnStartJobClick(object s, RoutedEventArgs e) { ViewModel.StartJob(false); RefreshUi(); }
    private void OnPauseJobClick(object s, RoutedEventArgs e) { ViewModel.PauseJob(); RefreshUi(); }
    private void OnResumeJobClick(object s, RoutedEventArgs e) { ViewModel.ResumeJob(); RefreshUi(); }
    private void OnStopJobClick(object s, RoutedEventArgs e) { ViewModel.StopJob(); RefreshUi(); }
    private void OnApplyRecipeClick(object s, RoutedEventArgs e)
    {
        string pat = (WeavePatternCombo.SelectedItem as ComboBoxItem)?.Content as string ?? "NONE";
        double amp = 0.0, f8 = 0.5;
        if (!double.TryParse(WireFeedBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double wf) ||
            !double.TryParse(VoltageBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double vv) ||
            !double.TryParse(CurrentBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ca) ||
            !double.TryParse(TravelSpeedBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ts) ||
            (pat != "NONE" && !double.TryParse(WeaveAmpBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out amp)) ||
            (!string.IsNullOrWhiteSpace(Figure8RatioBox.Text) && !double.TryParse(Figure8RatioBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out f8)) ||
            !WeldSupervisionFormatter.IsValidRecipeArgs(wf, vv, ca, ts, 2.0, 3.0, 3.0, 3500.0, 17.5) ||
            !WeldSupervisionFormatter.IsValidWeaveArgs(pat, pat == "NONE" ? 0.0 : amp, 20.0, null, f8))
        {
            ViewModel.ReportClientValidationError("INVALID_PAYLOAD: invalid_recipe_or_weave_input");
        }
        else if (ViewModel.SetWeldRecipe(RecipeIdBox.Text.Trim(), wf, vv, ca, ts))
        {
            _ = ViewModel.ConfigureWeave(pat, pat == "NONE" ? 0.0 : amp, 20.0, null, f8);
        }
        RefreshUi();
    }
    private void OnImportWeldJobClick(object s, RoutedEventArgs e) { ViewModel.ImportWeldJob(JobIdBox.Text.Trim()); RefreshUi(); }
    private void OnPlanContinuousWeldClick(object s, RoutedEventArgs e)
    {
        if (!ViewModel.IsSystemSafeReady || !ViewModel.HasValidJointPose || ViewModel.IsWeldFaultLatched)
        { ViewModel.ReportClientValidationError("NOT_READY: joint_pose_or_cell_not_ready"); RefreshUi(); return; }
        if (!double.TryParse(TravelSpeedBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ts) || !double.IsFinite(ts) || ts <= 0.0)
        { ViewModel.ReportClientValidationError("INVALID_PAYLOAD: invalid_travel_speed"); RefreshUi(); return; }
        double spd = Math.Min(ts, 45.0);
        double[] p = ViewModel.TcpXyzMm, q = HmiUnits.RpyDegToQuatWxyz(ViewModel.TcpRpyDeg);
        JsonObject Pose(double x, double y, double z) => new() { ["pos_mm"] = new JsonArray(x, y, z), ["quat_wxyz"] = new JsonArray(q[0], q[1], q[2], q[3]) };
        var segs = new JsonArray(
            new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(p[0], p[1] + 20.0, p[2] - 10.0), ["v_max_mm_s"] = spd, ["blend_radius_mm"] = 4.0 },
            new JsonObject { ["kind"] = "MOVE_L", ["target_pose"] = Pose(p[0] + 15.0, p[1] + 20.0, p[2] - 10.0), ["v_max_mm_s"] = spd, ["blend_radius_mm"] = 0.0 });
        _ = ViewModel.PlanContinuousWeldJob(JobIdBox.Text.Trim(), [p[0], p[1], p[2] - 10.0], q, segs);
        RefreshUi();
    }
    private void OnStartT1DryRunClick(object s, RoutedEventArgs e) { ViewModel.StartJob(true); RefreshUi(); }
    private void OnArcStopClick(object s, RoutedEventArgs e) { ViewModel.ManualArcStop(); RefreshUi(); }
    private void OnTcpCalibStartClick(object s, RoutedEventArgs e) { ViewModel.StartTcpCalibration(ToolIdBox.Text.Trim()); RefreshUi(); }
    private void OnTcpCalibPtClick(object s, RoutedEventArgs e) { ViewModel.RecordTcpCalibrationPoint(); RefreshUi(); }
    private void OnTcpCalibFinClick(object s, RoutedEventArgs e) { if (ViewModel.FinishTcpCalibration()) SyncCatalogCombos(); RefreshUi(); }
    private void OnBaseCalibStartClick(object s, RoutedEventArgs e) { ViewModel.StartBaseCalibration(CalibFrameIdBox.Text.Trim()); RefreshUi(); }
    private void OnBaseCalibPtClick(object s, RoutedEventArgs e) { ViewModel.RecordBaseCalibrationPoint(); RefreshUi(); }
    private void OnBaseCalibFinClick(object s, RoutedEventArgs e) { ViewModel.FinishBaseCalibration(); RefreshUi(); }
    private void OnPosBaseStartClick(object s, RoutedEventArgs e) { ViewModel.StartPositionerCalibration("POSITIONER_BASE"); RefreshUi(); }
    private void OnPosWpStartClick(object s, RoutedEventArgs e) { ViewModel.StartPositionerCalibration("WORKPIECE_FRAME"); RefreshUi(); }
    private void OnPosVerifyStartClick(object s, RoutedEventArgs e) { ViewModel.StartPositionerCalibration("VERIFICATION", 0.5, 3); RefreshUi(); }
    private void OnPosRecordPtClick(object s, RoutedEventArgs e) { ViewModel.RecordPositionerPoint(); RefreshUi(); }
    private void OnPosFinishClick(object s, RoutedEventArgs e) { ViewModel.FinishPositionerCalibration(); RefreshUi(); }
    private void OnPosZeroClick(object s, RoutedEventArgs e) { ViewModel.SetPositionerAngle(0.0, 0.0, 0.20); RefreshUi(); }
    private void OnPlanRtcpWeldClick(object s, RoutedEventArgs e)
    {
        if (!ViewModel.CanPlanRtcpWeld) { ViewModel.ReportClientValidationError("NOT_READY: positioner_rtcp_not_ready"); RefreshUi(); return; }
        if (!double.TryParse(TravelSpeedBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ts) || !double.IsFinite(ts) || ts <= 0.0)
        { ViewModel.ReportClientValidationError("INVALID_PAYLOAD: invalid_travel_speed"); RefreshUi(); return; }
        var pts = new JsonArray(new JsonArray(-12.0, 0.0, 25.0), new JsonArray(12.0, 0.0, 25.0));
        _ = ViewModel.PlanRtcpWeldJob(JobIdBox.Text.Trim(), pts, [0.0, 0.0, 1.0], Math.Min(ts, 45.0));
        RefreshUi();
    }
    private void OnTriggerScanClick(object s, RoutedEventArgs e) { ViewModel.TriggerScan(CalibFrameIdBox.Text.Trim()); RefreshUi(); }
    private void OnAcceptSeamClick(object s, RoutedEventArgs e) { ViewModel.AcceptSeamProposal(); RefreshUi(); }
    private void OnRejectSeamClick(object s, RoutedEventArgs e) { ViewModel.RejectSeamProposal(); RefreshUi(); }
    private void OnLocate6dClick(object s, RoutedEventArgs e) { ViewModel.LocateWorkpiece6d(CalibFrameIdBox.Text.Trim()); RefreshUi(); }
    private void OnAcceptPose6dClick(object s, RoutedEventArgs e) { ViewModel.AcceptWorkpiecePose(); RefreshUi(); }
    private void OnRejectPose6dClick(object s, RoutedEventArgs e) { ViewModel.RejectWorkpiecePose(); RefreshUi(); }
    private void OnOptimizeDpRtcpClick(object s, RoutedEventArgs e)
    {
        if (!ViewModel.CanOptimizeDpRtcpWeld) { ViewModel.ReportClientValidationError("NOT_READY: dp_rtcp_not_ready"); RefreshUi(); return; }
        if (!double.TryParse(TravelSpeedBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ts) || !double.IsFinite(ts) || ts <= 0.0)
        { ViewModel.ReportClientValidationError("INVALID_PAYLOAD: invalid_travel_speed"); RefreshUi(); return; }
        var pts = new JsonArray(new JsonArray(-12.0, 0.0, 25.0), new JsonArray(12.0, 0.0, 25.0));
        _ = ViewModel.OptimizeRtcpWeldJob(JobIdBox.Text.Trim(), pts, [0.0, 0.0, 1.0], Math.Min(ts, 45.0));
        RefreshUi();
    }
    private void OnExtractCadClick(object s, RoutedEventArgs e) { ViewModel.ExtractCadWeldSeams(CalibFrameIdBox.Text.Trim()); RefreshUi(); }
    private void OnAcceptCadClick(object s, RoutedEventArgs e) { ViewModel.AcceptCadSeamProposals(); RefreshUi(); }
    private void OnRejectCadClick(object s, RoutedEventArgs e) { ViewModel.RejectCadSeamProposals(); RefreshUi(); }
    private void OnPlanMultiSeamClick(object s, RoutedEventArgs e)
    {
        if (!ViewModel.CanPlanMultiSeamWeld) { ViewModel.ReportClientValidationError("NOT_READY: multiseam_not_ready"); RefreshUi(); return; }
        if (!double.TryParse(TravelSpeedBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ts) || !double.IsFinite(ts) || ts <= 0.0)
        { ViewModel.ReportClientValidationError("INVALID_PAYLOAD: invalid_travel_speed"); RefreshUi(); return; }
        _ = ViewModel.PlanMultiSeamWeldJob(JobIdBox.Text.Trim(), "OPTIMAL_TSP", 55.0, 22.0, 220, Math.Min(ts, 65.0)); RefreshUi();
    }
    private void OnJogLockedTcpClick(object s, RoutedEventArgs e) { ViewModel.JogRtcpCoordinated("LOCKED_TCP_POSITIONER", 2.0, -2.0, 0.45, 0.20); RefreshUi(); }
    private void OnPayloadCfgClick(object s, RoutedEventArgs e) { ViewModel.ConfigureToolPayload(6.0, [0.0, 0.0, 90.0], [0.05, 0.05, 0.03], true); RefreshUi(); }
    private void OnAnalyzeGrooveClick(object s, RoutedEventArgs e) { ViewModel.AnalyzeCurvedWeldGroove(CalibFrameIdBox.Text.Trim()); RefreshUi(); }
    private void OnAcceptGrooveClick(object s, RoutedEventArgs e) { ViewModel.AcceptCurvedGrooveProposal(); RefreshUi(); }
    private void OnRejectGrooveClick(object s, RoutedEventArgs e) { ViewModel.RejectCurvedGrooveProposal(); RefreshUi(); }
    private void OnPlanSplineClick(object s, RoutedEventArgs e)
    {
        if (!ViewModel.CanPlanSplineMultipassWeld) { ViewModel.ReportClientValidationError("NOT_READY: spline_multipass_not_ready"); RefreshUi(); return; }
        if (!double.TryParse(TravelSpeedBox.Text, NumberStyles.Float, CultureInfo.InvariantCulture, out double ts) || !double.IsFinite(ts) || ts <= 0.0)
        { ViewModel.ReportClientValidationError("INVALID_PAYLOAD: invalid_travel_speed"); RefreshUi(); return; }
        _ = ViewModel.PlanSplineMultipassWeldJob(JobIdBox.Text.Trim(), 28.0, 75.0, 200, Math.Min(ts, 65.0)); RefreshUi();
    }
    private void OnAckBackwardClick(object s, RoutedEventArgs e) { ViewModel.AckBackwardWarning(); RefreshUi(); }
    private void OnStepBackwardClick(object s, RoutedEventArgs e) { ViewModel.StepBackwardOnPath(15.0, 40.0); RefreshUi(); }
    private void OnOverlapRestartClick(object s, RoutedEventArgs e) { ViewModel.PrepareSeamOverlapRestart(); RefreshUi(); }
    private void OnExportBundleClick(object s, RoutedEventArgs e) { ViewModel.ExportSupportBundle("bundle_ui"); RefreshUi(); }
    private void OnSeamTrackEnableClick(object s, RoutedEventArgs e) { ViewModel.ConfigureSeamTracking(true); RefreshUi(); }
    private void OnSeamTrackDisableClick(object s, RoutedEventArgs e) { ViewModel.ConfigureSeamTracking(false); RefreshUi(); }
    private void OnSeamTrackResetClick(object s, RoutedEventArgs e) { ViewModel.ResetSeamTracking(); RefreshUi(); }
    private void OnRefreshRegistryClick(object s, RoutedEventArgs e) { ViewModel.RefreshModelRegistry(); RefreshUi(); }
    private void OnModelRolloutCheckClicked(object s, RoutedEventArgs e) { if (!_suppressUiSync) { ViewModel.OperatorModelRolloutConfirmed = ModelRolloutCheckBox.IsChecked == true; RefreshUi(); } }
    private void OnPromoteCanaryClick(object s, RoutedEventArgs e) { ViewModel.PromoteCanaryModel(); RefreshUi(); }
    private void OnRollbackModelClick(object s, RoutedEventArgs e) { ViewModel.RollbackModel(); RefreshUi(); }
    private void OnPhysicalCheckClicked(object s, RoutedEventArgs e) { if (!_suppressUiSync) { ViewModel.OperatorPhysicalCheckConfirmed = PhysicalCheckBox.IsChecked == true; RefreshUi(); } }
    private void OnAckFaultClick(object s, RoutedEventArgs e) { ViewModel.AcknowledgeSafetyFault(); RefreshUi(); }

    private static SolidColorBrush CreateFrozenBrush(byte r, byte g, byte b) { var br = new SolidColorBrush(Color.FromRgb(r, g, b)); br.Freeze(); return br; }
}

public static class ProgramEntry
{
    [STAThread]
    public static int Main(string[] args)
    {
        if (args.Length >= 3 && args[0] == "--sta-smoke") return RunStaSmoke(args[1], args[2]);
        var app = new Application();
        var win = new MainWindow();
        if (args.Length >= 4 && args[0] == "--rep" && args[2] == "--pub")
        {
            win.RepEndpointBox.Text = args[1]; win.PubEndpointBox.Text = args[3];
            if (win.ViewModel.Connect(args[1], args[3]) && win.ViewModel.RefreshCatalogAndTools()) win.SyncCatalogCombos();
            win.RefreshUi();
        }
        return app.Run(win);
    }

    private static int RunStaSmoke(string repEp, string pubEp)
    {
        var win = new MainWindow(startTimer: false);
        try
        {
            if (win.SafetyBannerText.Text != PendantViewModel.UnknownCommsBanner || win.ConnBadgeText.Text != "DISCONNECTED" ||
                win.JogPadPanel.IsEnabled || win.AckFaultBtn.IsEnabled || win.OverrideSlider.IsEnabled || win.AcceptSeamBtn.IsEnabled ||
                win.RejectSeamBtn.IsEnabled || win.TriggerScanBtn.IsEnabled || win.TcpCalibStartBtn.IsEnabled || win.BaseCalibStartBtn.IsEnabled ||
                win.PlanContWeldBtn.IsEnabled || win.PlanRtcpWeldBtn.IsEnabled || win.PosBaseStartBtn.IsEnabled || win.PosZeroBtn.IsEnabled ||
                win.E1JogNegBtn.IsEnabled || win.E2JogNegBtn.IsEnabled || win.WeavePatternCombo.Items.Count != 7 ||
                win.ExtAxesBadgeText.Text != PositionerSupervisionFormatter.UnknownBadge ||
                win.ExtAxesReadoutText.Text != PositionerSupervisionFormatter.UnknownReadout ||
                win.SeamTrackBadgeText.Text != SeamTrackingSupervisionFormatter.UnknownBadge ||
                win.SeamTrackReadoutText.Text != SeamTrackingSupervisionFormatter.UnknownReadout ||
                win.SeamTrackEnableBtn.IsEnabled || win.SeamTrackDisableBtn.IsEnabled || win.SeamTrackResetBtn.IsEnabled ||
                win.Workcell6dBadgeText.Text != Workcell6dSupervisionFormatter.UnknownBadge ||
                win.Workcell6dReadoutText.Text != Workcell6dSupervisionFormatter.UnknownReadout ||
                win.Locate6dBtn.IsEnabled || win.AcceptPose6dBtn.IsEnabled || win.RejectPose6dBtn.IsEnabled || win.OptimizeDpRtcpBtn.IsEnabled ||
                win.CadMultiSeamBadgeText.Text != CadMultiSeamZoneSupervisionFormatter.UnknownBadge || win.CadMultiSeamReadoutText.Text != CadMultiSeamZoneSupervisionFormatter.UnknownReadout ||
                win.ExtractCadBtn.IsEnabled || win.AcceptCadBtn.IsEnabled || win.RejectCadBtn.IsEnabled || win.PlanMultiSeamBtn.IsEnabled || win.JogLockedTcpBtn.IsEnabled ||
                win.Wave7CellBadgeText.Text != Wave7CellSplineSupervisionFormatter.UnknownBadge || win.Wave7CellReadoutText.Text != Wave7CellSplineSupervisionFormatter.UnknownReadout ||
                win.PayloadCfgBtn.IsEnabled || win.AnalyzeGrooveBtn.IsEnabled || win.AcceptGrooveBtn.IsEnabled || win.RejectGrooveBtn.IsEnabled || win.PlanSplineBtn.IsEnabled ||
                win.AckBackwardBtn.IsEnabled || win.StepBackwardBtn.IsEnabled || win.OverlapRestartBtn.IsEnabled || win.ExportBundleBtn.IsEnabled ||
                !win.JointReadoutText.Text.Contains("---", StringComparison.Ordinal) ||
                !win.WeldReadoutText.Text.Contains("UNKNOWN", StringComparison.Ordinal) ||
                win.PerceptionBadgeText.Text != ScanSupervisionFormatter.UnknownBadge ||
                win.DataPlaneBadgeText.Text != DataFlywheelFormatter.UnknownBadge ||
                win.DataPlaneReadoutText.Text != DataFlywheelFormatter.UnknownReadout ||
                win.RefreshRegistryBtn.IsEnabled || !win.VerifyWave8SmokeState(false) ||
                win.PromoteCanaryBtn.IsEnabled || win.RollbackModelBtn.IsEnabled || win.ModelRolloutCheckBox.IsEnabled || win.WeldArcBadgeText.Text.Contains("ARC OFF", StringComparison.Ordinal))
                throw new InvalidOperationException("Initial disconnected false-safe check failed.");
            if (!win.ViewModel.Connect(repEp, pubEp, 3000) || !win.ViewModel.RefreshCatalogAndTools() || win.ViewModel.CatalogModels.Count == 0)
                throw new InvalidOperationException("STA smoke connect/catalog failed.");
            string mid = win.ViewModel.CatalogModels.FirstOrDefault(m => m.ModelId.Contains("valid", StringComparison.OrdinalIgnoreCase))?.ModelId ?? win.ViewModel.CatalogModels[0].ModelId;
            if (!win.ViewModel.SelectRobotModel(mid)) throw new InvalidOperationException("STA smoke model select failed.");
            win.SyncCatalogCombos(); win.RefreshUi();
            if (!win.JointReadoutText.Text.Contains("deg", StringComparison.Ordinal) || !win.TcpReadoutText.Text.Contains("mm", StringComparison.Ordinal) ||
                !win.IoFlagsText.Text.Contains("ESTOP CLEAR", StringComparison.Ordinal) ||
                win.ExtAxesBadgeText.Text != PositionerSupervisionFormatter.NoneBadge || win.E1JogNegBtn.IsEnabled || win.PosZeroBtn.IsEnabled ||
                !win.SeamTrackReadoutText.Text.Contains("IK: ANALYTICAL", StringComparison.Ordinal) || win.SeamTrackEnableBtn.IsEnabled ||
                win.Workcell6dBadgeText.Text is not ("WORKPIECE 6D: IDLE" or "WORKPIECE 6D: PERCEPTION OFFLINE") || !win.Workcell6dReadoutText.Text.Contains("HE: UNCALIBRATED", StringComparison.Ordinal) || win.Locate6dBtn.IsEnabled ||
                win.CadMultiSeamBadgeText.Text is not ("CAD MULTI-SEAM: IDLE" or "CAD MULTI-SEAM: PERCEPTION OFFLINE") || !win.CadMultiSeamReadoutText.Text.Contains("4-PIN UNCALIBRATED", StringComparison.Ordinal) || win.ExtractCadBtn.IsEnabled || win.JogLockedTcpBtn.IsEnabled ||
                win.Wave7CellBadgeText.Text is not ("WAVE 7: IDLE" or "WAVE 7: PERCEPTION OFFLINE") || !win.Wave7CellReadoutText.Text.Contains("PAYLOAD: DEFAULT", StringComparison.Ordinal) || win.PayloadCfgBtn.IsEnabled || win.StepBackwardBtn.IsEnabled || !win.ExportBundleBtn.IsEnabled || !win.VerifyWave8SmokeState(true) || !win.DataPlaneReadoutText.Text.Contains("D10: PROTECTED", StringComparison.Ordinal) ||
                !win.WeldReadoutText.Text.Contains("REQ:", StringComparison.Ordinal) || !win.WeldReadoutText.Text.Contains("MEAS:", StringComparison.Ordinal))
                throw new InvalidOperationException("STA smoke live readout formatting failed.");

            var jogBtn = win.JointJogGrid.Children.OfType<Button>().First();
            win.ViewModel.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled); win.RefreshUi();
            if (!win.JogPadPanel.IsEnabled || !win.BeginJogByTag("J:0:2.0") || !win.ViewModel.IsJogActive)
                throw new InvalidOperationException("STA smoke jog start failed.");
            jogBtn.RaiseEvent(new KeyboardFocusChangedEventArgs(Keyboard.PrimaryDevice, 0, jogBtn, win.JobIdBox) { RoutedEvent = Keyboard.LostKeyboardFocusEvent });
            if (win.ViewModel.IsJogActive || win.ViewModel.DeadmanPosition != DeadmanSwitchPosition.CenterEnabled)
                throw new InvalidOperationException("STA smoke button LostKeyboardFocus cutoff failed.");

            for (int w = 0; w < 40 && win.ViewModel.RunnerState != "IDLE"; w++) { Thread.Sleep(15); win.ViewModel.PollTelemetryCycle(); }
            if (!win.BeginJogByTag("J:0:2.0") || !win.ViewModel.IsJogActive)
                throw new InvalidOperationException("STA smoke second jog start failed.");
            win.RaiseEvent(new KeyboardFocusChangedEventArgs(Keyboard.PrimaryDevice, 0, win, null) { RoutedEvent = Keyboard.PreviewLostKeyboardFocusEvent });
            if (win.ViewModel.DeadmanPosition != DeadmanSwitchPosition.Released || win.ViewModel.IsJogActive || win.JogPadPanel.IsEnabled)
                throw new InvalidOperationException("STA smoke external PreviewLostKeyboardFocus cutoff failed.");

            win.ViewModel.Disconnect(); win.RefreshUi();
            if (!win.WeldReadoutText.Text.Contains("UNKNOWN", StringComparison.Ordinal) || win.WeldArcBadgeText.Text != WeldSupervisionFormatter.UnknownBadge ||
                win.PerceptionBadgeText.Text != ScanSupervisionFormatter.UnknownBadge || win.DataPlaneBadgeText.Text != DataFlywheelFormatter.UnknownBadge ||
                win.DataPlaneReadoutText.Text != DataFlywheelFormatter.UnknownReadout || win.RefreshRegistryBtn.IsEnabled ||
                win.PromoteCanaryBtn.IsEnabled || win.RollbackModelBtn.IsEnabled || win.ModelRolloutCheckBox.IsEnabled ||
                win.AcceptSeamBtn.IsEnabled || win.RejectSeamBtn.IsEnabled || win.PlanContWeldBtn.IsEnabled || win.PlanRtcpWeldBtn.IsEnabled ||
                win.ExtAxesBadgeText.Text != PositionerSupervisionFormatter.UnknownBadge || win.PosBaseStartBtn.IsEnabled || win.PosZeroBtn.IsEnabled ||
                win.SeamTrackBadgeText.Text != SeamTrackingSupervisionFormatter.UnknownBadge || win.SeamTrackEnableBtn.IsEnabled || win.SeamTrackDisableBtn.IsEnabled || win.SeamTrackResetBtn.IsEnabled ||
                win.Workcell6dBadgeText.Text != Workcell6dSupervisionFormatter.UnknownBadge || win.Locate6dBtn.IsEnabled || win.AcceptPose6dBtn.IsEnabled || win.RejectPose6dBtn.IsEnabled || win.OptimizeDpRtcpBtn.IsEnabled ||
                win.CadMultiSeamBadgeText.Text != CadMultiSeamZoneSupervisionFormatter.UnknownBadge || win.ExtractCadBtn.IsEnabled || win.AcceptCadBtn.IsEnabled || win.RejectCadBtn.IsEnabled || win.PlanMultiSeamBtn.IsEnabled || win.JogLockedTcpBtn.IsEnabled ||
                win.Wave7CellBadgeText.Text != Wave7CellSplineSupervisionFormatter.UnknownBadge || win.Wave7CellReadoutText.Text != Wave7CellSplineSupervisionFormatter.UnknownReadout ||
                win.PayloadCfgBtn.IsEnabled || win.AnalyzeGrooveBtn.IsEnabled || win.AcceptGrooveBtn.IsEnabled || win.RejectGrooveBtn.IsEnabled || win.PlanSplineBtn.IsEnabled ||
                win.AckBackwardBtn.IsEnabled || win.StepBackwardBtn.IsEnabled || win.OverlapRestartBtn.IsEnabled || win.ExportBundleBtn.IsEnabled || !win.VerifyWave8SmokeState(false) || win.TriggerScanBtn.IsEnabled || win.TcpCalibStartBtn.IsEnabled || win.BaseCalibStartBtn.IsEnabled)
                throw new InvalidOperationException("STA smoke disconnect weld/scan F058 masking failed.");

            win.ShutdownCleanly();
            Console.WriteLine("[STA_WPF_SMOKE_PASS]");
            return 0;
        }
        finally { win.ShutdownCleanly(); }
    }
}
