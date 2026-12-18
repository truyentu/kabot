using System.Text.Json.Nodes;
using System.Windows;
using RobotHmi.Protocol;

namespace RobotHmi.App;

public partial class MainWindow
{
    private void RefreshWave8Ui()
    {
        var vm = ViewModel;
        bool blk = vm.IsWave8MotionBlocked;
        bool w7GateOk = vm.Wave7CellState is not { PayloadCorrupt: true } and not { PayloadGateOk: false };
        StartHomingBtn.IsEnabled &= !blk;
        DryRunT1Btn.IsEnabled &= !blk;
        PlanContWeldBtn.IsEnabled &= !blk;
        PosZeroBtn.IsEnabled &= !blk;
        StartJobBtn.IsEnabled = vm.IsSystemSafeReady && w7GateOk && !blk;
        ResumeJobBtn.IsEnabled = vm.IsSystemSafeReady && !vm.IsWeldFaultLatched && w7GateOk && !blk;
        PlanSplineBtn.IsEnabled &= !blk;
        StepBackwardBtn.IsEnabled &= !blk;
        OverlapRestartBtn.IsEnabled &= !blk;
        bool w8Danger = !vm.HasValidWave8Ops || vm.Wave8OpsState is { LogbookCorrupt: true } or { RobStopLatched: true } or { SubmitHasConflict: true } or { BeadRejectLatched: true } ||
                        vm.Wave8OpsState is { Cia402Armed: true, Cia402OperationEnabled: false };
        if (blk && (vm.IsSystemSafeReady || w8Danger)) SafetyBannerBorder.Background = w8Danger ? BrushDanger : BrushWarn;

        Wave8OpsBadgeText.Text = vm.Wave8OpsBadgeText;
        Wave8OpsBadgeBorder.Background = !vm.HasValidWave8Ops ? BrushWarn
            : (w8Danger ? BrushDanger
            : (vm.Wave8OpsState is { PerceptionConfigured: true, PerceptionOnline: false } or { HasBeadProposal: true } ? BrushWarn : BrushSafe));
        Wave8OpsReadoutText.Text = vm.Wave8OpsReadoutText;
        InspectBeadBtn.IsEnabled = vm.CanInspectPostWeldBead;
        AcceptBeadBtn.IsEnabled = vm.CanAcceptBeadProposal;
        RejectBeadBtn.IsEnabled = vm.CanRejectBeadProposal;
        BeadDefectCheckBox.IsEnabled = vm.CanConfirmBeadDefectAckInT1;
        BeadDefectCheckBox.IsChecked = vm.OperatorBeadDefectConfirmed;
        AckBeadDefectBtn.IsEnabled = vm.CanAckBeadDefectInT1;
        Cia402EnableBtn.IsEnabled = vm.CanStepCia402Drive;
        RunTendSkillBtn.IsEnabled = vm.CanExecuteTypedSkill && vm.HasValidJointPose;
        RunReworkSkillBtn.IsEnabled = vm.CanExecuteApprovedReworkSkill;
    }

    public bool VerifyWave8SmokeState(bool connected)
    {
        if (!connected)
            return Wave8OpsBadgeText.Text == Wave8SupervisionFormatter.UnknownBadge &&
                   Wave8OpsReadoutText.Text == Wave8SupervisionFormatter.UnknownReadout &&
                   !InspectBeadBtn.IsEnabled && !AcceptBeadBtn.IsEnabled && !RejectBeadBtn.IsEnabled &&
                   !BeadDefectCheckBox.IsEnabled && !AckBeadDefectBtn.IsEnabled && !Cia402EnableBtn.IsEnabled &&
                   !RunTendSkillBtn.IsEnabled && !RunReworkSkillBtn.IsEnabled;
        return Wave8OpsBadgeText.Text is "WAVE 8: IDLE" or "WAVE 8: PERCEPTION OFFLINE" &&
               Wave8OpsReadoutText.Text.Contains("[PENDING_LINUX_HW]", StringComparison.Ordinal) &&
               !Wave8OpsReadoutText.Text.Contains("rad", StringComparison.OrdinalIgnoreCase) &&
               !AcceptBeadBtn.IsEnabled && !RejectBeadBtn.IsEnabled && !AckBeadDefectBtn.IsEnabled && !RunReworkSkillBtn.IsEnabled;
    }

    private void OnInspectBeadClick(object s, RoutedEventArgs e) { ViewModel.InspectPostWeldBead(CalibFrameIdBox.Text.Trim()); RefreshUi(); }
    private void OnAcceptBeadClick(object s, RoutedEventArgs e) { ViewModel.AcceptBeadReworkProposal(); RefreshUi(); }
    private void OnRejectBeadClick(object s, RoutedEventArgs e) { ViewModel.RejectBeadProposal(); RefreshUi(); }
    private void OnBeadDefectCheckClicked(object s, RoutedEventArgs e) { if (!_suppressUiSync) { ViewModel.OperatorBeadDefectConfirmed = BeadDefectCheckBox.IsChecked == true; RefreshUi(); } }
    private void OnAckBeadDefectClick(object s, RoutedEventArgs e) { ViewModel.AckBeadDefectInT1(); RefreshUi(); }
    private void OnCia402EnableClick(object s, RoutedEventArgs e)
    { if (ViewModel.StepCia402DriveState(0x0006) && ViewModel.StepCia402DriveState(0x0007)) _ = ViewModel.StepCia402DriveState(0x000F); RefreshUi(); }
    private void OnRunTendSkillClick(object s, RoutedEventArgs e)
    {
        if (!ViewModel.HasValidJointPose) { ViewModel.ReportClientValidationError("NOT_READY: joint_pose_unknown"); RefreshUi(); return; }
        double[] q = ViewModel.JointDeg;
        var k0 = new JsonArray(q[0], q[1], q[2], q[3], q[4], q[5], 0.0, 0.0, 0.0, 0.0, 0.0);
        var k1 = new JsonArray(q[0] + 2.0, q[1], q[2], q[3], q[4], q[5], 0.0, 0.0, 0.0, 0.0, 0.0);
        _ = ViewModel.ExecuteMachineTendSkill("tend_ui_01", new JsonArray(k0, k1, k0.DeepClone()), 0UL, 0, 0.40);
        RefreshUi();
    }
    private void OnRunReworkSkillClick(object s, RoutedEventArgs e) { ViewModel.ExecuteApprovedCapReworkSkill(); RefreshUi(); }
}
