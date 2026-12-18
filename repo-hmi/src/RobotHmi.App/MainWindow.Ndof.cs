using System.Windows.Controls;
using RobotHmi.Protocol;

namespace RobotHmi.App;

public partial class MainWindow
{
    private int _syncedNdofCount = -1;
    private ushort _syncedNdofMask = ushort.MaxValue;

    private void RefreshNdofUi()
    {
        var vm = ViewModel;
        JointHeaderText.Text = vm.JointHeaderTitle;
        JointJogHeaderText.Text = vm.HasValidJointPose && vm.HasMixedPrismaticJoints
            ? "PRESS & HOLD MIXED JOINT JOG (±10.0 mm / ±3.0 deg, T1 10%)"
            : "PRESS & HOLD JOINT JOG (±3.0 deg / T1 10%)";

        int actN = vm.HasValidJointPose ? vm.ActiveJointCount : 6;
        ushort mask = vm.HasValidJointPose ? vm.JointKindMask11 : (ushort)0;
        if (_syncedNdofCount != actN || _syncedNdofMask != mask)
        {
            int prevSel = NdofAxisCombo.SelectedIndex;
            var items = new List<string>(actN);
            for (int i = 0; i < actN; i++)
                items.Add($"J{i + 1} ({(((mask >> i) & 1) != 0 ? "mm" : "deg")})");
            NdofAxisCombo.ItemsSource = items;
            NdofAxisCombo.SelectedIndex = prevSel >= 0 && prevSel < actN ? prevSel : 0;
            _syncedNdofCount = actN;
            _syncedNdofMask = mask;
        }

        foreach (var child in JointJogGrid.Children)
        {
            if (child is not Button btn || btn.Tag is not string tag || !tag.StartsWith("J:", StringComparison.Ordinal)) continue;
            string[] p = tag.Split(':');
            if (p.Length == 3 && int.TryParse(p[1], out int jIdx) && jIdx is >= 0 and < 6)
                btn.IsEnabled = vm.CanJog && jIdx < actN;
        }

        NdofJogBar.IsEnabled = vm.CanJog && vm.HasValidJointPose;
        SyncNdofSelectedUnitLabel();
    }

    private void SyncNdofSelectedUnitLabel()
    {
        int sel = NdofAxisCombo.SelectedIndex;
        bool pris = sel >= 0 && ViewModel.IsJointPrismatic(sel);
        NdofUnitText.Text = pris ? "±10.0 mm" : "±3.0 deg";
    }

    private void OnNdofAxisSelectionChanged(object sender, SelectionChangedEventArgs e)
    {
        if (_suppressUiSync) return;
        SyncNdofSelectedUnitLabel();
    }

    private bool BeginSelectedNdofJog(int sign)
    {
        int sel = NdofAxisCombo.SelectedIndex;
        if (sel < 0 || sign == 0) return false;
        double mag = ViewModel.IsJointPrismatic(sel) ? 10.0 : 3.0;
        return ViewModel.PressMixedJointJog(sel, sign > 0 ? mag : -mag, 0.10);
    }
}
