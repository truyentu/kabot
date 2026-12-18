using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace RobotController.UI.Hmi.Commissioning;

public partial class CommissioningView : UserControl
{
    public CommissioningView()
    {
        InitializeComponent();
    }

    private void SelectVariant(object sender, RoutedEventArgs e)
    {
        if (DataContext is CommissioningViewModel vm &&
            sender is Button { Tag: string tag } &&
            Enum.TryParse<CommissioningVariant>(tag, out var variant))
        {
            vm.SelectedVariant = variant;
        }
    }

    private void SelectMasteringRow(object sender, MouseButtonEventArgs e)
    {
        if (DataContext is CommissioningViewModel vm &&
            sender is FrameworkElement { DataContext: MasteringAxisDisplayRow row })
        {
            vm.SelectedMasteringAxis = row.Name;
        }
    }

    private void SelectUnmasterRow(object sender, MouseButtonEventArgs e)
    {
        if (DataContext is CommissioningViewModel vm &&
            sender is FrameworkElement { DataContext: MasteringAxisDisplayRow row })
        {
            vm.SelectedUnmasterAxis = row.Name;
        }
    }
}
