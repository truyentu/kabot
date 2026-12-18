using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace RobotController.UI.Hmi.Monitoring;

public partial class MotionMonitoringView : UserControl
{
    public MotionMonitoringView() => InitializeComponent();

    private void SelectVariant(object sender, RoutedEventArgs e)
    {
        if (DataContext is MotionMonitoringViewModel vm &&
            sender is FrameworkElement { Tag: string tag } &&
            Enum.TryParse<MonitoringVariant>(tag, out var variant))
        {
            vm.SelectedVariant = variant;
        }
    }

    private void SelectCollisionRow(object sender, MouseButtonEventArgs e)
    {
        if (DataContext is MotionMonitoringViewModel vm &&
            sender is FrameworkElement { DataContext: CollisionBlockDisplayRow { CdEnabled: true } row } &&
            !string.IsNullOrEmpty(row.TmId) && row.TmId != "—")
        {
            vm.SelectedBlockTmId = row.TmId;
        }
    }
}
