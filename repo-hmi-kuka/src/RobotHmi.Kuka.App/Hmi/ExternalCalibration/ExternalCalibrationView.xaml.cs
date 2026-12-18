using System.Windows;
using System.Windows.Controls;

namespace RobotController.UI.Hmi.ExternalCalibration;

public partial class ExternalCalibrationView : UserControl
{
    public ExternalCalibrationView() => InitializeComponent();

    private void SelectVariant(object sender, RoutedEventArgs e)
    {
        if (DataContext is ExternalCalibrationViewModel vm &&
            sender is FrameworkElement { Tag: string tag } &&
            Enum.TryParse<ExternalCalibVariant>(tag, out var v))
        {
            vm.SelectedVariant = v;
        }
    }
}
