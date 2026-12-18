using System.Windows;
using System.Windows.Controls;

namespace RobotController.UI.Hmi.Calibration;

public partial class CalibrationExtensionsView : UserControl
{
    public CalibrationExtensionsView()
    {
        InitializeComponent();
    }

    private void SelectVariant(object sender, RoutedEventArgs e)
    {
        if (DataContext is CalibrationExtensionsViewModel vm &&
            sender is Button { Tag: string tag } &&
            Enum.TryParse<CalibrationExtVariant>(tag, out var variant))
        {
            vm.SelectedVariant = variant;
        }
    }
}
