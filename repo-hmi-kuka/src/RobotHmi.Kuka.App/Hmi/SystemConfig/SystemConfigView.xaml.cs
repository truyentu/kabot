using System.Windows;
using System.Windows.Controls;

namespace RobotController.UI.Hmi.SystemConfig;

public partial class SystemConfigView : UserControl
{
    public SystemConfigView() => InitializeComponent();

    private void SelectVariant(object sender, RoutedEventArgs e)
    {
        if (DataContext is SystemConfigViewModel vm &&
            sender is Button { Tag: string tag } &&
            Enum.TryParse<SystemConfigVariant>(tag, out var variant))
        {
            vm.SelectedVariant = variant;
        }
    }
}
