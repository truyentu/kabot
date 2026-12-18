using System.Windows;
using System.Windows.Controls;

namespace RobotController.UI.Hmi.Backward;

public partial class BackwardMotionView : UserControl
{
    public BackwardMotionView() => InitializeComponent();

    private void SelectVariant(object sender, RoutedEventArgs e)
    {
        if (DataContext is BackwardMotionViewModel vm &&
            sender is Button { Tag: string raw } &&
            Enum.TryParse<BackwardMotionVariant>(raw, ignoreCase: true, out var variant))
        {
            vm.SelectedVariant = variant;
        }
    }
}
