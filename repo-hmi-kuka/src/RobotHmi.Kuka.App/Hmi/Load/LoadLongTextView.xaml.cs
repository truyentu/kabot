using System.Windows;
using System.Windows.Controls;

namespace RobotController.UI.Hmi.Load;

public partial class LoadLongTextView : UserControl
{
    public LoadLongTextView() => InitializeComponent();

    private void SelectVariant(object sender, RoutedEventArgs e)
    {
        if (DataContext is LoadLongTextViewModel vm &&
            sender is Button { Tag: string tag } &&
            Enum.TryParse<LoadLongTextVariant>(tag, out var variant))
        {
            vm.SelectedVariant = variant;
        }
    }

    private void SelectSubTab(object sender, RoutedEventArgs e)
    {
        if (DataContext is LoadLongTextViewModel vm &&
            sender is Button { Tag: string tag } &&
            Enum.TryParse<LongTextSubTab>(tag, out var subTab))
        {
            vm.SelectedLongTextSubTab = subTab;
        }
    }
}
