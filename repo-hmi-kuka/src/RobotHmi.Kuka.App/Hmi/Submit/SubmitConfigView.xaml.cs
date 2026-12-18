using System.Windows;
using System.Windows.Controls;

namespace RobotController.UI.Hmi.Submit;

public partial class SubmitConfigView : UserControl
{
    public SubmitConfigView() => InitializeComponent();

    private void TabLifecycle(object s, RoutedEventArgs e)
    {
        if (DataContext is SubmitConfigViewModel vm)
            vm.SelectedTab = "Lifecycle";
    }

    private void TabFolds(object s, RoutedEventArgs e)
    {
        if (DataContext is SubmitConfigViewModel vm)
            vm.SelectedTab = "Folds";
    }

    private void TabConflicts(object s, RoutedEventArgs e)
    {
        if (DataContext is SubmitConfigViewModel vm)
            vm.SelectedTab = "Conflicts";
    }
}
