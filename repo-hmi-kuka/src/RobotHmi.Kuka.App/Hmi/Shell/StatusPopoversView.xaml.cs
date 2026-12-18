using System.Windows;
using System.Windows.Controls;
namespace RobotController.UI.Hmi.Shell;
public partial class StatusPopoversView : UserControl
{
    public StatusPopoversView()
    {
        InitializeComponent();
        IsVisibleChanged += (_, _) => { if (!IsVisible) AdminPasscodeBox.Clear(); };
        AdminPasscodeBox.IsVisibleChanged += (_, _) => { if (!AdminPasscodeBox.IsVisible) AdminPasscodeBox.Clear(); };
        AdminPasscodeBox.IsEnabledChanged += (_, _) => { if (!AdminPasscodeBox.IsEnabled) AdminPasscodeBox.Clear(); };
        Unloaded += (_, _) => AdminPasscodeBox.Clear();
    }

    private async void OnAdminTakeoverClick(object sender, RoutedEventArgs e)
    {
        string pass = AdminPasscodeBox.Password;
        AdminPasscodeBox.Clear();
        var vm = (sender as FrameworkElement)?.DataContext as StatusPopoverViewModel
            ?? (DataContext as HmiShellViewModel)?.Popovers
            ?? DataContext as StatusPopoverViewModel;
        if (vm is null) return;
        try { await vm.ForceTakeoverMastershipAsync(pass); }
        catch { }
        finally { AdminPasscodeBox.Clear(); }
    }
}
