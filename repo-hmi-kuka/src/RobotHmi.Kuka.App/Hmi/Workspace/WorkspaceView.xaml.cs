using System.Windows;
using System.Windows.Controls;
namespace RobotController.UI.Hmi.Workspace;
public partial class WorkspaceView : UserControl
{
    public WorkspaceView()=>InitializeComponent();
    private void SelectVariant(object sender,RoutedEventArgs e)
    {
        if(DataContext is WorkspaceViewModel vm && sender is Button {Tag:string name} && Enum.TryParse<WorkspaceVariant>(name,out var variant))vm.SelectedVariant=variant;
    }
}
