using System.Windows.Controls;
using System.Windows.Threading;
namespace RobotController.UI.Hmi.Diagnostics;
public partial class MonitorWorkspaceView : UserControl
{
    public MonitorWorkspaceView()
    {
        InitializeComponent();
        IoTable.SelectionChanged+=(_,_)=>
        {
            if(IoTable.SelectedItem is not {} selected)return;
            Dispatcher.BeginInvoke(DispatcherPriority.Loaded,()=>
            {
                if(Equals(IoTable.SelectedItem,selected))IoTable.ScrollIntoView(selected);
            });
        };
    }
}
