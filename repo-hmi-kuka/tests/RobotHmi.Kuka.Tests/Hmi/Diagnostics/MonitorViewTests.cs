using Moq;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Threading;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Diagnostics;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Diagnostics;

public class MonitorViewTests
{
    [Fact] public void GoToMovesSelectedChannelIntoActualTableViewport()
    {
        Exception? failure=null;
        var thread=new Thread(()=>
        {
            try
            {
                using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,
                    new(HmiMode.Approved,HmiBackendKind.CoreSim,@"E:\isolated","tcp://127.0.0.1:1","tcp://127.0.0.1:2"),a=>a());
                using var vm=new MonitorWorkspaceViewModel(session);var view=new MonitorWorkspaceView{DataContext=vm};
                var host=new Window{Content=view,Width=515,Height=696,WindowStyle=WindowStyle.None,
                    ShowInTaskbar=false,ShowActivated=false,Left=-3000,Top=0};
                try
                {
                host.Show();view.UpdateLayout();
                vm.GoToCommand.Execute(null);vm.GoToText="13";vm.ConfirmGoToCommand.Execute(null);
                Dispatcher.CurrentDispatcher.Invoke(()=>{},DispatcherPriority.ApplicationIdle);view.UpdateLayout();
                var table=(DataGrid)view.FindName("IoTable");var selected=vm.SelectedRow;
                Assert.Equal(13,selected!.Index);Assert.Same(selected,table.SelectedItem);
                Assert.Contains("Selected digital index13",vm.Notice);
                var row=table.ItemContainerGenerator.ContainerFromItem(selected) as DataGridRow;
                Assert.True(row!=null,$"Row not generated: height={table.ActualHeight}, visible={table.Visibility}/{table.IsVisible}, loaded={table.IsLoaded}, items={table.Items.Count}, status={table.ItemContainerGenerator.Status}");
                var bounds=row.TransformToAncestor(table).TransformBounds(new Rect(row.RenderSize));
                Assert.True(bounds.Top>=0 && bounds.Bottom<=table.ActualHeight,$"Selected row outside viewport: {bounds}; table height {table.ActualHeight}");
                }
                finally{host.Close();}
            }
            catch(Exception ex){failure=ex;}
        });
        thread.SetApartmentState(ApartmentState.STA);thread.Start();Assert.True(thread.Join(TimeSpan.FromSeconds(10)));
        if(failure!=null)System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(failure).Throw();
    }
}
