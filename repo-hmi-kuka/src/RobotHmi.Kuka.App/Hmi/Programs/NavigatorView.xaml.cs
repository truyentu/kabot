using System.Windows;
using System.Windows.Controls;
namespace RobotController.UI.Hmi.Programs;
public partial class NavigatorView : UserControl
{
 public NavigatorView()=>InitializeComponent();
 private void ProgramFolderSelected(object sender,RoutedEventArgs e) {if(DataContext is ProgramWorkspaceViewModel vm) vm.NavigatorFolder="Program";e.Handled=true;}
 private void SystemFolderSelected(object sender,RoutedEventArgs e) {if(DataContext is ProgramWorkspaceViewModel vm) vm.NavigatorFolder="System";e.Handled=true;}
 private void ArchiveFolderSelected(object sender,RoutedEventArgs e) {if(DataContext is ProgramWorkspaceViewModel vm) vm.NavigatorFolder="ARCHIVE";e.Handled=true;}
}
