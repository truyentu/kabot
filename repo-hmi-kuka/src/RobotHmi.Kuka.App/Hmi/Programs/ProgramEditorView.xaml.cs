using System.Windows.Controls;
namespace RobotController.UI.Hmi.Programs;
public partial class ProgramEditorView : UserControl
{
 public ProgramEditorView()=>InitializeComponent();
 private void CommandsClick(object sender,System.Windows.RoutedEventArgs e)
 {
  CommandsButton.ContextMenu.PlacementTarget=CommandsButton;
  if(DataContext is ProgramWorkspaceViewModel vm) vm.OpenCommandsCommand.Execute(null);
  CommandsButton.ContextMenu.IsOpen=true;
 }
}
