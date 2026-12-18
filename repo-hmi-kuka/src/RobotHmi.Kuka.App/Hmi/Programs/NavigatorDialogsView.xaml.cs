using System.ComponentModel;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
namespace RobotController.UI.Hmi.Programs;
public partial class NavigatorDialogsView:UserControl
{
 private ProgramWorkspaceViewModel? _workspace;
 private bool _synchronizing;
 public NavigatorDialogsView()
 {
  InitializeComponent();DataContextChanged+=(_,_)=>Attach();Loaded+=(_,_)=>Attach();Unloaded+=(_,_)=>Detach();
  IsVisibleChanged+=(_,_)=>Synchronize();SizeChanged+=(_,_)=>Synchronize();
 }
 private void Attach()
 {
  if(_workspace!=DataContext) {Detach();_workspace=DataContext as ProgramWorkspaceViewModel;if(_workspace!=null) _workspace.PropertyChanged+=WorkspaceChanged;}
  BindDetachedTree(DialogSurface);Synchronize();
 }
 private void BindDetachedTree(DependencyObject element)
 {
  var values=element.GetLocalValueEnumerator();
  var bindings=new List<(DependencyProperty Property,System.Windows.Data.Binding Binding)>();
  while(values.MoveNext()) if(System.Windows.Data.BindingOperations.GetBinding(element,values.Current.Property) is {} binding && binding.RelativeSource==null && string.IsNullOrEmpty(binding.ElementName)) bindings.Add((values.Current.Property,binding));
  foreach(var (property,binding) in bindings)
   System.Windows.Data.BindingOperations.SetBinding(element,property,new System.Windows.Data.Binding {Path=binding.Path,Source=DataContext,Mode=binding.Mode,UpdateSourceTrigger=binding.UpdateSourceTrigger,Converter=binding.Converter,ConverterParameter=binding.ConverterParameter,StringFormat=binding.StringFormat});
  foreach(var child in LogicalTreeHelper.GetChildren(element).OfType<DependencyObject>()) BindDetachedTree(child);
 }
 private void Detach() {if(_workspace!=null) _workspace.PropertyChanged-=WorkspaceChanged;_workspace=null;_synchronizing=true;DialogPopup.IsOpen=false;_synchronizing=false;}
 private void WorkspaceChanged(object? sender,PropertyChangedEventArgs e)
 {
  if(e.PropertyName is nameof(ProgramWorkspaceViewModel.NavigatorPopup) or nameof(ProgramWorkspaceViewModel.DialogHeight)) Synchronize();
  if(e.PropertyName==nameof(ProgramWorkspaceViewModel.NavigatorPopup)) FocusDialog();
 }
 private void Synchronize()
 {
  _synchronizing=true;
  DialogPopup.PlacementTarget=this;
  DialogPopup.HorizontalOffset=Math.Max(0,(ActualWidth-483)/2);
  // Parent clipping never trims a Popup's separate presentation surface.
  DialogPopup.VerticalOffset=Math.Max(0,(ActualHeight-(_workspace?.DialogHeight??280))/2);
  DialogPopup.DataContext=DataContext;
  DialogSurface.DataContext=DataContext;
  DialogPopup.IsOpen=IsLoaded && IsVisible && _workspace?.NavigatorPopupOpen==true;
  _synchronizing=false;
 }
 private void DialogOpened(object? sender,EventArgs e) => FocusDialog();
 private void FocusDialog()
 {
  // Popup children are laid out separately. A transition such as Edit -> Properties
  // must move focus away from the button that has just become collapsed.
  Dispatcher.BeginInvoke(System.Windows.Threading.DispatcherPriority.Input,new Action(()=>
  {
   if(!DialogPopup.IsOpen || !IsVisible) return;
   DialogSurface.Focus();
   DialogSurface.MoveFocus(new TraversalRequest(FocusNavigationDirection.First));
  }));
 }
 private void DialogClosed(object? sender,EventArgs e)
 {if(!_synchronizing && _workspace?.NavigatorPopupOpen==true) _workspace.CancelNavigatorPopupCommand.Execute(null);}
 private void DialogKeyDown(object sender,KeyEventArgs e)
 {if(e.Key!=Key.Escape) return;e.Handled=true;_workspace?.CancelNavigatorPopupCommand.Execute(null);}
}
