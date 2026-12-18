using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Threading;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;
namespace RobotController.Tests.Hmi.Programs;
public class NavigatorPopupBindingTests
{
 [Fact] public void PopupSurfaceInheritsWorkspaceAndComputedLabels()
 {
  Exception? failure=null;var thread=new Thread(()=>{try {
   var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"binding-"+Guid.NewGuid().ToString("N")),"a","b");
   using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
   var vm=new ProgramWorkspaceViewModel(options.Workspace,session.Runtime);vm.NavigatorPopup="NewTemplate";
   Assert.Equal("New · Template selection",vm.DialogTitle);
   var view=new NavigatorDialogsView{DataContext=vm};var popup=(Popup)view.FindName("DialogPopup");var surface=(Border)view.FindName("DialogSurface");
   view.Measure(new Size(697,440));view.Arrange(new Rect(0,0,697,440));
   Dispatcher.CurrentDispatcher.Invoke(()=>{},DispatcherPriority.ApplicationIdle);
   Assert.Same(vm,surface.DataContext);Assert.Equal("New · Template selection",((ProgramWorkspaceViewModel)surface.DataContext).DialogTitle);Assert.True(surface.IsHitTestVisible);Assert.True(surface.Focusable,"Dialog must own keyboard focus even without an editable child");Assert.Equal(280,surface.Height);
   var diagnostics=Descendants(surface).OfType<TextBlock>().Select(t=>{var expression=System.Windows.Data.BindingOperations.GetBindingExpression(t,TextBlock.TextProperty);return $"text={t.Text};path={expression?.ParentBinding.Path};status={expression?.Status};source={expression?.DataItem?.GetType().FullName};error={expression?.ValidationError?.ErrorContent};getter={expression?.DataItem?.GetType().GetProperty(expression.ParentBinding.Path.Path)?.GetValue(expression.DataItem)}";});
   File.WriteAllLines(Path.Combine(options.Workspace,"../popup-bindings.txt"),diagnostics);
   var texts=Descendants(surface).OfType<TextBlock>().Select(t=>t.Text).ToArray();Assert.Contains("New · Template selection",texts);
   var buttons=Descendants(surface).OfType<Button>().ToArray();Assert.Contains(buttons,b=>Equals(b.Content,"Cancel"));Assert.Contains(buttons,b=>Equals(b.Content,"OK") && b.Command!=null);Assert.Contains(buttons,b=>Equals(b.Content,"Discard") && b.Visibility==Visibility.Collapsed);
   vm.NavigatorPopup="Dirty";Dispatcher.CurrentDispatcher.Invoke(()=>{},DispatcherPriority.ApplicationIdle);Assert.Contains(buttons,b=>Equals(b.Content,"Save") && b.Command!=null);Assert.Contains(buttons,b=>Equals(b.Content,"Discard") && b.Visibility==Visibility.Visible);
   vm.NavigatorPopup="Properties";Dispatcher.CurrentDispatcher.Invoke(()=>{},DispatcherPriority.ApplicationIdle);var tabs=Descendants(surface).OfType<TabControl>().Single();Assert.Equal(Visibility.Visible,tabs.Visibility);Assert.Equal(Visibility.Visible,((Grid)tabs.Parent).Visibility);Assert.Equal(3,tabs.Items.Count);Assert.Equal("General",((TabItem)tabs.Items[0]).Header);
   vm.NavigatorPopup="NewTemplate";Dispatcher.CurrentDispatcher.Invoke(()=>{},DispatcherPriority.ApplicationIdle);var cancel=buttons.Single(b=>Equals(b.Content,"Cancel"));cancel.Command.Execute(null);Assert.Empty(vm.NavigatorPopup);
  }catch(Exception ex){failure=ex;}});thread.SetApartmentState(ApartmentState.STA);thread.Start();Assert.True(thread.Join(TimeSpan.FromSeconds(15)));if(failure!=null) throw failure;
 }
 private static IEnumerable<DependencyObject> Descendants(DependencyObject parent)
 {
  foreach(var child in LogicalTreeHelper.GetChildren(parent).OfType<DependencyObject>()) {yield return child;foreach(var nested in Descendants(child)) yield return nested;}
 }
}
