using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Shell;

public class ShellLayoutTests
{
    internal static void OnSta(Action action)
    {
        Exception? failure=null;
        var thread=new Thread(()=> {try {action();}catch(Exception ex){failure=ex;}});
        thread.SetApartmentState(ApartmentState.STA);thread.Start();
        Assert.True(thread.Join(TimeSpan.FromSeconds(20)),"Layout thread timed out");
        if(failure!=null) System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(failure).Throw();
    }
    internal static IEnumerable<DependencyObject> Descendants(DependencyObject root)
    {
        for(var i=0;i<VisualTreeHelper.GetChildrenCount(root);i++)
        {var child=VisualTreeHelper.GetChild(root,i);yield return child;foreach(var nested in Descendants(child))yield return nested;}
    }
    [Fact] public void NavigatorFitsApprovedCentralWorkspaceAndPinsSevenKeysToBottom()=>OnSta(()=>
    {
        var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"nav-layout-"+Guid.NewGuid().ToString("N")),"a","b");
        using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
        var view=new NavigatorView {DataContext=new ProgramWorkspaceViewModel(options.Workspace,session.Runtime)};
        view.Measure(new Size(515,696));view.Arrange(new Rect(0,0,515,696));view.UpdateLayout();
        Assert.Equal(515,view.ActualWidth,3);Assert.Equal(696,view.ActualHeight,3);
        var buttons=Descendants(view).OfType<Button>().Where(b=>b.Content is string s && new[]{"New","Select","Duplicate","Archive","Delete","Open","Edit"}.Contains(s)).ToArray();
        Assert.Equal(7,buttons.Length);
        foreach(var button in buttons)
        {
            var bounds=button.TransformToAncestor(view).TransformBounds(new Rect(button.RenderSize));
            Assert.InRange(bounds.Top,648,658);Assert.InRange(bounds.Bottom,682,696);
            Assert.InRange(bounds.Left,0,515);Assert.InRange(bounds.Right,0,515);
        }
    });
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void EditorAndExecutionKeepContextKeysInsideCentralBottom(bool execution)=>OnSta(()=>
    {
        var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"editor-layout-"+Guid.NewGuid().ToString("N")),"a","b");
        using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
        FrameworkElement view=execution?new ExecutionView():new ProgramEditorView();
        view.DataContext=new ProgramWorkspaceViewModel(options.Workspace,session.Runtime);
        view.Measure(new Size(515,696));view.Arrange(new Rect(0,0,515,696));view.UpdateLayout();
        var buttons=Descendants(view).OfType<Button>().Where(b=>b.Content is string s && (execution?new[]{"Run Mode","Pause","Reset program","Deselect"}:new[]{"Commands","Change","Save","Close","Deselect","Navigator"}).Contains(s)).ToArray();
        Assert.Equal(execution?4:6,buttons.Length);
        foreach(var button in buttons)
        {
            var bounds=button.TransformToAncestor(view).TransformBounds(new Rect(button.RenderSize));
            Assert.InRange(bounds.Top,648,658);Assert.InRange(bounds.Bottom,682,696);
            Assert.InRange(bounds.Left,0,515);Assert.InRange(bounds.Right,0,515);
        }
    });
    [Theory]
    [InlineData(600,856)]
    [InlineData(900,650)]
    public void WholeShellScalesUniformlyAndKeepsApprovedRegionBounds(double width,double height)=>OnSta(()=>
    {
        var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"shell-layout-"+Guid.NewGuid().ToString("N")),"a","b");
        using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
        using var vm=new HmiShellViewModel(session,options);
        var view=new HmiShellView(vm);
        try
        {
            var host=(Grid)view.Content;
            host.Measure(new Size(width,height));host.Arrange(new Rect(0,0,width,height));host.UpdateLayout();
            var native=(Grid)view.FindName("NativeViewport");var center=(Grid)view.FindName("CentralWorkspace");
            var twin=(FrameworkElement)view.FindName("TwinObserver");
            Assert.Equal(1280,native.ActualWidth,3);Assert.Equal(800,native.ActualHeight,3);
            var twinBounds=twin.TransformToAncestor(native).TransformBounds(new Rect(twin.RenderSize));
            Assert.Equal(new Rect(41,104,632,696),twinBounds);
            var centralBounds=center.TransformToAncestor(native).TransformBounds(new Rect(center.RenderSize));
            Assert.Equal(new Rect(673,104,515,696),centralBounds);
            var scaled=native.TransformToAncestor(host).TransformBounds(new Rect(native.RenderSize));
            Assert.Equal(1280.0/800,scaled.Width/scaled.Height,5);
            Assert.InRange(scaled.Left,0,width);Assert.InRange(scaled.Right,0,width);
            Assert.InRange(scaled.Top,0,height-48);Assert.InRange(scaled.Bottom,0,height-48);
        }
        finally {view.Close();}
    });
    [Fact] public void MenuRecentLabelsStayAboveHorizontalScrollbar()=>OnSta(()=>
    {
        var options=new HmiLaunchOptions(HmiMode.Approved,HmiBackendKind.CoreSim,Path.Combine(Path.GetTempPath(),"menu-layout-"+Guid.NewGuid().ToString("N")),"a","b");
        using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,options,a=>a());
        using var vm=new HmiShellViewModel(session,options);
        foreach(var route in new[]{"UI03-EDITOR-OPEN-R06","UI04-EXECUTION-FLOW-R07","UI04-RUNMODE-R07","UI02-POSITION-R04"}) vm.NavigateCommand.Execute(route);
        var view=new MainMenuView {DataContext=vm};
        view.Measure(new Size(560,450));view.Arrange(new Rect(0,0,560,450));view.UpdateLayout();
        var recent=Descendants(view).OfType<ScrollViewer>().Single();
        var scrollbar=Descendants(recent).OfType<System.Windows.Controls.Primitives.ScrollBar>().Single(s=>s.Orientation==Orientation.Horizontal);
        Assert.Equal(Visibility.Visible,scrollbar.Visibility);
        var scrollBounds=scrollbar.TransformToAncestor(recent).TransformBounds(new Rect(scrollbar.RenderSize));
        var buttons=Descendants(recent).OfType<Button>().Where(b=>b.Content is string label && label.Contains('\n')).ToArray();
        Assert.NotEmpty(buttons);
        foreach(var button in buttons)
        {
            var bounds=button.TransformToAncestor(recent).TransformBounds(new Rect(button.RenderSize));
            Assert.True(bounds.Bottom<=scrollBounds.Top+.5,$"Recent label bottom {bounds.Bottom} overlaps scrollbar at {scrollBounds.Top}");
            Assert.True(button.ActualHeight>=32,"Two-line Recent label must remain readable");
        }
    });
}
