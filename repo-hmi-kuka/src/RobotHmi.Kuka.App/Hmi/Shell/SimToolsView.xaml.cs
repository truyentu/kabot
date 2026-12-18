using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using RobotController.UI.Hmi.Bridge;
namespace RobotController.UI.Hmi.Shell;

/// <summary>Development-only virtual inputs. Closing never changes operator navigation or applies drafts.</summary>
public partial class SimToolsView : Window
{
    private readonly HmiShellViewModel _vm;
    public SimToolsView(HmiShellViewModel vm)
    {
        _vm=vm;InitializeComponent();DataContext=vm;
        Activated+=(_,_)=> {if(vm.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(true);};
        Deactivated+=async (_,_)=> {try {if(Owner?.IsActive==true) return; if(vm.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(false); await vm.ReleaseVirtualInputsAsync();} catch {}};
        Closing+=async (_,_)=> {try {if(Owner?.IsActive!=true && vm.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(false); await vm.SetSimToolsOpenAsync(false);} catch {}};
        IsVisibleChanged+=async (_,_)=> {try {if(!IsVisible) {if(Owner?.IsActive!=true && vm.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(false); await vm.SetSimToolsOpenAsync(false);}} catch {}};
        PreviewKeyDown+=(_,e)=> {if(e.Key==Key.Escape) {e.Handled=true;Close();}};
    }
    private async void JogDown(object sender,MouseButtonEventArgs e)
    {
        if(sender is not Button button || !_vm.CanJog) return;
        var parts=((string)button.Tag).Split(':');button.CaptureMouse();e.Handled=true;
        await _vm.Jog.BeginAsync(int.Parse(parts[0]),int.Parse(parts[1]));
    }
    private async void JogUp(object sender,MouseButtonEventArgs e)
    {await _vm.Jog.StopAsync();if(sender is Button b) b.ReleaseMouseCapture();e.Handled=true;}
    private async void JogLost(object sender,MouseEventArgs e)=>await _vm.Jog.StopAsync();
    private async void StartDown(object sender,MouseButtonEventArgs e)
    {if(sender is Button b && _vm.CanStartT1) {b.CaptureMouse();e.Handled=true;await _vm.StartT1Async();}}
    private async void StartUp(object sender,MouseButtonEventArgs e)
    {e.Handled=true;await _vm.Programs.ReleaseStartAsync();if(sender is Button b) b.ReleaseMouseCapture();}
    private async void StartLost(object sender,MouseEventArgs e)=>await _vm.Programs.ReleaseStartAsync();
    private async void StartTouchDown(object sender,TouchEventArgs e)
    {if(sender is Button b && _vm.CanStartT1) {b.CaptureTouch(e.TouchDevice);e.Handled=true;await _vm.StartT1Async();}}
    private async void StartTouchUp(object sender,TouchEventArgs e)
    {e.Handled=true;await _vm.Programs.ReleaseStartAsync();if(sender is Button b)b.ReleaseTouchCapture(e.TouchDevice);}
    private async void StartTouchLost(object sender,TouchEventArgs e)=>await _vm.Programs.ReleaseStartAsync();
    private async void JogTouchDown(object sender,TouchEventArgs e)
    {
        if(sender is not Button b || !_vm.CanJog) return;
        var parts=((string)b.Tag).Split(':');b.CaptureTouch(e.TouchDevice);e.Handled=true;
        await _vm.Jog.BeginAsync(int.Parse(parts[0]),int.Parse(parts[1]));
    }
    private async void JogTouchUp(object sender,TouchEventArgs e)
    {e.Handled=true;await _vm.Jog.StopAsync();if(sender is Button b)b.ReleaseTouchCapture(e.TouchDevice);}
    private async void JogTouchLost(object sender,TouchEventArgs e)=>await _vm.Jog.StopAsync();
}
