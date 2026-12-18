using System.Windows;
using System.Windows.Threading;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Input;
using RobotController.UI.Hmi.Bridge;
namespace RobotController.UI.Hmi.Shell;
public partial class HmiShellView : Window
{
    public const double DefaultTwinPaneWidth = 632.0, MinTwinPaneWidth = 340.0, MaxTwinPaneWidth = 820.0;
    private readonly DispatcherTimer _qualityTimer=new() { Interval=TimeSpan.FromMilliseconds(50) };
    private readonly EventHandler _qualityTickHandler;
    private readonly Action _sessionChangedHandler;
    private readonly Action<bool> _twinStateHandler;
    private double _lastTwinWidth = DefaultTwinPaneWidth;
    private bool _polling, _closed;
    private readonly HmiShellViewModel _vm;
    public HmiShellView(HmiShellViewModel viewModel)
    {
        _vm=viewModel;InitializeComponent(); DataContext=viewModel;
        TwinObserver.AttachShell(viewModel);
        _twinStateHandler = _ => ApplyTwinSplitLayout();
        viewModel.Twin3dStateChanged += _twinStateHandler;
        ApplyTwinSplitLayout();
        _sessionChangedHandler = () => { if (!_closed && !viewModel.Session.State.IsConnected) _ = Dispatcher.BeginInvoke(async () => { if (!_closed) try { await viewModel.SyncTechPackHostTickAsync(); } catch { } }); };
        viewModel.Session.Changed += _sessionChangedHandler;
        _qualityTickHandler=async (_,_)=>
        {
            if(_polling) return;_polling=true;
            try
            {
                viewModel.Session.RefreshQuality();viewModel.Workspace.Tick();viewModel.Welding.TickTimeout();
                await viewModel.Programs.StartHold.TickAsync();await viewModel.Session.Runtime.SyncAsync();await viewModel.Jog.TickAsync();
                await viewModel.SyncTechPackHostTickAsync();
            }
            catch { }
            finally {_polling=false;}
        };
        _qualityTimer.Tick+=_qualityTickHandler;
        Loaded+=(_,_)=>_qualityTimer.Start();
        Closed+=(_,_)=>
        {
            _closed = true;
            _qualityTimer.Stop();
            _qualityTimer.Tick-=_qualityTickHandler;
            viewModel.Session.Changed -= _sessionChangedHandler;
            viewModel.Twin3dStateChanged -= _twinStateHandler;
            _simTools?.Close();
            TwinObserver.DetachAndDispose();
            DataContext=null;
        };
        PreviewKeyDown+=(_,e)=>
        {
            if(e.Key!=Key.Escape) return;
            if(viewModel.Menu.IsOpen) viewModel.Menu.Close();
            else if(viewModel.Popup!=null) viewModel.ClosePopupCommand.Execute(null);
            else if(viewModel.HasWorkspaceClose) viewModel.CloseWorkspaceCommand.Execute(null);
            else return; // Let the active editor/dialog handle its own Escape.
            e.Handled=true;
        };
        Activated+=(_,_)=> {if(viewModel.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(true);};
        Deactivated+=async (_,_)=> {try {if(_simTools?.IsActive==true) return; if(viewModel.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(false); await viewModel.ReleaseVirtualInputsAsync();} catch {}};
        Closing+=async (_,_)=> {try {if(viewModel.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(false); await viewModel.ReleaseVirtualInputsAsync();} catch {}};
        IsVisibleChanged+=async (_,_)=> {try {if(viewModel.Session.Ipc is GenericDaemonIpcAdapter a) a.SetWindowFocus(IsVisible); if(!IsVisible) await viewModel.ReleaseVirtualInputsAsync();} catch {}};
    }
    private SimToolsView? _simTools;
    private bool _openingSimTools;
    private async void ShowSimTools(object sender,RoutedEventArgs e)
    {
        if(_simTools!=null) {_simTools.Activate();return;}
        if(_openingSimTools) return;_openingSimTools=true;
        try
        {
            await _vm.SetSimToolsOpenAsync(true);
            _simTools=new SimToolsView(_vm) {Owner=this,WindowStartupLocation=WindowStartupLocation.CenterOwner};
            _simTools.Closed+=(_,_)=>_simTools=null;
            _simTools.Show();
        }
        catch { }
        finally {_openingSimTools=false;}
    }
    public void SetTwinSplitWidth(double width)
    {
        _lastTwinWidth = Math.Clamp(double.IsFinite(width) ? width : DefaultTwinPaneWidth, MinTwinPaneWidth, MaxTwinPaneWidth);
        if (_vm.Twin3dOpen) ApplyTwinSplitLayout();
    }
    public void ResetTwinSplit()
    {
        _lastTwinWidth = DefaultTwinPaneWidth;
        if (!_vm.Twin3dOpen) _vm.SetTwin3dOpen(true); else ApplyTwinSplitLayout();
    }
    private void ApplyTwinSplitLayout()
    {
        if (_vm.Twin3dOpen)
        {
            TwinColumn.MinWidth = MinTwinPaneWidth; TwinColumn.MaxWidth = MaxTwinPaneWidth;
            TwinColumn.Width = new GridLength(Math.Clamp(_lastTwinWidth, MinTwinPaneWidth, MaxTwinPaneWidth), GridUnitType.Pixel);
        }
        else
        {
            if (TwinColumn.ActualWidth >= MinTwinPaneWidth) _lastTwinWidth = Math.Clamp(TwinColumn.ActualWidth, MinTwinPaneWidth, MaxTwinPaneWidth);
            TwinColumn.MinWidth = 0; TwinColumn.MaxWidth = double.PositiveInfinity; TwinColumn.Width = new GridLength(0, GridUnitType.Pixel);
        }
    }
    private void OnTwinSplitDragCompleted(object sender, DragCompletedEventArgs e)
    { if (_vm.Twin3dOpen && TwinColumn.ActualWidth >= MinTwinPaneWidth) _lastTwinWidth = Math.Clamp(TwinColumn.ActualWidth, MinTwinPaneWidth, MaxTwinPaneWidth); }
    private void OnTwinSplitDoubleClick(object sender, MouseButtonEventArgs e) { ResetTwinSplit(); e.Handled = true; }
    private void OnTwinSplitPreviewMouseDown(object sender, MouseButtonEventArgs e) { if (e.ClickCount == 2) { ResetTwinSplit(); e.Handled = true; } }
}
