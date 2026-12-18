using System.ComponentModel;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Media;

namespace RobotController.UI.Hmi.Shell;

public partial class MainMenuView : UserControl
{
    private HmiShellViewModel? _vm;
    public MainMenuView() { InitializeComponent(); DataContextChanged+=ChangedContext; Unloaded+=(_,_)=>Detach(); Loaded+=(_,_)=>Attach(); }
    private void ChangedContext(object sender,DependencyPropertyChangedEventArgs e) { Detach(); Attach(); }
    private void Attach()
    {
        if (_vm!=null || DataContext is not HmiShellViewModel vm) return;
        _vm=vm; vm.Menu.PropertyChanged+=MenuChanged; vm.Router.Changed+=Build; Build();
    }
    private void Detach() { if(_vm is {} vm) { vm.Menu.PropertyChanged-=MenuChanged;vm.Router.Changed-=Build;_vm=null; } }
    private void MenuChanged(object? sender,PropertyChangedEventArgs e)=>Build();
    private void Place(FrameworkElement element,double x,double y,double width,double height)
    { element.Width=width;element.Height=height;Canvas.SetLeft(element,x);Canvas.SetTop(element,y);Surface.Children.Add(element); }
    private Button Button(string text,Action action,double x,double y,double width,double height,bool enabled=true)
    {
        var button=new Button { Content=text,Style=(Style)FindResource("HmiButton"),IsEnabled=enabled,FontFamily=new("Arial"),FontSize=12 };
        if(!enabled) button.ToolTip="Deferred — no implemented approved destination/command";
        button.Click+=(_,_)=>action(); Place(button,x,y,width,height);return button;
    }
    private void Build()
    {
        if(_vm is not {} vm) return; Surface.Children.Clear();
        Place(new Border { Background=Brushes.White },0,0,38,450);
        Place(new Border
        {
            BorderBrush=new SolidColorBrush(Color.FromRgb(255,120,14)),
            BorderThickness=new(5),
            Background=new SolidColorBrush(Color.FromRgb(230,230,230))
        },38,0,522,450);
        Place(new TextBlock
        {
            Text="Main menu",
            Background=new SolidColorBrush(Color.FromRgb(255,136,49)),
            Foreground=Brushes.White,
            Padding=new(10,5,0,0),
            FontFamily=new("Arial"),
            FontWeight=FontWeights.Bold,
            FontSize=13
        },43,5,512,26);
        var close=Button("×",vm.Menu.Close,0,38,39,43);
        close.Background=new SolidColorBrush(Color.FromRgb(255,124,4));
        close.Foreground=Brushes.White;close.FontSize=30;
        System.Windows.Automation.AutomationProperties.SetName(close,"Close menu");
        var home=Button("",vm.Menu.Home,49,36,60,40);
        home.Content=new System.Windows.Shapes.Path
        {
            Width=27,Height=27,Stretch=Stretch.Uniform,
            Fill=Brushes.Orange,Stroke=Brushes.DarkSlateGray,StrokeThickness=1.5,
            Data=Geometry.Parse("M 0,12 L 13,0 27,12 22,12 22,27 16,27 16,18 10,18 10,27 5,27 5,12 Z")
        };
        System.Windows.Automation.AutomationProperties.SetName(home,"Menu Home");
        var back=Button("◀",()=>vm.Menu.Back(),119,36,60,40);back.FontSize=20;
        System.Windows.Automation.AutomationProperties.SetName(back,"Menu Back");
        Place(new Border { Background=new SolidColorBrush(Color.FromRgb(163,169,173)) },47,81,508,20);
        var columnIndex=0;
        foreach(var column in vm.Menu.Columns)
        {
            var x=47+columnIndex++*170;
            Place(new TextBlock {Text=column.Label,FontFamily=new("Arial"),FontSize=12,Foreground=Brushes.White,TextAlignment=TextAlignment.Center,VerticalAlignment=VerticalAlignment.Center},x,83,164,18);
            var itemHeight=column.Items.Count>7 ? System.Math.Floor(288.0/column.Items.Count) : 40.0;
            var row=0;
            foreach(var item in column.Items)
            {
                var button=Button(item.Label,()=>vm.Menu.Choose(column.Id,item),x,101+row++*itemHeight,164,itemHeight,vm.Menu.IsEnabled(item));
                if(item.Child==null && item.Label.Length>22) button.FontSize=item.Label.Length>26?9.0:10.2;
                button.HorizontalContentAlignment=HorizontalAlignment.Left;button.Padding=new(9,0,0,0);
                button.BorderThickness=new(0,0,0,1);
                button.Background=new LinearGradientBrush(Colors.White,Color.FromRgb(228,228,228),90);
                if(item.Child!=null)
                {
                    var content=new Grid { Width=149 };
                    content.Children.Add(new TextBlock {Text=item.Label,FontSize=item.Label.Length>22?11.0:12.0,Margin=new(0,0,15,0),VerticalAlignment=VerticalAlignment.Center});
                    content.Children.Add(new TextBlock {Text="▶",FontSize=16,HorizontalAlignment=HorizontalAlignment.Right,VerticalAlignment=VerticalAlignment.Center});
                    button.Content=content;
                }
                if(item.Child!=null && vm.Menu.Path.Contains(item.Child)) button.Background=new LinearGradientBrush(Color.FromRgb(114,215,244),Color.FromRgb(3,169,239),90);
            }
        }
        Place(new Border { Background=new SolidColorBrush(Color.FromRgb(255,120,14)) },38,390,522,5);
        var recentPanel=new StackPanel { Orientation=Orientation.Horizontal };
        var recentScroller=new ScrollViewer {Content=recentPanel,HorizontalScrollBarVisibility=ScrollBarVisibility.Auto,VerticalScrollBarVisibility=ScrollBarVisibility.Disabled};
        var compactScrollbar=new Style(typeof(ScrollBar));
        compactScrollbar.Setters.Add(new Setter(HeightProperty,9.0));
        compactScrollbar.Setters.Add(new Setter(MinHeightProperty,0.0));
        recentScroller.Resources.Add(typeof(ScrollBar),compactScrollbar);
        Place(recentScroller,45,400,510,45);
        foreach(var route in vm.Menu.Recent)
        {
            var label=route switch {
                "E05F-BACKWARD-R01/config"=>"Backward motion\nConfig (§6.16)",
                "E05F-BACKWARD-R01/warning"=>"Backward motion\nWarning & dry-run",
                "E05F-BACKWARD-R01/boundary"=>"Backward motion\nUndo & M15 audit",
                "E05F-BACKWARD-R01"=>"Backward motion\nConfig & M15 audit",
                "E05D3-EXTCALIB-R01/fixed-tcp"=>"Calibrate Fixed\nTool (5D/6D)",
                "E05D3-EXTCALIB-R01/fixed-numeric"=>"Calibrate Fixed\nNumeric (WORLD)",
                "E05D3-EXTCALIB-R01/workpiece-direct"=>"Calibrate WP\nDirect (3-point)",
                "E05D3-EXTCALIB-R01/workpiece-indirect"=>"Calibrate WP\nIndirect (4-CAD)",
                "E05D3-EXTCALIB-R01/ext-root"=>"Ext. Kinematic\nRoot (4-pin)",
                "E05D3-EXTCALIB-R01/ext-offset"=>"Ext. Kinematic\nOffset (3-point)",
                "E05D3-EXTCALIB-R01/ext-tool"=>"Calibrate Fixed\nExt. kin. offset",
                "E05D3-EXTCALIB-R01/ext-tool-numeric"=>"Calibrate Fixed\nExt. tool numeric",
                "E05D3-EXTCALIB-R01/linear-unit"=>"Ext. Kinematic\nLinear (3-touch)",
                "E05D3-EXTCALIB-R01/linear-numeric"=>"Ext. Kinematic\nLinear (numeric)",
                "E05D3-EXTCALIB-R01/tool-direction"=>"Calibrate\nTool direction (#X)",
                "E05D3-EXTCALIB-R01"=>"Calibrate\nExt. & Fixed Tool",
                "UI06-STATION-R09"=>"External axes\nStation",
                "UI06-COUPLING-R09"=>"External axes\nCoupling",
                "UI06-EXT-JOG-R09"=>"External axes\nJog groups",
                "UI06-ROOT-R09"=>"Ext. Kinematic\nRoot numeric",
                "UI06-OFFSET-R09"=>"Ext. Kinematic\nOffset numeric",
                "E05E-SYSTEM-R01/variables"=>"Display\nVariable",
                "E05E-SYSTEM-R01/network"=>"Start-up\nNetwork config",
                "E05E-SYSTEM-R01/safety"=>"Configuration\nSafety config",
                "E05E-SYSTEM-R01/eco-auth"=>"Miscellaneous\nECO / Auth status",
                "E05E-SYSTEM-R01"=>"System\nConfig & Honesty",
                "E05D2-LOAD-R01/payload"=>"Calibrate Tool\nPayload data",
                "E05D2-LOAD-R01/supplementary"=>"Calibrate\nSupplementary load",
                "E05D2-LOAD-R01/long-texts"=>"Service\nLong texts",
                "E05D2-LOAD-R01"=>"Start-up\nLoad & Long texts",
                "E05D1-CALIBRATION-R01/tolerances"=>"Calibrate\nTolerances",
                "E05D1-CALIBRATION-R01/abc-world"=>"Calibrate Tool\nABC World",
                "UI05-ABC-WORLD-R08/tool"=>"Calibrate Tool\nABC World",
                "UI05-ABC-WORLD-R08"=>"Calibrate Tool\nABC World",
                "E05D1-CALIBRATION-R01/abc-2point"=>"Calibrate Tool\nABC 2-point",
                "E05D1-CALIBRATION-R01/xyz-reference"=>"Calibrate Tool\nXYZ Reference",
                "E05D1-CALIBRATION-R01/base-indirect"=>"Calibrate Base\nIndirect",
                "E05D1-CALIBRATION-R01"=>"Start-up\nCalibrate",
                "E05C-COMMISSIONING-R01/limits"=>"Service\nSoftware limit switch",
                "E05C-COMMISSIONING-R01/mastering"=>"Master\nMastering & EMD",
                "E05C-COMMISSIONING-R01/reference"=>"Master\nReference ($MAMES)",
                "E05C-COMMISSIONING-R01/unmaster"=>"Master\nUnmaster",
                "E05C-COMMISSIONING-R01"=>"Start-up\nCommissioning",
                "E05B-MONITORING-R01/warmup"=>"Miscellaneous\nWarm-up monitoring",
                "E05B-MONITORING-R01/collision"=>"Miscellaneous\nCollision detection",
                "E05B-MONITORING-R01/torque"=>"Miscellaneous\nTorque monitoring",
                "E05B-MONITORING-R01"=>"Miscellaneous\nMotion monitoring",
                "UI02-POSITION-R04"=>"Display\nActual position",
                "UI02-JOG-GENERAL-R04"=>"Jogging Options\nGeneral",
                "UI02-JOG-KEYS-R04"=>"Jogging Options\nKeys",
                "UI02-ACTIVE-FRAMES-R04"=>"Jogging Options\nAct. Tool/Base",
                "UI03-NAVIGATOR-R05"=>"File\nNavigator",
                "UI03-NAVIGATOR-R05/system"=>"SUBMIT int.\nSystem Navigator",
                "UI03-EDITOR-SELECTED-R06"=>"Editor\nSelected program",
                "UI03-EDITOR-OPEN-R06"=>"Editor\nOpen program",
                "UI04-RUNMODE-R07"=>"Program\nRun mode",
                "UI04-INTERPRETER-R07"=>"Robot interpreter",
                "UI04-BLOCK-MONITOR-R07"=>"Program\nBlock monitor",
                "UI04-EXECUTION-FLOW-R07"=>"Program\nExecution",
                "UI07-INLINE-R10"=>"ArcTech welding\nSeam / inline",
                "UI07-RECIPE-R10"=>"ArcTech welding\nRecipe editor",
                "UI07-CONTEXT-R10"=>"ArcTech welding\nProgram context",
                "UI07-PROCESS-R10"=>"ArcTech welding\nProcess monitor",
                "UI08-MESSAGES-R11"=>"Diagnosis\nMessages",
                "UI08-LOG-R11"=>"Diagnosis\nLogbook",
                "UI08-LOG-R11/config"=>"Diagnosis\nLogbook config",
                "UI08-CALLER-STACK-R11"=>"Diagnosis\nCaller stack",
                "UI08-INTERRUPTS-R11"=>"Diagnosis\nInterrupts",
                "UI09-HELP-INFO-R01/bundle"=>"Diagnosis\nSupport bundle",
                "UI09-HELP-INFO-R01/cycle"=>"Help > Info\nCycle timing",
                "UI09-HELP-INFO-R01"=>"Help\nInfo",
                "UI08-IO-R11"=>"Display\nDigital I/O",
                "UI08-DIAGNOSTICS-R11"=>"Diagnosis\nDiagnostics",
                "UI08-USERS-R12"=>"Configuration\nUser group",
                "UI08-MAINTENANCE-R12"=>"Service\nMaintenance",
                "UI08-BACKUP-R12"=>"File\nBackup Manager",
                "UI08-RESTORE-R12"=>"File\nRestore from…",
                "UI07-SUBMIT-CONFIG-R10"=>"Configuration\nSubmit lifecycle",
                "UI07-SUBMIT-CONFIG-R10/folds"=>"SUBMIT int.\nProtected folds",
                "UI07-SUBMIT-CONFIG-R10/conflicts"=>"SUBMIT int.\n$OUT conflicts",
                "UI06-CELL-PACKAGE-16X10"=>"Start-up\nCell & Robot Package",
                "UI06-STUDIO-JOB-16X10"=>"File\nStudio Job (OLP)",
                "E06-AUTEXT-CONFIG-R01"=>"Configuration\nAutomatic External",
                "E06-AUTEXT-MONITOR-R01"=>"Display · I/O\nAutomatic External",
                _=>route};
            if(route.StartsWith("UI05-",StringComparison.Ordinal)
                && !route.StartsWith("UI05-ABC-WORLD-R08",StringComparison.Ordinal))
                label=$"Calibrate {(route.EndsWith("/base",StringComparison.Ordinal)?"Base":"Tool")}\n" +
                      $"{(route.StartsWith("UI05-FRAME-NUMERIC",StringComparison.Ordinal)?"Numeric input":"Tool/Base data")}";
            var recent=Button(label,()=>{vm.NavigateCommand.Execute(route);vm.Menu.Close();},0,0,160,36);
            Surface.Children.Remove(recent);
            recent.Margin=new(0,0,5,0);
            recent.HorizontalContentAlignment=HorizontalAlignment.Left;
            recentPanel.Children.Add(recent);
        }
    }
}
