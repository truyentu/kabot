using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
namespace RobotController.UI.Hmi.Jog;

/// <summary>Own vector artwork carried from the approved R04 prototype, not bitmap controls.</summary>
public partial class JogSymbolView : UserControl
{
    public static readonly DependencyProperty SymbolProperty=DependencyProperty.Register(nameof(Symbol),typeof(string),typeof(JogSymbolView),new PropertyMetadata("axis",Changed));
    public string Symbol { get=>(string)GetValue(SymbolProperty); set=>SetValue(SymbolProperty,value); }
    public JogSymbolView() {InitializeComponent();Update();}
    private static void Changed(DependencyObject d,DependencyPropertyChangedEventArgs e)=>((JogSymbolView)d).Update();
    private void Update()
    {
        if(IconPath==null) return;
        IconPath.Data=Geometry.Parse(Symbol switch
        {
            "axis"=>"M6,30 L21,30 15,21 25,17 17,8 29,5 M7,29 L4,16 15,8",
            "world"=>"M18,6 A12,12 0 1 0 18,30 A12,12 0 1 0 18,6 M18,6 A5,12 0 1 0 18,30 A5,12 0 1 0 18,6 M6,18 L30,18 M9,10 L27,26 M10,26 L26,10",
            "base"=>"M6,11 L28,6 34,29 12,34 Z M8,18 L31,13 M10,26 L33,21 M15,9 L21,31 M23,7 L29,30",
            "tool"=>"M8,31 L25,13 24,6 31,3 30,11 24,14 8,31",
            "keys"=>"M4,24 L32,24 32,33 4,33 Z M9,22 L9,12 21,9 27,15 27,22 M9,13 L5,20",
            "sync"=>"M7,7 C-3,11 13,32 20,23 C30,15 13,-2 7,7 M17,16 C7,20 23,41 30,32 C40,24 23,7 17,16",
            "flange"=>"M7,26 L16,16 22,21 13,31 Z M17,15 L24,7 32,14 25,22 M23,7 L20,4 M29,14 L33,16",
            _=>"M19,11 L15,22 8,32 M15,22 L25,33 M19,11 L28,20 M18,12 L10,19 M20,3 A3,3 0 1 0 20,9 A3,3 0 1 0 20,3"
        });
    }
}
