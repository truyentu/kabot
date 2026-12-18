using System.IO;
using System.Xml.Linq;

namespace RobotController.Tests.Hmi.Service;

public sealed class ServiceViewContractTests
{
    private static string Root()
    {
        var d=new DirectoryInfo(AppContext.BaseDirectory);
        while(d!=null && !Directory.Exists(Path.Combine(d.FullName,"src","RobotHmi.Kuka.App")))d=d.Parent;
        return d?.FullName??throw new InvalidOperationException("Repository not found");
    }
    [Fact] public void ServiceViewExistsWithMaskedTransientInputsAndExplicitSimControls()
    {
        var path=Path.Combine(Root(),"src","RobotHmi.Kuka.App","Hmi","Service","ServiceWorkspaceView.xaml");
        Assert.True(File.Exists(path),"R12 service view must exist");
        var doc=XDocument.Load(path);XNamespace ns="http://schemas.microsoft.com/winfx/2006/xaml/presentation";
        Assert.Equal(6,doc.Descendants(ns+"PasswordBox").Count());
        Assert.All(doc.Descendants(ns+"PasswordBox"),x=>Assert.DoesNotContain(x.Attributes(),a=>a.Value.Contains("{Binding")));
        Assert.Contains(doc.Descendants(ns+"Button"),b=>b.Attribute("Command")?.Value=="{Binding SimNextCommand}");
        Assert.Contains(doc.Descendants(ns+"Button"),b=>b.Attribute("Command")?.Value=="{Binding ReadbackCommand}");
        Assert.Contains(doc.Descendants(ns+"Button"),b=>b.Attribute("IsEnabled")?.Value=="False" && b.Attribute("ToolTip")!=null);
    }
}
