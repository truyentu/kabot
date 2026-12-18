using System.IO;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Programs;

public class ProgramProtectionTests
{
    [Theory]
    [InlineData("REFERENCE")]
    [InlineData("reference")]
    public void ProtectedDocumentRejectsEveryDraftMutationAndSave(string name)
    {
        var root=Path.Combine(Path.GetTempPath(),"RobotController-HmiTests",Guid.NewGuid().ToString("N"));
        var store=new ProgramPairStore(root);
        var pair=store.Create(name,$"DEF {name}()\nEND\n",$"DEFDAT {name}\nENDDAT\n");
        var document=new ProgramDocumentSession(pair);
        Assert.Throws<InvalidOperationException>(()=>document.EditSource("changed SRC"));
        Assert.Throws<InvalidOperationException>(()=>document.EditData("changed DAT"));
        Assert.Throws<InvalidOperationException>(()=>document.CommitInstruction("P1","declaration","instruction"));
        Assert.Throws<InvalidOperationException>(()=>document.ChangePoint("P1",20,null));
        Assert.Throws<InvalidOperationException>(()=>document.Save(store));
        Assert.Equal(pair.Source,document.Source);Assert.Equal(pair.Data,document.Data);
        Assert.False(document.Dirty);Assert.Equal(pair,store.Read(pair.ModuleId));
        // Protection does not prevent read-only Open/Select preparation.
        Assert.NotNull(document.PrepareSelect());
    }
}
