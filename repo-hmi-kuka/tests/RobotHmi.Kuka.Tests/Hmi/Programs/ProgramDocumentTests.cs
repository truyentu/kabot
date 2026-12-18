using System.IO;
using RobotController.UI.Hmi.Programs;
namespace RobotController.Tests.Hmi.Programs;

public class ProgramDocumentTests
{
    [Fact]
    public void SaveNeverUpdatesLoadedAndDirtyCannotStartOrSelect()
    {
        var store=new ProgramPairStore(Path.Combine(Path.GetTempPath(),"RobotController-HmiTests",Guid.NewGuid().ToString("N")));
        var document=new ProgramDocumentSession(store.Create("Demo","DEF Demo()\nEND","DEFDAT Demo\nENDDAT"));
        var first=document.PrepareSelect();Assert.True(document.ConfirmSelect(first,"token-1"));Assert.True(document.CanStart);
        document.CommitInstruction("P1","CONST E6POS P1={X 10,Y 0,Z 0,A 0,B 0,C 0}","PTP P1");
        Assert.True(document.Dirty);Assert.False(document.CanStart);
        Assert.Throws<InvalidOperationException>(()=>document.PrepareSelect());
        document.Save(store);Assert.False(document.Dirty);Assert.False(document.CanStart);Assert.Equal(1,document.Loaded!.Revision);
        Assert.False(document.ConfirmSelect(first,"late-token"));
        Assert.True(document.ConfirmSelect(document.PrepareSelect(),"token-2"));Assert.True(document.CanStart);
    }
    [Fact]
    public void CanonicalSourceMapRetainsRawStatementsAndDatCoordinates()
    {
        var pair=new ProgramPairSnapshot(Guid.NewGuid().ToString("N"),"Demo",2,"DEF Demo()\nWAIT SEC 1\nEND",
            "DEFDAT Demo\n; keep comment\nDECL E6POS HOME={X 600,Y 0,Z 900,A 0,B 90,C 0}\nDECL REAL custom=12\nENDDAT");
        var artifact=ProgramSourceArtifact.Create(pair);
        Assert.Contains("CONST E6POS HOME=",artifact.Source);Assert.Contains("DECL REAL custom=12",artifact.Source);
        Assert.Contains("; keep comment",artifact.Source);
        var map=artifact.Map.Single(m=>m.File=="Demo.src" && m.OriginalLine==2);
        Assert.Equal("WAIT SEC 1",artifact.Source.Split('\n')[map.MergedLine-1]);
        Assert.Equal(64,artifact.Sha256.Length);
    }
}
