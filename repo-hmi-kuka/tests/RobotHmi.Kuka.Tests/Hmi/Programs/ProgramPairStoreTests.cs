using System.IO;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Programs;

public class ProgramPairStoreTests
{
    private static string Root()=>Path.Combine(Path.GetTempPath(),"RobotController-HmiTests",Guid.NewGuid().ToString("N"));
    [Fact]
    public void SavedPairIsRevisionedAndStaleWriterCannotOverwrite()
    {
        var path=Root();var store=new ProgramPairStore(path);
        var first=store.Create("Demo","DEF Demo()\nEND","DEFDAT Demo\nENDDAT");
        var second=store.Save(first,"SRC v2","DAT v2");
        Assert.Equal(2,second.Revision); Assert.Equal(first.ModuleId,second.ModuleId);
        Assert.Equal(second,new ProgramPairStore(path).Read(first.ModuleId));
        Assert.Throws<InvalidOperationException>(()=>store.Save(first,"stale SRC","stale DAT"));
        Assert.Equal(second,store.Read(first.ModuleId));
    }
    [Theory]
    [InlineData(PairSaveStage.SourceWritten)] [InlineData(PairSaveStage.DataWritten)] [InlineData(PairSaveStage.BeforeCommit)]
    public void InterruptedSaveNeverExposesHalfPair(PairSaveStage stage)
    {
        var path=Root();var store=new ProgramPairStore(path);var first=store.Create("Demo","old SRC","old DAT");
        var fault=new ProgramPairStore(path,s=> {if(s==stage) throw new IOException("Injected write interruption");});
        Assert.Throws<IOException>(()=>fault.Save(first,"new SRC","new DAT"));
        Assert.Equal(first,new ProgramPairStore(path).Read(first.ModuleId));
        Assert.Equal(2,store.Save(first,"retry SRC","retry DAT").Revision);
    }
    [Theory] [InlineData("../Demo")] [InlineData("A.src")] [InlineData("1Demo")] [InlineData("á")] [InlineData("ABCDEFGHIJKLMNOPQRSTUVWXY")]
    public void InvalidNameCannotEscapeWorkspace(string name)
        => Assert.Throws<ArgumentException>(()=>new ProgramPairStore(Root()).Create(name,"SRC","DAT"));
    [Fact]
    public void DuplicateNamesAreCaseInsensitiveAndReadIsContained()
    {
        var store=new ProgramPairStore(Root());store.Create("Demo","SRC","DAT");
        Assert.Throws<InvalidOperationException>(()=>store.Create("demo","SRC","DAT"));
        Assert.Throws<ArgumentException>(()=>store.Read("../../outside"));
        Assert.Single(store.List());
    }
}
