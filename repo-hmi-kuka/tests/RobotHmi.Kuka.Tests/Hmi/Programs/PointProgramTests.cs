using System.Text.Json;
using System.IO;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Programs;

public sealed class PointProgramTests
{
    private static PointCaptureSnapshot Sample()=>new("session",42,"model","tool",new string('A',64),"base",new string('B',64),[100,200,300,10,20,30],[1,2,3,4,5,6,7,8]);
    [Fact] public void LinUsesMetersPerSecondAndRetainsFrameRevisionAcrossPairRoundTrip()
    {
        var point=PointProgramCodec.Create("P1","LIN",250,Sample());
        var pair=new ProgramPairSnapshot("id","Demo",1,"DEF Demo()\n"+point.Instruction+"\nEND", "DEFDAT Demo\n"+point.Declaration+"\nENDDAT");
        Assert.Contains("$VEL.CP=0.25",pair.Source);
        var decoded=Assert.Single(PointProgramCodec.Read(pair));
        Assert.Equal(Sample().ToolRevision,decoded.Sample.ToolRevision);
        Assert.Equal(Sample().Pose,decoded.Sample.Pose);
        var artifact=ProgramSourceArtifact.Create(pair);
        Assert.Single(artifact.PointFrames);
        Assert.Contains("\"tool_revision\"",JsonSerializer.Serialize(artifact.PointFrames));
    }
    [Fact] public void RawDeclarationEditCannotReuseOldCaptureMetadata()
    {
        var point=PointProgramCodec.Create("P1","LIN",100,Sample());
        var pair=new ProgramPairSnapshot("id","Demo",1,"DEF Demo()\n"+point.Instruction+"\nEND", "DEFDAT Demo\n"+point.Declaration.Replace("X 100","X 101")+"\nENDDAT");
        Assert.Throws<InvalidDataException>(()=>PointProgramCodec.Read(pair));
    }
    [Fact] public void SpeedChangePreservesPointBytesAndTouchUpIsAtomic()
    {
        var point=PointProgramCodec.Create("P1","PTP",20,Sample());
        var pair=new ProgramPairSnapshot("id","Demo",1,"DEF Demo()\nWAIT SEC 0.2 ; keep raw\n"+point.Instruction+"\nEND", "DEFDAT Demo\n"+point.Declaration+"\nENDDAT");
        var document=new ProgramDocumentSession(pair);
        document.ChangePoint("P1",30,null);
        Assert.Equal(pair.Data,document.Data);
        Assert.Contains("WAIT SEC 0.2 ; keep raw",document.Source);
        Assert.Contains("$VEL_AXIS[1]=30",document.Source);
        var priorSource=document.Source;var priorData=document.Data;
        Assert.Throws<ArgumentException>(()=>document.ChangePoint("P1",101,Sample()));
        Assert.Equal(priorSource,document.Source);Assert.Equal(priorData,document.Data);
        var next=Sample() with {Pose=[111,222,333,10,20,30],Sequence=43};
        document.ChangePoint("P1",30,next);
        Assert.Equal(111,Assert.Single(PointProgramCodec.Read(document.Saved with {Source=document.Source,Data=document.Data})).Sample.Pose[0]);
        Assert.Equal(pair,document.Saved);
    }
    [Theory] [InlineData(double.NaN)] [InlineData(0)] [InlineData(2001)]
    public void InvalidLinVelocityCannotCreateProgram(double speed)=>Assert.Throws<ArgumentException>(()=>PointProgramCodec.Create("P1","LIN",speed,Sample()));
    [Fact] public void ChangeResolvesMotionAtCaretAndRejectsEndLine()
    {
        var first=PointProgramCodec.Create("P1","PTP",20,Sample());var second=PointProgramCodec.Create("P2","LIN",100,Sample());
        var pair=new ProgramPairSnapshot("id","Demo",1,"DEF Demo()\n"+first.Instruction+"\n"+second.Instruction+"\nEND", "DEFDAT Demo\n"+first.Declaration+"\n"+second.Declaration+"\nENDDAT");
        var lines=pair.Source.Split('\n');var line=Array.FindIndex(lines,l=>l.Trim()=="LIN P2")+1;
        Assert.Equal("P2",PointProgramCodec.AtCaret(pair,line).Name);
        Assert.Throws<InvalidOperationException>(()=>PointProgramCodec.AtCaret(pair,lines.Length));
    }

    [Theory]
    [InlineData("Sample",true)] [InlineData("Sample",false)]
    [InlineData("Pose",true)] [InlineData("Joints",true)]
    [InlineData("ToolRevision",true)] [InlineData("Name",true)]
    public void InvalidNestedProvenanceAlwaysReportsInvalidData(string field,bool explicitNull)
    {
        var point=PointProgramCodec.Create("P1","PTP",20,Sample());
        var lines=point.Declaration.Split('\n');var marker=lines[1].IndexOf(";@HMI_POINT ",StringComparison.Ordinal);
        var json=System.Text.Json.Nodes.JsonNode.Parse(lines[1][(marker+12)..])!.AsObject();
        var owner=field is "Pose" or "Joints" or "ToolRevision"?json["Sample"]!.AsObject():json;
        if(explicitNull)owner[field]=null;else owner.Remove(field);
        var data=lines[0]+"\n  ;@HMI_POINT "+json.ToJsonString();
        var pair=new ProgramPairSnapshot("id","Demo",1,"DEF Demo()\n"+point.Instruction+"\nEND","DEFDAT Demo\n"+data+"\nENDDAT");
        Assert.Throws<InvalidDataException>(()=>PointProgramCodec.Read(pair));
    }
    [Fact] public void EditedSampleCannotClaimUnchangedDeclarationProvenance()
    {
        var point=PointProgramCodec.Create("P1","PTP",20,Sample());
        var altered=point.Declaration.Replace("\"Pose\":[100,200,300", "\"Pose\":[101,200,300");
        Assert.NotEqual(point.Declaration,altered);
        var pair=new ProgramPairSnapshot("id","Demo",1,"DEF Demo()\n"+point.Instruction+"\nEND","DEFDAT Demo\n"+altered+"\nENDDAT");
        Assert.Throws<InvalidDataException>(()=>PointProgramCodec.Read(pair));
    }
}
