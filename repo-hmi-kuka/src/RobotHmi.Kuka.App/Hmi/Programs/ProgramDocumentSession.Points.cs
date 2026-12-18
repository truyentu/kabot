using System.Text.RegularExpressions;

namespace RobotController.UI.Hmi.Programs;

public sealed partial class ProgramDocumentSession
{
    public void ChangePoint(string name,double speed,PointCaptureSnapshot? capture)
    {
        ProgramEditPolicy.RequireWritable(Saved);
        var point=PointProgramCodec.Read(Saved with {Source=Source,Data=Data}).Single(p=>p.Name==name);
        var next=point with {Speed=speed,Sample=capture??point.Sample};
        var text=PointProgramCodec.Create(name,next.Kind,speed,next.Sample);
        var sourceMatches=Regex.Matches(Source,PointProgramCodec.MotionPattern(name));
        var dataMatches=Regex.Matches(Data,PointProgramCodec.PointPattern(name));
        if(sourceMatches.Count!=1 || dataMatches.Count!=1) throw new InvalidOperationException("Point has ambiguous or unsupported raw code; draft unchanged");
        var nextSource=Source.Remove(sourceMatches[0].Index,sourceMatches[0].Length).Insert(sourceMatches[0].Index,"  "+text.Instruction);
        // Speed-only changes preserve the entire DAT, including provenance bytes.
        var nextData=capture==null ? Data : Data.Remove(dataMatches[0].Index,dataMatches[0].Length).Insert(dataMatches[0].Index,"  "+text.Declaration);
        Source=nextSource;Data=nextData;
    }
}
