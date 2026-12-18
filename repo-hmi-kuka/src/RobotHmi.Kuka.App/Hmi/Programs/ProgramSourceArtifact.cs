using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;

namespace RobotController.UI.Hmi.Programs;

public sealed record SourceLine(int MergedLine,string File,int OriginalLine);
public sealed record ProgramSourceArtifact(string ModuleId,long Revision,string Source,string Sha256,IReadOnlyList<SourceLine> Map)
{
    public IReadOnlyList<object> PointFrames {get;init;}=[];
    public static ProgramSourceArtifact Create(ProgramPairSnapshot pair)
    {
        var lines=new List<string>();var map=new List<SourceLine>();
        void Add(string line,string file,int original) {lines.Add(line);map.Add(new(lines.Count,file,original));}
        var data=pair.Data.Replace("\r\n","\n").Split('\n');
        for(var i=0;i<data.Length;i++)
        {
            var line=data[i];
            if(Regex.IsMatch(line,@"^\s*(DEFDAT\b.*|ENDDAT\s*)$",RegexOptions.IgnoreCase)) continue;
            // Exact declaration text is preserved except the point storage qualifier expected by the executor.
            line=Regex.Replace(line,@"^(\s*)DECL(\s+(?:E6POS|POS|FRAME|E6AXIS|AXIS)\s+)","$1CONST$2",RegexOptions.IgnoreCase);
            Add(line,pair.Name+".dat",i+1);
        }
        var source=pair.Source.Replace("\r\n","\n").Split('\n');
        for(var i=0;i<source.Length;i++) Add(source[i],pair.Name+".src",i+1);
        var merged=string.Join("\n",lines);
        var points=PointProgramCodec.Read(pair);
        return new(pair.ModuleId,pair.Revision,merged,Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(merged))),map.AsReadOnly())
        {PointFrames=points.Select(p=>(object)new {tool_id=p.Sample.ToolId,tool_revision=p.Sample.ToolRevision,base_id=p.Sample.BaseId,base_revision=p.Sample.BaseRevision,model_id=p.Sample.ModelId}).ToArray()};
    }
}
