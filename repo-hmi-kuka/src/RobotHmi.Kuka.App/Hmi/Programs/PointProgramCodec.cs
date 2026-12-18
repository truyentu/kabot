using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;

namespace RobotController.UI.Hmi.Programs;

public sealed record PointCaptureSnapshot(string SourceSession,long Sequence,string ModelId,string ToolId,string ToolRevision,string BaseId,string BaseRevision,double[] Pose,double[] Joints);
public sealed record PointProgramRecord(string Name,string Kind,double Speed,PointCaptureSnapshot Sample,string DeclarationHash);
public sealed record PointProgramText(string Declaration,string Instruction);

/// <summary>Versioned comments preserve point provenance without changing the KRL dialect.</summary>
public static class PointProgramCodec
{
    private const string Prefix=";@HMI_POINT ";
    private static string Number(double value)=>value.ToString("G17",CultureInfo.InvariantCulture);
    private static string Hash(string value)=>Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(value.Trim())));
    public static PointProgramText Create(string name,string kind,double speed,PointCaptureSnapshot sample)
    {
        if(string.IsNullOrWhiteSpace(name) || !Regex.IsMatch(name,@"\A[A-Za-z_][A-Za-z0-9_]{0,22}\z") || kind is not ("PTP" or "LIN") || !double.IsFinite(speed) || speed<1 || speed>(kind=="PTP"?100:2000))
            throw new ArgumentException("Invalid point name, motion type or speed");
        if(sample is null || sample.Pose is null || sample.Joints is null || sample.Pose.Length!=6 || sample.Joints.Length!=8 || sample.Pose.Concat(sample.Joints).Any(v=>!double.IsFinite(v)) ||
            string.IsNullOrWhiteSpace(sample.SourceSession) || string.IsNullOrWhiteSpace(sample.ModelId) || sample.Sequence<1 ||
            string.IsNullOrWhiteSpace(sample.ToolRevision) || string.IsNullOrWhiteSpace(sample.BaseRevision) ||
            !Regex.IsMatch(sample.ToolRevision,@"\A[0-9A-Fa-f]{64}\z") || !Regex.IsMatch(sample.BaseRevision,@"\A[0-9A-Fa-f]{64}\z"))
            throw new ArgumentException("Complete matching-frame sample and frame data revisions required");
        var values=new[]{sample.Pose[0],sample.Pose[1],sample.Pose[2],sample.Pose[5],sample.Pose[4],sample.Pose[3],sample.Joints[6],sample.Joints[7]};
        var declaration=$"CONST E6POS {name}={{"+string.Join(", ",new[]{"X","Y","Z","A","B","C","E1","E2"}.Zip(values,(key,value)=>key+" "+Number(value)))+"}";
        var record=new PointProgramRecord(name,kind,speed,sample,Hash(declaration));
        return new(declaration+"\n  "+Prefix+JsonSerializer.Serialize(record),Instruction(record));
    }
    public static string Instruction(PointProgramRecord point)
    {
        if(!double.IsFinite(point.Speed) || point.Speed<1 || point.Speed>(point.Kind=="PTP"?100:2000)) throw new ArgumentException("Invalid speed");
        var velocity=point.Kind=="LIN" ? "$VEL.CP="+Number(point.Speed/1000) : string.Join("\n  ",Enumerable.Range(1,6).Select(i=>$"$VEL_AXIS[{i}]={Number(point.Speed)}"));
        return $";@HMI_MOTION {point.Name} BEGIN\n  {velocity}\n  {point.Kind} {point.Name}\n  ;@HMI_MOTION {point.Name} END";
    }
    public static IReadOnlyList<PointProgramRecord> Read(ProgramPairSnapshot pair)
    {
        try { return ReadValidated(pair); }
        catch(Exception ex) when(ex is JsonException or ArgumentException)
        { throw new InvalidDataException("Malformed point provenance or instruction",ex); }
    }
    private static IReadOnlyList<PointProgramRecord> ReadValidated(ProgramPairSnapshot pair)
    {
        var result=new List<PointProgramRecord>();
        foreach(var line in pair.Data.Replace("\r\n","\n").Split('\n'))
        {
            if(!line.TrimStart().StartsWith(Prefix,StringComparison.Ordinal)) continue;
            PointProgramRecord record;
            PointProgramText validated;
            try
            {
                record=JsonSerializer.Deserialize<PointProgramRecord>(line.TrimStart()[Prefix.Length..]) ?? throw new InvalidDataException("Missing point record");
                // Regenerate from capture so provenance and executable coordinates cannot diverge.
                validated=Create(record.Name,record.Kind,record.Speed,record.Sample);
            }
            catch(Exception ex) when(ex is JsonException or ArgumentException)
            {throw new InvalidDataException("Malformed point provenance",ex);}
            var generatedDeclaration=validated.Declaration.Split('\n')[0];
            if(Hash(generatedDeclaration)!=record.DeclarationHash)
                throw new InvalidDataException($"Point {record.Name}: capture/declaration mismatch; recapture required");
            var matches=Regex.Matches(pair.Data,@"(?im)^\s*(?:CONST|DECL)\s+E6POS\s+"+Regex.Escape(record.Name)+@"\s*=\s*\{[^\r\n]*\}\s*$");
            if(matches.Count!=1 || Hash(matches[0].Value)!=record.DeclarationHash || result.Any(p=>p.Name.Equals(record.Name,StringComparison.OrdinalIgnoreCase)))
                throw new InvalidDataException($"Point {record.Name}: declaration changed or ambiguous; recapture required");
            var blocks=Regex.Matches(pair.Source.Replace("\r\n","\n"),MotionPattern(record.Name));
            if(blocks.Count!=1) throw new InvalidDataException($"Point {record.Name}: motion block missing or ambiguous");
            var velocity=Regex.Match(blocks[0].Value,record.Kind=="LIN" ? @"\$VEL\.CP=([^\r\n]+)" : @"\$VEL_AXIS\[1\]=([^\r\n]+)");
            if(!velocity.Success || !double.TryParse(velocity.Groups[1].Value,NumberStyles.Float,CultureInfo.InvariantCulture,out var speed)) throw new InvalidDataException("Invalid point velocity");
            record=record with {Speed=record.Kind=="LIN"?speed*1000:speed};
            var expected=Instruction(record);
            if(!pair.Source.Replace("\r\n","\n").Contains(expected,StringComparison.Ordinal))
                throw new InvalidDataException($"Point {record.Name}: instruction/provenance mismatch; edit via inline form or recapture");
            result.Add(record);
        }
        return result.AsReadOnly();
    }
    public static string MotionPattern(string name)=>@"(?ms)^[ \t]*;@HMI_MOTION "+Regex.Escape(name)+@" BEGIN\r?\n.*?^[ \t]*;@HMI_MOTION "+Regex.Escape(name)+@" END[^\r\n]*";
    public static PointProgramRecord AtCaret(ProgramPairSnapshot pair,int line)
    {
        var lines=pair.Source.Replace("\r\n","\n").Split('\n');
        if(line<1 || line>lines.Length) throw new InvalidOperationException("Place the caret on a supported PTP/LIN motion");
        var match=Regex.Match(lines[line-1],@"^\s*(PTP|LIN)\s+([A-Za-z_][A-Za-z0-9_]*)\s*$",RegexOptions.IgnoreCase);
        if(!match.Success) throw new InvalidOperationException("Place the caret on a supported PTP/LIN motion");
        var point=Read(pair).SingleOrDefault(p=>p.Name.Equals(match.Groups[2].Value,StringComparison.OrdinalIgnoreCase) && p.Kind.Equals(match.Groups[1].Value,StringComparison.OrdinalIgnoreCase));
        return point??throw new InvalidOperationException("Raw motion has no verified point metadata; inline Change unavailable");
    }
    public static string PointPattern(string name)=>@"(?m)^[ \t]*(?:CONST|DECL) E6POS "+Regex.Escape(name)+@"=\{[^\r\n]*\}\r?\n[ \t]*;@HMI_POINT [^\r\n]*";
}
