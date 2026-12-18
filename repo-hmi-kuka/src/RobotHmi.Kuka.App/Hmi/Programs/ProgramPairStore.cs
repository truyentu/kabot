using System.IO;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
namespace RobotController.UI.Hmi.Programs;

public sealed record ProgramPairSnapshot(string ModuleId,string Name,long Revision,string Source,string Data);
public enum PairSaveStage { SourceWritten, DataWritten, BeforeCommit }
public sealed class ProgramPairStore(string root,Action<PairSaveStage>? fault=null)
{
    private readonly string _root=Path.GetFullPath(root);
    private sealed record PairHead(string ModuleId,string Name,long Revision,string Version);
    private sealed record PairRecord(string ModuleId,string Name,long Revision,string SourceHash,string DataHash);
    private static string Hash(string content)=>Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(Encoding.UTF8.GetBytes(content)));
    private FileStream Lock()
    {
        Directory.CreateDirectory(_root);
        return new FileStream(Path.Combine(_root,"writer.lock"),FileMode.OpenOrCreate,FileAccess.ReadWrite,FileShare.None);
    }
    public ProgramPairSnapshot Create(string name,string source,string data)
    {
        if(!Regex.IsMatch(name,@"\A[A-Za-z][A-Za-z0-9_]{0,23}\z",RegexOptions.CultureInvariant))
            throw new ArgumentException("Module name: 1–24 ASCII characters, starting with a letter");
        using var gate=Lock();
        if(List().Any(m=>m.Name.Equals(name,StringComparison.OrdinalIgnoreCase)))
            throw new InvalidOperationException("Module name already exists");
        return Commit(new(Guid.NewGuid().ToString("N"),name,1,source,data));
    }
    public ProgramPairSnapshot Save(ProgramPairSnapshot previous,string source,string data)
    {
        using var gate=Lock();var current=Read(previous.ModuleId);
        if(current!=previous) throw new InvalidOperationException("Saved pair revision changed; reload before saving");
        return Commit(previous with {Revision=previous.Revision+1,Source=source,Data=data});
    }
    public ProgramPairSnapshot Duplicate(ProgramPairSnapshot previous,string name)
    {
        if(Read(previous.ModuleId)!=previous) throw new InvalidOperationException("Source revision changed");
        var renamed=RenameBodies(previous,name);
        return Create(name,renamed.Source,renamed.Data);
    }
    private static (string Source,string Data) RenameBodies(ProgramPairSnapshot pair,string name)
    {
        if(!Regex.IsMatch(name,@"\A[A-Za-z][A-Za-z0-9_]{0,23}\z")) throw new ArgumentException("Invalid module name");
        string Header(string text,string keyword)
        {
            var pattern=@"(?im)^(\s*"+keyword+@"\s+)"+Regex.Escape(pair.Name)+@"\b";
            var matches=Regex.Matches(text,pattern);
            if(matches.Count!=1) throw new InvalidOperationException("Unsupported module header; raw KRL preserved");
            var match=matches[0];var rest=text.Remove(match.Index,match.Length);
            if(Regex.IsMatch(rest,@"\b"+Regex.Escape(pair.Name)+@"\b",RegexOptions.IgnoreCase))
                throw new InvalidOperationException("Module-name references require explicit migration; raw KRL preserved");
            return text[..match.Index]+match.Groups[1].Value+name+text[(match.Index+match.Length)..];
        }
        return (Header(pair.Source,"DEF"),Header(pair.Data,"DEFDAT"));
    }
    public ProgramPairSnapshot Rename(ProgramPairSnapshot previous,string name)
    {
        using var gate=Lock();
        if(Read(previous.ModuleId)!=previous) throw new InvalidOperationException("Saved pair revision changed");
        if(List().Any(p=>p.ModuleId!=previous.ModuleId && p.Name.Equals(name,StringComparison.OrdinalIgnoreCase))) throw new InvalidOperationException("Module name already exists");
        var body=RenameBodies(previous,name);
        return Commit(previous with {Name=name,Revision=previous.Revision+1,Source=body.Source,Data=body.Data});
    }
    public void Delete(ProgramPairSnapshot previous,bool isOpen=false,bool isSelected=false,bool isProtected=false)
    {
        if(isOpen || isSelected || isProtected) throw new InvalidOperationException("Open, Selected or protected module cannot be deleted");
        using var gate=Lock();if(Read(previous.ModuleId)!=previous) throw new InvalidOperationException("Saved pair revision changed");
        // Logical tombstone only: immutable versions and head remain recoverable.
        var folder=ModulePath(previous.ModuleId);var tombstone=Path.Combine(folder,$"deleted-{Guid.NewGuid():N}.tmp");
        DurableWrite(tombstone,JsonSerializer.Serialize(previous with {Source="",Data=""}));
        File.Move(tombstone,Path.Combine(folder,"deleted.json"));
    }
    private string ModulePath(string moduleId)
    {
        if(!Guid.TryParseExact(moduleId,"N",out _)) throw new ArgumentException("Invalid module identity");
        return Path.Combine(_root,moduleId);
    }
    private static void DurableWrite(string path,string text)
    {
        using var stream=new FileStream(path,FileMode.CreateNew,FileAccess.Write,FileShare.None);
        var bytes=Encoding.UTF8.GetBytes(text);stream.Write(bytes);stream.Flush(true);
    }
    private ProgramPairSnapshot Commit(ProgramPairSnapshot snapshot)
    {
        var folder=ModulePath(snapshot.ModuleId);Directory.CreateDirectory(folder);
        // Each attempt has a unique immutable version; interrupted attempts never become head.
        var version=$"r{snapshot.Revision}-{Guid.NewGuid():N}";
        var versionPath=Path.Combine(folder,version);Directory.CreateDirectory(versionPath);
        DurableWrite(Path.Combine(versionPath,snapshot.Name+".src"),snapshot.Source);fault?.Invoke(PairSaveStage.SourceWritten);
        DurableWrite(Path.Combine(versionPath,snapshot.Name+".dat"),snapshot.Data);fault?.Invoke(PairSaveStage.DataWritten);
        DurableWrite(Path.Combine(versionPath,"record.json"),JsonSerializer.Serialize(new PairRecord(snapshot.ModuleId,snapshot.Name,snapshot.Revision,Hash(snapshot.Source),Hash(snapshot.Data))));
        var commitPath=Path.Combine(folder,$"head-{Guid.NewGuid():N}.tmp");
        DurableWrite(commitPath,JsonSerializer.Serialize(new PairHead(snapshot.ModuleId,snapshot.Name,snapshot.Revision,version)));
        fault?.Invoke(PairSaveStage.BeforeCommit);
        // Single-file same-volume rename publishes both files together. No reader uses loose SRC/DAT.
        File.Move(commitPath,Path.Combine(folder,"head.json"),true);
        return snapshot;
    }
    public ProgramPairSnapshot Read(string moduleId)
    {
        var folder=ModulePath(moduleId);
        if(File.Exists(Path.Combine(folder,"deleted.json"))) throw new InvalidOperationException("Module is logically deleted");
        var head=JsonSerializer.Deserialize<PairHead>(File.ReadAllText(Path.Combine(folder,"head.json"))) ?? throw new InvalidDataException("Invalid pair head");
        if(head.ModuleId!=moduleId || !Regex.IsMatch(head.Name,@"\A[A-Za-z][A-Za-z0-9_]{0,23}\z") ||
            !Regex.IsMatch(head.Version,@"\Ar[1-9][0-9]*-[0-9a-f]{32}\z")) throw new InvalidDataException("Invalid contained pair manifest");
        var path=Path.Combine(folder,head.Version);
        var record=JsonSerializer.Deserialize<PairRecord>(File.ReadAllText(Path.Combine(path,"record.json"))) ?? throw new InvalidDataException("Invalid pair record");
        var source=File.ReadAllText(Path.Combine(path,head.Name+".src"));var data=File.ReadAllText(Path.Combine(path,head.Name+".dat"));
        if(record.ModuleId!=head.ModuleId || record.Name!=head.Name || record.Revision!=head.Revision || Hash(source)!=record.SourceHash || Hash(data)!=record.DataHash)
            throw new InvalidDataException("Pair identity/hash mismatch");
        return new(moduleId,head.Name,head.Revision,source,data);
    }
    public IReadOnlyList<ProgramPairSnapshot> List()
    {
        if(!Directory.Exists(_root)) return [];
        return Directory.EnumerateDirectories(_root).Where(p=>Guid.TryParseExact(Path.GetFileName(p),"N",out _) && File.Exists(Path.Combine(p,"head.json")) && !File.Exists(Path.Combine(p,"deleted.json")))
            .Select(p=>Read(Path.GetFileName(p))).OrderBy(p=>p.Name,StringComparer.OrdinalIgnoreCase).ToArray();
    }
}
