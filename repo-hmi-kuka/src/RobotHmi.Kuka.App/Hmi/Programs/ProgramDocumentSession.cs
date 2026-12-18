using System.Text.RegularExpressions;

namespace RobotController.UI.Hmi.Programs;

public sealed partial class ProgramDocumentSession
{
    public ProgramPairSnapshot Saved {get;private set;}
    public string Source {get;private set;}
    public string Data {get;private set;}
    public bool Dirty => Source!=Saved.Source || Data!=Saved.Data;
    public ProgramSourceArtifact? Loaded {get;private set;}
    public string? LoadedToken {get;private set;}
    private bool _loadedUsable;
    public bool CanStart => _loadedUsable && !Dirty && Loaded?.ModuleId==Saved.ModuleId && Loaded.Revision==Saved.Revision && LoadedToken!=null;
    public ProgramDocumentSession(ProgramPairSnapshot saved) {Saved=saved;Source=saved.Source;Data=saved.Data;}
    public void EditSource(string source) {ProgramEditPolicy.RequireWritable(Saved);Source=source;}
    public void EditData(string data) {ProgramEditPolicy.RequireWritable(Saved);Data=data;}
    public void CommitInstruction(string pointName,string declaration,string instruction)
    {
        ProgramEditPolicy.RequireWritable(Saved);
        if(!Regex.IsMatch(pointName,@"\A[A-Za-z_][A-Za-z0-9_]{0,22}\z")) throw new ArgumentException("Invalid point name");
        if(Regex.IsMatch(Data,@"\b"+Regex.Escape(pointName)+@"\b",RegexOptions.IgnoreCase)) throw new InvalidOperationException("Point name exists");
        var end=Regex.Matches(Source,@"(?m)^\s*END\s*$").LastOrDefault() ?? throw new InvalidOperationException("SRC requires a final END");
        var dataEnd=Regex.Matches(Data,@"(?m)^\s*ENDDAT\s*$").LastOrDefault() ?? throw new InvalidOperationException("DAT requires ENDDAT");
        // Compute both candidates before publishing either local draft.
        var nextSource=Source.Insert(end.Index,"  "+instruction+"\n");
        var nextData=Data.Insert(dataEnd.Index,"  "+declaration+"\n");
        Source=nextSource;Data=nextData;
    }
    public void Save(ProgramPairStore store) { ProgramEditPolicy.RequireWritable(Saved);var committed=store.Save(Saved,Source,Data);Saved=committed; }
    public ProgramSourceArtifact PrepareSelect()
    {
        if(Dirty) throw new InvalidOperationException("Save or cancel the draft before explicit Select");
        return ProgramSourceArtifact.Create(Saved);
    }
    public bool ConfirmSelect(ProgramSourceArtifact requested,string loadedToken)
    {
        if(Dirty || string.IsNullOrWhiteSpace(loadedToken)) return false;
        var current=PrepareSelect();
        if(requested.ModuleId!=current.ModuleId || requested.Revision!=current.Revision || requested.Source!=current.Source) return false;
        Loaded=requested;LoadedToken=loadedToken;_loadedUsable=true;return true;
    }
    public void InvalidateLoaded() {_loadedUsable=false;}
}
