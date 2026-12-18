namespace RobotController.UI.Hmi.Programs;

public enum DirtyDocumentChoice { Save, Discard, Cancel }
public enum ProgramFileKind { Module, Source, Data }
public static class ProgramDocumentEntry
{
    public static ProgramDocumentSession? Resolve(ProgramDocumentSession? current,DirtyDocumentChoice choice,ProgramPairStore store,Func<ProgramPairSnapshot> target)
    {
        if(current?.Dirty==true && choice==DirtyDocumentChoice.Cancel) return current;
        // Fully resolve and validate destination before changing the old draft or saved revision.
        var pair=target();
        if(current?.Dirty==true && choice==DirtyDocumentChoice.Save) current.Save(store);
        if(current?.Saved.ModuleId==pair.ModuleId) pair=store.Read(pair.ModuleId);
        return new ProgramDocumentSession(pair);
    }
}
public sealed record ProgramArchiveSnapshot(string ArchiveId,DateTimeOffset CapturedAt,ProgramPairSnapshot Pair);
public sealed class ProgramRamArchive
{
    private readonly List<ProgramArchiveSnapshot> _snapshots=[];
    public IReadOnlyList<ProgramArchiveSnapshot> Snapshots=>_snapshots.AsReadOnly();
    public ProgramArchiveSnapshot Capture(ProgramPairSnapshot pair)
    {
        var snapshot=new ProgramArchiveSnapshot(Guid.NewGuid().ToString("N"),DateTimeOffset.UtcNow,pair);
        _snapshots.Add(snapshot);return snapshot;
    }
}
