using System.Collections.ObjectModel;

namespace RobotController.UI.Hmi.Service;

public sealed record ServiceLedgerRecord(string Id,string Kind,DateOnly Day,string Person,string OrderReference,string Comment,string SourceSession,long Sequence)
{
    public string OperatingHours=>"—";
    public string Date=>Day.ToString("yyyy-MM-dd");
}

/// <summary>Immutable RAM data only. Missing program/recipe adapters are explicitly described in Coverage.</summary>
public sealed record ServiceProjectSnapshot(int Schema,string RobotId,string ModelId,string FrameConvention,string ProjectRevision,string ProjectJson,string Coverage);

public sealed class ServicePackage
{
    public string Id {get;}
    public ServiceProjectSnapshot Snapshot {get;}
    public ReadOnlyCollection<ServiceLedgerRecord> Ledger {get;}
    public string IntegrityFixture {get;}
    public bool Persisted=>false;
    public string Caption=>$"{Id} · {Snapshot.ModelId} · schema {Snapshot.Schema} · persisted:false";
    public ServicePackage(string id,ServiceProjectSnapshot snapshot,IEnumerable<ServiceLedgerRecord> ledger,string integrityFixture)
    {Id=id;Snapshot=snapshot;Ledger=Array.AsReadOnly(ledger.ToArray());IntegrityFixture=integrityFixture;}
}
public sealed record ServiceStagedDraft(string PackageId,ServiceProjectSnapshot Snapshot)
{
    public bool Activated=>false;
    public bool Persisted=>false;
}

public static class ServiceLedgerMerge
{
    public static bool TryMerge(IEnumerable<ServiceLedgerRecord> current,IEnumerable<ServiceLedgerRecord> incoming,out IReadOnlyList<ServiceLedgerRecord> merged,out string error)
    {
        var rows=new Dictionary<string,ServiceLedgerRecord>(StringComparer.Ordinal);
        var days=new Dictionary<(string,DateOnly),string>();
        foreach(var row in current.Concat(incoming))
        {
            if(string.IsNullOrWhiteSpace(row.Id) || row.Sequence is <1 or >9007199254740991 ||
                new[]{row.Kind,row.Person,row.OrderReference,row.Comment,row.SourceSession}.Any(s=>string.IsNullOrWhiteSpace(s) || s.Length>240))
            {merged=[];error="Malformed ledger record";return false;}
            if(rows.TryGetValue(row.Id,out var previous))
            {if(previous==row)continue;merged=[];error="Conflicting stable record ID";return false;}
            var key=(row.Kind,row.Day);
            if(days.TryGetValue(key,out var id) && id!=row.Id)
            {merged=[];error="Duplicate maintenance type/service day";return false;}
            rows.Add(row.Id,row);days.Add(key,row.Id);
        }
        merged=Array.AsReadOnly(rows.Values.OrderByDescending(r=>r.Day).ThenBy(r=>r.Id,StringComparer.Ordinal).ToArray());error="";return true;
    }
}
public sealed record ServiceLedgerGroup(string Kind,IReadOnlyList<ServiceLedgerRecord> Rows);

/// <summary>Immutable presentation values from the frozen confirmation or comparison.</summary>
public sealed record ServiceConfirmationRow(string Label,string Value);
public sealed record ServiceComparisonRow(string Data,string Current,string Proposed);
