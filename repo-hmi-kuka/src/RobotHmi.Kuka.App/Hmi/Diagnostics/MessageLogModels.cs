using System.Text.Json.Serialization;
using RobotController.Common.Messages;
namespace RobotController.UI.Hmi.Diagnostics;
public sealed record AlarmOccurrence(
 [property:JsonPropertyName("id")]string Id,[property:JsonPropertyName("revision")]long Revision,
 [property:JsonPropertyName("code")]string Code,[property:JsonPropertyName("severity")]string Severity,
 [property:JsonPropertyName("module")]string Module,[property:JsonPropertyName("text")]string Text,
 [property:JsonPropertyName("active")]bool? Active,[property:JsonPropertyName("ackable")]bool? Ackable,[property:JsonPropertyName("acked")]bool? Acked)
{public bool Eligible=>Active==true && Ackable==true && Acked==false;public string CodeLabel=>$"{Code}\n{Severity}";public string State=>$"{(Active==true?"ACTIVE":"INACTIVE")} / {(Acked==true?"ACKED":Ackable==true?"ACK eligible":"Not ackable")}";}
public sealed record MonitorEvent(
 [property:JsonPropertyName("id")]string Id,[property:JsonPropertyName("sequence")]long Sequence,
 [property:JsonPropertyName("source_session")]string Session,[property:JsonPropertyName("time_ms")]long TimeMs,
 [property:JsonPropertyName("time_basis")]string TimeBasis,[property:JsonPropertyName("kind")]string Kind,
 [property:JsonPropertyName("type")]string Type,[property:JsonPropertyName("severity")]string Severity,[property:JsonPropertyName("text")]string Text)
{public string Time=>DateTimeOffset.FromUnixTimeMilliseconds(TimeMs).ToString("HH:mm:ss.fff 'UTC'");}
public sealed record MessageLogSnapshot
{
 [JsonPropertyName("success")]public bool? Success{get;init;}
 [JsonPropertyName("monitor_api")]public int Api{get;init;}
 [JsonPropertyName("simulation_only")]public bool? SimulationOnly{get;init;}
 [JsonPropertyName("read_id")]public long ReadId{get;init;}
 [JsonPropertyName("occurrences")]public AlarmOccurrence[]? Occurrences{get;init;}
 [JsonPropertyName("events")]public MonitorEvent[]? Events{get;init;}
 [JsonPropertyName("coverage")]public string Coverage{get;init;}="";
 [JsonPropertyName("missing_sequences")]public long[]? Missing{get;init;}
 [JsonPropertyName("persisted")]public bool? Persisted{get;init;}
 [JsonPropertyName("fixture")]public bool? Fixture{get;init;}
 [JsonPropertyName("time_basis")]public string TimeBasis{get;init;}="";
 [JsonPropertyName("hmi_meta")]public HmiMetadata? Metadata{get;init;}
}
public sealed record LogExportPreview(IReadOnlyList<MonitorEvent> Events,string Session,long ReadId,string Coverage,IReadOnlyList<long> Missing,string TimeBasis,string Filter,bool Persisted=false);
public sealed class AlarmOccurrenceStore
{
 public IReadOnlyList<AlarmOccurrence> Rows{get;private set;}=[];
 public void Replace(IEnumerable<AlarmOccurrence> rows){Rows=Array.AsReadOnly(rows.ToArray());}
 public IReadOnlyList<AlarmOccurrence> Eligible()=>Array.AsReadOnly(Rows.Where(r=>r.Eligible).ToArray());
 public void Receipt(IEnumerable<(string Id,long Revision)> targets){}
}
public sealed class EventLogStore
{
 public IReadOnlyList<MonitorEvent> Events{get;private set;}=[];
 public HashSet<string> Types{get;}=["System","Process","User action"];
 public HashSet<string> Classes{get;}=["Info","Warning","Error"];
 public bool UserDefined{get;set;}
 public void Replace(IEnumerable<MonitorEvent> rows){Events=Array.AsReadOnly(rows.ToArray());}
 public IReadOnlyList<MonitorEvent> Visible=>UserDefined?Array.AsReadOnly(Events.Where(e=>Types.Contains(e.Type) && Classes.Contains(e.Severity)).ToArray()):Events;
 public MonitorEvent? VisibleSelection(string? id)=>Visible.FirstOrDefault(e=>e.Id==id);
 public LogExportPreview Export(MessageLogSnapshot snapshot)=>new(Array.AsReadOnly(Visible.ToArray()),snapshot.Metadata!.SourceSession,snapshot.ReadId,snapshot.Coverage,
  Array.AsReadOnly((snapshot.Missing??[]).ToArray()),snapshot.TimeBasis,UserDefined?$"types={string.Join(",",Types.Order())}; classes={string.Join(",",Classes.Order())}":"All");
}
