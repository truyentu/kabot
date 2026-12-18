using System.Text.Json;
namespace RobotController.UI.Hmi.Foundation;

/// <summary>One coherent active-frame snapshot. Catalog selection is never activation.</summary>
public sealed record HmiActiveFrame(string Id,string Name,string Revision,bool Stale=false);
public sealed record HmiActiveFrames(HmiActiveFrame Tool,HmiActiveFrame Base)
{
 public static HmiActiveFrames? Read(HmiSimRuntimeClient runtime)
 {
  if(!runtime.Fresh || runtime.Facts is not {} facts) return null;
  HmiActiveFrame? Frame(string kind,string catalog)
  {
   string? Text(JsonElement value,string key)=>value.TryGetProperty(key,out var text) && text.ValueKind==JsonValueKind.String && !string.IsNullOrWhiteSpace(text.GetString())?text.GetString():null;
   var id=Text(facts,"active_"+kind+"_id");var revision=Text(facts,"active_"+kind+"_revision");
   if(id==null || revision==null || !facts.TryGetProperty(catalog,out var rows) || rows.ValueKind!=JsonValueKind.Array) return null;
   foreach(var row in rows.EnumerateArray())
    if(row.ValueKind==JsonValueKind.Object && Text(row,"id")==id) return new(id,Text(facts,"active_"+kind+"_name")??Text(row,"name")??id,revision,
        facts.TryGetProperty("active_"+kind+"_stale",out var stale) && stale.ValueKind==JsonValueKind.True);
   return null;
  }
  var tool=Frame("tool","tools");var basis=Frame("base","bases");
  return tool==null || basis==null?null:new(tool,basis);
 }
 public string Details=>$"Tool: {Tool.Name} [{Tool.Id}]\nRevision: {Tool.Revision}{(Tool.Stale?" · saved changed; Use required":"")}\nBase: {Base.Name} [{Base.Id}]\nRevision: {Base.Revision}{(Base.Stale?" · saved changed; Use required":"")}";
}
