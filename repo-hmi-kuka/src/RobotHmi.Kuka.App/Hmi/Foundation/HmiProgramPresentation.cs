using System.Globalization;
using System.Text.Json;

namespace RobotController.UI.Hmi.Foundation;

/// <summary>Operator identity from the immutable loaded source map, never transport IDs.</summary>
public static class HmiProgramPresentation
{
 public static string Loaded(HmiSimRuntimeClient runtime)
 {
  if(!runtime.Fresh || runtime.Facts is not {} f || !f.TryGetProperty("loaded",out var loaded) || loaded.ValueKind!=JsonValueKind.Object)return "—";
  string? name=null;
  if(loaded.TryGetProperty("source_map",out var map) && map.ValueKind==JsonValueKind.Array)
   foreach(var row in map.EnumerateArray())
    if(row.ValueKind==JsonValueKind.Object && row.TryGetProperty("File",out var file) && file.ValueKind==JsonValueKind.String &&
       file.GetString() is {} path && path.EndsWith(".src",StringComparison.OrdinalIgnoreCase))
    {name=System.IO.Path.GetFileName(path.Replace('\\','/'));break;}
  if(string.IsNullOrWhiteSpace(name))return "—";
  var revision=loaded.TryGetProperty("saved_revision",out var value) && value.ValueKind==JsonValueKind.Number && value.TryGetInt64(out var rev) && rev>0
   ?rev.ToString(CultureInfo.InvariantCulture):"—";
  return $"{name} · r{revision}";
 }
}
