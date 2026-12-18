using System.Text;
using System.Text.Json;

namespace RobotController.UI.Hmi.Service;

/// <summary>Read-only bounded comparison of the exact pinned snapshots. No activation or writes.</summary>
internal static class ServiceRestoreComparison
{
    private const int MaxLeaves=256,MaxValue=240,MaxText=60000;
    private static readonly string[] Roots=["active_tool_id","active_tool_revision","active_base_id","active_base_revision","tools","bases","station"];
    public static IReadOnlyList<ServiceComparisonRow> Rows(ServiceProjectSnapshot current,ServicePackage package)
    {
        using var left=JsonDocument.Parse(current.ProjectJson);
        using var right=JsonDocument.Parse(package.Snapshot.ProjectJson);
        // Operator summary follows the approved groups. Exact revisions, catalog
        // values and the bounded ledger merge remain in the detailed comparison.
        return Array.AsReadOnly(new ServiceComparisonRow[]{
            new("Program","Unavailable · adapter missing","Unavailable · no proposed value"),
            new("Frames",Frames(left.RootElement),Frames(right.RootElement)),
            new("Station",Station(left.RootElement),Station(right.RootElement)),
            new("Recipe","Unavailable · adapter missing","Unavailable · no proposed value"),
            new("Project revision",Clip(current.ProjectRevision),Clip(package.Snapshot.ProjectRevision))});
    }
    private static string Field(JsonElement node,string key)=>node.ValueKind==JsonValueKind.Object &&
        node.TryGetProperty(key,out var value) && value.ValueKind==JsonValueKind.String && !string.IsNullOrWhiteSpace(value.GetString())?
        Clip(value.GetString()!):"—";
    private static string Frames(JsonElement node)=>Clip($"Tool: {Field(node,"active_tool_id")}\nBase: {Field(node,"active_base_id")}\nCatalog values: see details");
    private static string Station(JsonElement node)
    {
        if(node.ValueKind!=JsonValueKind.Object || !node.TryGetProperty("station",out var station) || station.ValueKind!=JsonValueKind.Object)return "Unknown · not supplied";
        if(!station.TryGetProperty("saved",out var saved) || saved.ValueKind!=JsonValueKind.Object)return "Unknown · inspect supplied details";
        return Clip($"{Field(saved,"station_id")}\n{Field(saved,"policy")} · unit {Field(saved,"unit_id")}\nConfiguration: see details");
    }
    public static string Describe(ServiceProjectSnapshot current,ServicePackage package,IEnumerable<ServiceLedgerRecord> ledger)
    {
        var output=new StringBuilder();
        output.AppendLine("Current project revision: "+Clip(current.ProjectRevision));
        output.AppendLine("Proposed draft revision: "+Clip(package.Snapshot.ProjectRevision));
        output.AppendLine("Data · Current → Proposed draft (read only)");
        var a=Flatten(current.ProjectJson,out var limitedA);var b=Flatten(package.Snapshot.ProjectJson,out var limitedB);
        foreach(var path in a.Keys.Concat(b.Keys).Distinct(StringComparer.Ordinal).Order(StringComparer.Ordinal))
        {
            var left=a.GetValueOrDefault(path,"[absent]");var right=b.GetValueOrDefault(path,"[absent]");
            output.AppendLine($"{(left==right?"UNCHANGED":"CHANGE")} {path}\n  Current: {left}\n  Proposed: {right}");
            if(output.Length>MaxText-1500){output.AppendLine("[Comparison display limit reached; additional values omitted.]");break;}
        }
        if(limitedA || limitedB)output.AppendLine("[Value/depth/256-leaf display limit reached; additional snapshot values omitted.]");
        output.AppendLine("Maintenance merge plan · exact IDs; no rows removed:");
        var existing=ledger.ToArray();
        if(!ServiceLedgerMerge.TryMerge(existing,package.Ledger,out var merged,out var error))
        {output.AppendLine("Merge blocked: "+error);return output.ToString();}
        var incoming=package.Ledger.Select(r=>r.Id).ToHashSet(StringComparer.Ordinal);
        var count=0;
        foreach(var row in existing.OrderByDescending(r=>r.Day).ThenBy(r=>r.Id,StringComparer.Ordinal))
        {
            if(count++>=256 || output.Length>MaxText-1500){output.AppendLine("[Ledger display limit reached; additional records omitted.]");break;}
            output.AppendLine($"RETAIN {Clip(row.Id)} · {DescribeRow(row)}"+(incoming.Contains(row.Id)?" · exact ID deduplicated":" · current row preserved"));
        }
        foreach(var row in merged.Where(r=>existing.All(e=>e.Id!=r.Id)).OrderBy(r=>r.Day).ThenBy(r=>r.Id,StringComparer.Ordinal))
        {
            if(count++>=256 || output.Length>MaxText-1500){output.AppendLine("[Ledger display limit reached; additional records omitted.]");break;}
            output.AppendLine($"ADD {Clip(row.Id)} · {DescribeRow(row)}");
        }
        if(count==0)output.AppendLine("No ledger additions / retained rows.");
        output.AppendLine("Programs / recipe: unavailable; no proposed values. Active Tool/Base/station/program/outputs unchanged.");
        output.AppendLine("activated:false / persisted:false. SIM_OK is injected fixture; no digest/authenticity claim.");
        return output.ToString();
    }
    private static string DescribeRow(ServiceLedgerRecord row)=>$"{Clip(row.Kind)} / {row.Date} / {Clip(row.Person)} / {Clip(row.OrderReference)} / {Clip(row.Comment)} / source {Clip(row.SourceSession)} seq {row.Sequence}";
    private static string Clip(string value)=>value.Length<=MaxValue?value:value[..MaxValue]+"… [truncated]";
    private static SortedDictionary<string,string> Flatten(string json,out bool limited)
    {
        var values=new SortedDictionary<string,string>(StringComparer.Ordinal);var hitLimit=false;
        using var doc=JsonDocument.Parse(json);
        void Visit(JsonElement node,string path,int depth)
        {
            if(values.Count>=MaxLeaves || depth>12){hitLimit=true;return;}
            if(node.ValueKind==JsonValueKind.Object)
            {
                if(!node.EnumerateObject().Any()){values[path]="{}";return;}
                foreach(var field in node.EnumerateObject().OrderBy(f=>f.Name,StringComparer.Ordinal))
                {
                    // Snapshot scope has no secrets; never display accidental credential fields.
                    if(field.Name.Contains("password",StringComparison.OrdinalIgnoreCase) || field.Name.Contains("credential",StringComparison.OrdinalIgnoreCase) || field.Name.Contains("secret",StringComparison.OrdinalIgnoreCase))continue;
                    Visit(field.Value,path+"."+Clip(field.Name),depth+1);
                    if(values.Count>=MaxLeaves){hitLimit=true;break;}
                }
            }
            else if(node.ValueKind==JsonValueKind.Array)
            {
                if(node.GetArrayLength()==0){values[path]="[]";return;}
                var index=0;
                foreach(var item in node.EnumerateArray())
                {
                    var key=item.ValueKind==JsonValueKind.Object && item.TryGetProperty("id",out var id) && id.ValueKind==JsonValueKind.String?Clip(id.GetString()??""):index.ToString();
                    Visit(item,$"{path}[{key}]",depth+1);index++;
                    if(values.Count>=MaxLeaves){hitLimit=true;break;}
                }
            }
            else {var text=node.ValueKind==JsonValueKind.String?node.GetString()??"":node.GetRawText();if(text.Length>MaxValue)hitLimit=true;values[path]=Clip(text);}
        }
        foreach(var root in Roots)if(doc.RootElement.TryGetProperty(root,out var node))Visit(node,root,0);
        limited=hitLimit;return values;
    }
}
