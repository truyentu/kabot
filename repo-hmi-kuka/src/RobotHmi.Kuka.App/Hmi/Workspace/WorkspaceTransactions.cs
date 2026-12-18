using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Workspace;

public sealed partial class WorkspaceViewModel
{
    private HmiTransactionKey? _transaction;
    private JsonElement _target;
    private string? _ackRevision,_matchedRevision;
    private long _matchedSequence;

    public Task SaveGeometryAsync()=>SaveAsync("geometry","WORKSPACE_SAVE_GEOMETRY");
    public Task SaveSignalsAsync()=>SaveAsync("signals","WORKSPACE_SAVE_SIGNALS");
    public Task SavePolicyAsync()=>SaveAsync("reteach","RETEACH_POLICY_SAVE");
    private async Task SaveAsync(string domain,string operation)
    {
        if(!CanSave(domain)){if(!_disposed){Notice=DisabledReason.Length==0?"Validate the current draft before saving":DisabledReason;Notify();}return;}
        var source=_session.State.Snapshot("hmi")!;
        var key=new HmiTransactionKey("workspace."+domain,Guid.NewGuid().ToString("N"),source.Metadata.SourceSession,source.Generation,source.Metadata.ContextRevision,source.Metadata.SourceSequence);
        _target=domain switch {"geometry"=>WorkspaceDocuments.Geometry(BuildGeometry()),"signals"=>WorkspaceDocuments.Signals(_draftSignals!),_=>WorkspaceDocuments.Policy(DraftPolicy)};
        _transaction=key;_ackRevision=null;_matchedRevision=null;_matchedSequence=0;
        _coordinator.Begin(key,_target);State=WorkspaceEditState.Requested;Notice="Requested once; waiting for correlated ACK and newer readback";Notify();
        try
        {
            if(NeedsReadback||!Pending||!SameContext(key)||GuardReason()!=""){Unknown("Mutation guards changed before submission");return;}
            // Runtime owns transport correlation and adds source_session/context_revision.
            var result=await _runtime.SendAsync(operation,new(){["catalog_revision"]=_draftBaseline!.CatalogRevision,["expected_revision"]=_draftBaseline.Revision(domain),[domain]=_target.Clone()},syncAfter:false);
            if(_disposed||_transaction!=key||NeedsReadback||!Pending)return;
            _coordinator.Expire();if(_coordinator.Get(key.Domain)?.State==HmiTransactionState.Unknown){Unknown("Late ACK after transaction timeout");return;}
            if(!SameContext(key)||!_runtime.Fresh) {Unknown("Source/context changed during save");return;}
            if(!ValidAck(result,domain,key,out var revision)){Unknown("Malformed or mismatched workspace ACK");return;}
            _ackRevision=revision;
            if(_matchedRevision!=null && _matchedRevision!=_ackRevision){Unknown("Readback revision differs from correlated ACK");return;}
            _coordinator.Acknowledge(key,true);State=WorkspaceEditState.Accepted;Notice="ACCEPTED; waiting for newer matching readback";
            CompleteIfConfirmed();Notify();
            if(State==WorkspaceEditState.Accepted && !_disposed && _transaction==key && !NeedsReadback) await _runtime.SyncAsync();
        }
        catch(Exception ex)
        {
            if(_disposed||_transaction!=key||NeedsReadback||!Pending)return;
            _coordinator.Expire();if(_coordinator.Get(key.Domain)?.State==HmiTransactionState.Unknown){Unknown("Late response after transaction timeout");return;}
            // The core's explicit context conflict differs from a no-commit disk refusal,
            // whose message also mentions unchanged revisions.
            var changed=ex.Message.StartsWith("Workspace session/context/catalog/domain revision changed;",StringComparison.Ordinal);
            if(ex.Data["HmiDefinitiveRejection"] is true && ex.Data["HmiDefinitiveReply"] is JsonElement refusal &&
                ValidRefusal(refusal,key) && _runtime.Fresh && SameContext(key) && !changed && _observed?.Revision(domain)==_draftBaseline!.Revision(domain))
            {_coordinator.Acknowledge(key,false);State=WorkspaceEditState.Rejected;Notice="REJECTED: "+ex.Message;Notify();}
            else Unknown("Outcome UNKNOWN: "+ex.Message);
        }
    }
    private bool ValidAck(JsonElement result,string domain,HmiTransactionKey key,out string revision)
    {
        revision="";
        try
        {
            if(!ValidReplyMetadata(result,key)||result.GetProperty("accepted").ValueKind!=JsonValueKind.True||result.GetProperty("adapter").GetString()!="CONFIG_SIM"||result.GetProperty("domain").GetString()!=domain)return false;
            revision=result.GetProperty("revision").GetString()??"";
            return WorkspaceValidation.IsRevision(revision)&&revision!=_draftBaseline!.Revision(domain)&&
                WorkspaceValidation.TryParse(result.GetProperty("workspace"),out var evidence,out _)&&evidence is {Quality:WorkspaceQuality.Valid,Error:""}&&
                evidence.CatalogRevision==_draftBaseline.CatalogRevision&&evidence.Revision(domain)==revision&&Equal(evidence.Document(domain),_target);
        }
        catch(Exception ex) when(ex is InvalidOperationException or KeyNotFoundException or JsonException){return false;}
    }
    private static bool ValidReplyMetadata(JsonElement result,HmiTransactionKey key)
    {
        try
        {
            var metadata=result.GetProperty("hmi_meta").Deserialize<HmiMetadata>();
            // ACK precedes the runtime's automatic SYNC, so it need only be newer
            // than the captured baseline, not newer than the later readback.
            return metadata?.IsValid==true && metadata.SourceSession==key.SourceSession &&
                metadata.ContextRevision==key.ContextRevision && metadata.SourceSequence>key.BaselineSequence;
        }
        catch(Exception ex) when(ex is InvalidOperationException or KeyNotFoundException or JsonException){return false;}
    }
    private static bool ValidRefusal(JsonElement result,HmiTransactionKey key)
    {
        try
        {
            return ValidReplyMetadata(result,key)&&result.GetProperty("success").ValueKind==JsonValueKind.False&&
                result.GetProperty("accepted").ValueKind==JsonValueKind.False&&
                result.GetProperty("error").ValueKind==JsonValueKind.String&&!string.IsNullOrWhiteSpace(result.GetProperty("error").GetString());
        }
        catch(Exception ex) when(ex is InvalidOperationException or KeyNotFoundException or JsonException){return false;}
    }
    public void Refresh()
    {
        if(_disposed||_refreshing)return;_refreshing=true;
        try
        {
            // Deadline wins over evidence arriving on this same callback.
            _coordinator.Expire();
            if(Pending && _transaction is {} expired && _coordinator.Get(expired.Domain)?.State==HmiTransactionState.Unknown)
                Unknown("Workspace transaction timed out; outcome UNKNOWN");
            WorkspaceSnapshot? latest=null;
            if(_runtime.Facts is {} f && f.TryGetProperty("workspace",out var workspace))WorkspaceValidation.TryParse(workspace,out latest,out _);
            _observed=latest;
            if(IsEditing)
            {
                if(!_runtime.Fresh||_draftGeneration!=_session.State.Generation||_draftContext!=_runtime.CaptureContext||latest is not {Quality:WorkspaceQuality.Valid,Error:""}||latest.CatalogRevision!=_draftBaseline!.CatalogRevision)
                    Unknown("Source, generation, session, context, capability catalog or workspace quality changed");
                else if(!NeedsReadback && Pending && _matchedRevision!=null &&
                    (latest.Revision(_draftDomain!)!=_matchedRevision || !Equal(latest.Document(_draftDomain!),_target)))
                    Unknown("Latest workspace readback replaced the pending matching evidence");
                else if(!NeedsReadback && latest.Revision(_draftDomain!)!=_draftBaseline!.Revision(_draftDomain!))
                {
                    var source=_session.State.Snapshot("hmi");
                    if(Pending && _transaction is {} key && source!=null && SameContext(key) && source.Metadata.SourceSequence>key.BaselineSequence && Equal(latest.Document(_draftDomain!),_target) && (_ackRevision==null||_ackRevision==latest.Revision(_draftDomain!)))
                    {
                        if(_coordinator.Observe(key.Domain,source.Metadata,latest.Document(_draftDomain!)))
                        {_matchedRevision=latest.Revision(_draftDomain!);_matchedSequence=source.Metadata.SourceSequence;CompleteIfConfirmed();}
                    }
                    else Unknown("Current workspace domain revision changed; explicit readback required");
                }
            }
            if(!NeedsReadback && !Pending && latest is {Quality:WorkspaceQuality.Valid,Error:""} && _runtime.Fresh)Confirmed=latest;
            if(!IsEditing)LoadEditor();
            Notify();
        }
        finally{_refreshing=false;}
    }
    public void Tick(){if(_disposed)return;_coordinator.Expire();Refresh();}
    public async Task ReadbackAsync()
    {
        if(!CanReadback)return;
        _reading=true;Notify();
        try {await _runtime.SyncAsync();} // Only global SYNC may recover invalidated source evidence.
        finally {_reading=false;}
        if(_disposed)return;
        Refresh();
        if(_runtime.Fresh && _observed is {Quality:WorkspaceQuality.Valid,Error:""})
        {
            Confirmed=_observed; // Deliberate recovery promotes evidence without clearing sticky UNKNOWN.
            _readbackReady=true;
            Notice=NeedsReadback?"Readback refreshed confirmed values; Discard retained draft deliberately, then edit and revalidate":"Confirmed workspace refreshed";
        }
        else Notice="Readback unavailable; retain draft and UNKNOWN outcome";
        Notify();
    }
    private void CompleteIfConfirmed()
    {
        if(NeedsReadback||_transaction is not {} key||_ackRevision==null||_matchedRevision!=_ackRevision||_matchedSequence<=key.BaselineSequence||!SameContext(key)||_coordinator.Get(key.Domain)?.State!=HmiTransactionState.Confirmed)return;
        // A cached match cannot override a later rollback/mismatching source document.
        var source=_session.State.Snapshot("hmi");
        if(!_runtime.Fresh||_observed is not {Quality:WorkspaceQuality.Valid,Error:""} latest||
            source==null||source.Metadata.SourceSequence<_matchedSequence||latest.CatalogRevision!=_draftBaseline!.CatalogRevision||
            latest.Revision(_draftDomain!)!=_ackRevision||!Equal(latest.Document(_draftDomain!),_target))
        {Unknown("Latest workspace evidence no longer confirms the accepted target");return;}
        Confirmed=latest;
        State=WorkspaceEditState.Complete;_editing=false;_draftDomain=null;_draftBaseline=null;_draftSignals=null;_editors.Clear();_editor=null;
        LoadEditor();Notice="COMPLETE: correlated ACK and newer matching domain revision/document";
    }
    private bool SameContext(HmiTransactionKey key)=>_session.State.Generation==key.Generation&&_session.State.Snapshot("hmi") is {} source&&source.Generation==key.Generation&&source.Metadata.SourceSession==key.SourceSession&&source.Metadata.ContextRevision==key.ContextRevision&&_draftContext==_runtime.CaptureContext;
    private void Unknown(string reason)
    {
        if(_disposed||!IsEditing)return;
        if(!NeedsReadback){_coordinator.InvalidateContext();_readbackReady=false;}
        NeedsReadback=true;State=WorkspaceEditState.Unknown;Notice=reason;Notify();
    }
    private static bool Equal(JsonElement left,JsonElement right)=>JsonNode.DeepEquals(JsonNode.Parse(left.GetRawText()),JsonNode.Parse(right.GetRawText()));
}
