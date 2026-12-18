using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Diagnostics;
using RobotController.UI.Hmi.Foundation;
namespace RobotController.Tests.Hmi.Diagnostics;
public class MessageLogTransactionTests
{
 private sealed class F:IDisposable
 {
  public long Now,Seq=1;public Mock<IIpcClientService> Ipc=new();public HmiSessionContext Session;
  public MessageLogWorkspaceViewModel Vm;public MessageLogSnapshot Next=MessageLogTests.Sample();
  public TaskCompletionSource<IpcMessage?>? Pending;public List<JsonElement> Requests=[];
  public string Role="Expert";
  public F()
  {
   Session=new(Ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,@"E:\isolated","tcp://127.0.0.1:1","tcp://127.0.0.1:2"),a=>a(),new(()=>Now));
   Session.State.BeginConnection();Sync();
   Ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns((string t,object p,CancellationToken _)=>
   {
    var j=JsonSerializer.SerializeToElement(p);Requests.Add(j);var op=j.GetProperty("op").GetString();
    if(op is "MESSAGES_READ" or "LOG_READ")return Task.FromResult<IpcMessage?>(IpcMessage.Create("HMI_SIM",JsonSerializer.SerializeToElement(Next)));
    if(Pending!=null)return Pending.Task;
    return Task.FromResult<IpcMessage?>(Receipt(j));
   });
   Vm=new(Session);
  }
  public IpcMessage Receipt(JsonElement j)=>IpcMessage.Create("HMI_SIM",JsonSerializer.SerializeToElement(new {success=true,accepted=true,base_read_id=j.GetProperty("read_id").GetInt64(),acknowledged=j.GetProperty("occurrences"),hmi_meta=MessageLogTests.Sample().Metadata}));
  public void Sync()
  {
   var meta=MessageLogTests.Sample(Seq++).Metadata!;
   Session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new{live=true}),true);
   Session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(new{role=Role,sim_mode="T1",execution_state="IDLE",loaded=(object?)null,worker_active=false,jog_moving=false,virtual_enable=false,model_id="",active_tool_id="tool_default",active_base_id="world",hmi_meta=meta}));
  }
  public async Task Ready(){await Vm.RefreshCommand.ExecuteAsync(null);Vm.SelectedOccurrence=Vm.ActiveRows[0];}
  public void Dispose(){Vm.Dispose();Session.Dispose();}
 }
 [Fact]public void EntryModuleAndHelpNavigationDoNotDispatch(){using var f=new F();f.Vm.OpenPage(true);f.Vm.UserDefined=true;f.Vm.FilterCommand.Execute(null);f.Vm.OpenPage(false);f.Vm.ExpandCommand.Execute(null);Assert.Empty(f.Requests);}
 [Fact]public async Task AckReceiptNeverChangesSourceUntilNewerReadback()
 {using var f=new F();await f.Ready();await f.Vm.OkCommand.ExecuteAsync(null);Assert.True(f.Vm.WaitingReadback);Assert.False(f.Vm.SelectedOccurrence!.Acked);Assert.True(f.Vm.SelectedOccurrence.Active);f.Next=MessageLogTests.Sample(2) with{Occurrences=[MessageLogTests.Alarm(acked:true)]};await f.Vm.RefreshCommand.ExecuteAsync(null);Assert.False(f.Vm.WaitingReadback);Assert.True(f.Vm.SelectedOccurrence!.Acked);Assert.True(f.Vm.SelectedOccurrence.Active);}
 [Fact]public async Task NonAckableCannotSend(){using var f=new F();f.Next=f.Next with{Occurrences=[MessageLogTests.Alarm(ackable:false)]};await f.Ready();Assert.False(f.Vm.OkCommand.CanExecute(null));f.Vm.OkCommand.Execute(null);Assert.Single(f.Requests);}
 [Fact]public async Task AllOkPinsEligibleIdsAndRevisions()
 {using var f=new F();f.Next=f.Next with{Occurrences=[MessageLogTests.Alarm(),MessageLogTests.Alarm("drive",ackable:false)]};await f.Ready();await f.Vm.AllOkCommand.ExecuteAsync(null);var targets=f.Requests.Last().GetProperty("occurrences");Assert.Equal(1,targets.GetArrayLength());Assert.Equal("gas",targets[0].GetProperty("id").GetString());Assert.Equal(1,targets[0].GetProperty("revision").GetInt64());Assert.Equal(2,f.Vm.Alarms.Rows.Count);}
 [Fact]public async Task PendingLocksRepeatAndNavigationNoReplay()
 {using var f=new F();await f.Ready();f.Pending=new();var task=f.Vm.OkCommand.ExecuteAsync(null);Assert.True(f.Vm.Busy);Assert.False(f.Vm.AllOkCommand.CanExecute(null));Assert.False(f.Vm.RefreshCommand.CanExecute(null));int navigated=0;f.Vm.NavigationRequested+=_=>navigated++;f.Vm.NavigateCommand.Execute("close");Assert.Equal(0,navigated);f.Pending.SetResult(f.Receipt(f.Requests.Last()));await task;f.Vm.OpenPage(true);Assert.Equal(2,f.Requests.Count);}
 [Theory][InlineData("null")][InlineData("session")][InlineData("context")][InlineData("target")]
 public async Task UncertainLateForeignAckDoesNotMutateOrReplay(string fault)
 {using var f=new F();await f.Ready();f.Pending=new();var task=f.Vm.OkCommand.ExecuteAsync(null);var request=f.Requests.Last();var receipt=f.Receipt(request);var n=JsonNode.Parse(receipt.Payload.GetRawText())!;
  if(fault=="session")n["hmi_meta"]!["source_session"]="foreign";
  if(fault=="target")n["acknowledged"]![0]!["id"]="new-arrival";
  if(fault=="context"){f.Session.State.Disconnect();f.Session.State.BeginConnection();f.Sync();}
  f.Pending.SetResult(fault=="null"?null:IpcMessage.Create("HMI_SIM",JsonSerializer.SerializeToElement(n)));await task;Assert.False(f.Vm.WaitingReadback);Assert.False(f.Vm.SelectedOccurrence!.Acked);Assert.True(f.Vm.SelectedOccurrence.Active);Assert.Contains("UNKNOWN",f.Vm.Notice);Assert.Equal(2,f.Requests.Count);}
 [Theory][InlineData("duplicate")][InlineData("receipt-only")][InlineData("session")][InlineData("missing-flags")][InlineData("bad-event")]
 public async Task InvalidQueryCannotFabricateSource(string fault)
 {using var f=new F();f.Next=fault switch{"duplicate"=>f.Next with{Occurrences=[MessageLogTests.Alarm(),MessageLogTests.Alarm()]},"receipt-only"=>f.Next with{Api=0},"session"=>f.Next with{Metadata=f.Next.Metadata! with{SourceSession="foreign"}},"missing-flags"=>f.Next with{Occurrences=[MessageLogTests.Alarm() with{Acked=null}]},_=>f.Next with{Events=[MessageLogTests.Event() with{Session="foreign"}]}};await f.Vm.RefreshCommand.ExecuteAsync(null);Assert.Null(f.Vm.Snapshot);Assert.Empty(f.Vm.ActiveRows);Assert.Contains("UNKNOWN",f.Vm.Notice);}
 [Fact]public async Task DuplicateReadCannotRenewSource(){using var f=new F();await f.Ready();f.Now=2001;f.Sync();await f.Vm.RefreshCommand.ExecuteAsync(null);Assert.False(f.Vm.Fresh);Assert.False(f.Vm.OkCommand.CanExecute(null));Assert.Single(f.Vm.Alarms.Rows);}
 [Fact]public async Task HelpPinsOccurrenceAndBackRetainsSelection()
 {using var f=new F();await f.Ready();f.Vm.HelpCommand.Execute(null);f.Next=MessageLogTests.Sample(2) with{Occurrences=[MessageLogTests.Alarm(rev:2)]};await f.Vm.RefreshCommand.ExecuteAsync(null);Assert.Contains("rev1",f.Vm.HelpText);f.Vm.BackCommand.Execute(null);Assert.Equal("gas",f.Vm.SelectedOccurrence!.Id);Assert.Equal(2,f.Vm.SelectedOccurrence.Revision);Assert.Equal(2,f.Requests.Count);}
 [Fact]public async Task SourceClearDoesNotDeleteHistory(){using var f=new F();await f.Ready();f.Next=MessageLogTests.Sample(2) with{Occurrences=[MessageLogTests.Alarm(rev:2,active:false)]};await f.Vm.RefreshCommand.ExecuteAsync(null);Assert.Empty(f.Vm.ActiveRows);Assert.Single(f.Vm.Alarms.Rows);Assert.Equal(3,f.Vm.Log.Events.Count);}
 [Fact]public async Task ReconnectDoesNotReplayAckOrTreatCacheFresh(){using var f=new F();await f.Ready();await f.Vm.OkCommand.ExecuteAsync(null);f.Session.State.Disconnect();f.Vm.Refresh();Assert.False(f.Vm.RefreshCommand.CanExecute(null));f.Session.State.BeginConnection();f.Sync();f.Vm.Refresh();Assert.False(f.Vm.Fresh);Assert.False(f.Vm.OkCommand.CanExecute(null));Assert.Equal(2,f.Requests.Count);}
 [Fact]public void LogFilterTabSurvivesMessagesReturn(){using var f=new F();f.Vm.OpenPage(true);f.Vm.UserDefined=true;f.Vm.FilterCommand.Execute(null);f.Vm.OpenPage(false);f.Vm.OpenPage(true);Assert.True(f.Vm.ShowFilter);Assert.Empty(f.Requests);}
 [Fact]public async Task PreviewBlocksLocalNavigationAndPageReplacement(){using var f=new F();await f.Ready();f.Vm.OpenPage(true);f.Vm.ExportCommand.Execute(null);var preview=f.Vm.Preview;Assert.False(f.Vm.AllOkCommand.CanExecute(null));Assert.False(f.Vm.OkCommand.CanExecute(null));int navigation=0;f.Vm.NavigationRequested+=_=>navigation++;f.Vm.NavigateCommand.Execute("close");f.Vm.OpenPage(false);Assert.Equal(0,navigation);Assert.True(f.Vm.ShowPreview);Assert.Same(preview,f.Vm.Preview);f.Vm.ClosePreviewCommand.Execute(null);f.Vm.NavigateCommand.Execute("close");Assert.Equal(1,navigation);}
 [Fact]public async Task DuplicateAcknowledgedReceiptIsUnknown(){using var f=new F();await f.Ready();f.Pending=new();var task=f.Vm.OkCommand.ExecuteAsync(null);var receipt=JsonNode.Parse(f.Receipt(f.Requests.Last()).Payload.GetRawText())!;var targets=(JsonArray)receipt["acknowledged"]!;targets.Add(targets[0]!.DeepClone());f.Pending.SetResult(IpcMessage.Create("HMI_SIM",JsonSerializer.SerializeToElement(receipt)));await task;Assert.False(f.Vm.WaitingReadback);Assert.Contains("UNKNOWN",f.Vm.Notice);Assert.False(f.Vm.SelectedOccurrence!.Acked);}
 [Fact]public async Task FormattedExportKeepsCapturedRowsAndProvenanceWhenLiveFilterChanges()
 {using var f=new F();await f.Ready();f.Vm.OpenPage(true);f.Vm.ExportCommand.Execute(null);var text=f.Vm.PreviewText;Assert.StartsWith("S:98 ·",text);Assert.Contains("Warning",text);Assert.DoesNotContain("\"Events\"",text);var property=f.Vm.GetType().GetProperty("PreviewProvenance");Assert.NotNull(property);var provenance=property!.GetValue(f.Vm)!.ToString()!;Assert.Contains("S",provenance);Assert.Contains("read1",provenance);Assert.Contains("100",provenance);Assert.Contains("persisted:false",provenance);Assert.Contains("SIM host UTC",provenance);f.Vm.UserDefined=true;f.Vm.ProcessType=false;Assert.Empty(f.Vm.VisibleEvents);Assert.Equal(text,f.Vm.PreviewText);Assert.Equal(provenance,property.GetValue(f.Vm));Assert.Equal(3,f.Vm.Preview!.Events.Count);}
 [Fact]public async Task RailCountsUseActiveConditionsAndSourceFreshnessRatherThanHistory()
 {using var f=new F();f.Next=f.Next with{Occurrences=[MessageLogTests.Alarm(),MessageLogTests.Alarm("inactive",active:false)]};await f.Ready();var active=f.Vm.GetType().GetProperty("ActiveCountText");var log=f.Vm.GetType().GetProperty("LogCountText");Assert.NotNull(active);Assert.NotNull(log);Assert.Equal("1",active!.GetValue(f.Vm));Assert.Equal("3",log!.GetValue(f.Vm));f.Now=2001;f.Sync();f.Vm.Refresh();Assert.Equal("—",active.GetValue(f.Vm));Assert.Equal("—",log.GetValue(f.Vm));Assert.Equal(2,f.Vm.Alarms.Rows.Count);Assert.Equal(3,f.Vm.Log.Events.Count);}
 [Fact]public async Task OpenExportCannotBeReplacedByRepeatedExportCommand()
 {using var f=new F();await f.Ready();f.Vm.OpenPage(true);f.Vm.ExportCommand.Execute(null);var captured=f.Vm.Preview;f.Vm.UserDefined=true;f.Vm.ProcessType=false;Assert.False(f.Vm.ExportCommand.CanExecute(null));f.Vm.ExportCommand.Execute(null);Assert.Same(captured,f.Vm.Preview);}
 [Theory][InlineData("rewrite")][InlineData("erase-event")][InlineData("erase-occurrence")][InlineData("rollback")]
 public async Task NewReadCannotRewriteSameSessionHistory(string fault){using var f=new F();f.Next=f.Next with{Occurrences=[MessageLogTests.Alarm(rev:2)]};await f.Ready();var previous=f.Vm.Snapshot;f.Next=MessageLogTests.Sample(2) with{Occurrences=[MessageLogTests.Alarm(rev:2)]};f.Next=fault switch{"rewrite"=>f.Next with{Events=[MessageLogTests.Event(98) with{Text="rewritten"},MessageLogTests.Event(99),MessageLogTests.Event(101)]},"erase-event"=>f.Next with{Events=[]},"erase-occurrence"=>f.Next with{Occurrences=[]},_=>f.Next with{Occurrences=[MessageLogTests.Alarm(rev:1)]}};await f.Vm.RefreshCommand.ExecuteAsync(null);Assert.Same(previous,f.Vm.Snapshot);Assert.Equal(3,f.Vm.Log.Events.Count);Assert.Equal(2,f.Vm.Alarms.Rows[0].Revision);Assert.False(f.Vm.Fresh);}
}
