using RobotController.UI.Hmi.Diagnostics;
using RobotController.Common.Messages;
namespace RobotController.Tests.Hmi.Diagnostics;
public class MessageLogTests
{
 public static AlarmOccurrence Alarm(string id="gas",long rev=1,bool ackable=true,bool acked=false,bool active=true)=>new(id,rev,"SIM-W201","Warning","Process","SIM source",active,ackable,acked);
 public static MonitorEvent Event(long seq=99,string type="Process",string severity="Warning")=>new("S:"+seq,seq,"S",1000,"SIM host UTC","RAISE",type,severity,"SIM source");
 public static MessageLogSnapshot Sample(long read=1)=>new(){Success=true,Api=1,SimulationOnly=true,ReadId=read,Occurrences=[Alarm()],Events=[Event(98),Event(99),Event(101)],Coverage="PARTIAL",Missing=[100],Persisted=false,Fixture=true,TimeBasis="SIM host UTC",Metadata=new(){Schema=1,SourceSession="S",SourceSequence=read,ContextRevision=1,CapabilityRevision=1,Quality="VALID",SampleMonotonicMs=read}};
 [Fact]public void NonAckableInactiveAndAckedExcluded(){var s=new AlarmOccurrenceStore();s.Replace([Alarm(),Alarm("drive",ackable:false),Alarm("old",active:false),Alarm("acked",acked:true)]);Assert.Equal("gas",Assert.Single(s.Eligible()).Id);}
 [Fact]public void ReceiptNeverChangesActiveOrAckedUntilSource(){var s=new AlarmOccurrenceStore();s.Replace([Alarm()]);s.Receipt([("gas",1)]);Assert.True(s.Rows[0].Active);Assert.False(s.Rows[0].Acked);s.Replace([Alarm(acked:true)]);Assert.True(s.Rows[0].Active);Assert.True(s.Rows[0].Acked);}
 [Fact]public void RevisedOccurrenceNotConsumedByOlderReceipt(){var s=new AlarmOccurrenceStore();s.Replace([Alarm(rev:2)]);s.Receipt([("gas",1)]);Assert.Equal(2,s.Rows[0].Revision);Assert.False(s.Rows[0].Acked);}
 [Fact]public void TypeClassIntersectionAndEmptyFilterPreserveSource(){var s=new EventLogStore{UserDefined=true};s.Replace([Event(),Event(101,"System","Error")]);s.Types.Remove("System");s.Classes.Remove("Warning");Assert.Empty(s.Visible);Assert.Equal(2,s.Events.Count);s.UserDefined=false;Assert.Equal(2,s.Visible.Count);Assert.DoesNotContain("System",s.Types);}
 [Fact]public void StableSelectionHiddenDoesNotRetarget(){var s=new EventLogStore{UserDefined=true};s.Replace([Event(),Event(101,"System","Error")]);Assert.Equal("S:99",s.VisibleSelection("S:99")!.Id);s.Types.Clear();Assert.Null(s.VisibleSelection("S:99"));Assert.Equal(2,s.Events.Count);}
 [Fact]public void ExportFrozenWithCoverageAndProvenance(){var s=new EventLogStore();s.Replace([Event()]);var p=s.Export(Sample());s.Replace([Event(),Event(102)]);Assert.Single(p.Events);Assert.Equal("S",p.Session);Assert.Equal(1,p.ReadId);Assert.Equal("PARTIAL",p.Coverage);Assert.Equal(100,Assert.Single(p.Missing));Assert.False(p.Persisted);}
 [Fact]public void EmptyFilteredExportIsExplicit(){var s=new EventLogStore{UserDefined=true};s.Replace([Event()]);s.Types.Clear();var p=s.Export(Sample());Assert.Empty(p.Events);Assert.Contains("types=",p.Filter);Assert.Single(s.Events);}
}
