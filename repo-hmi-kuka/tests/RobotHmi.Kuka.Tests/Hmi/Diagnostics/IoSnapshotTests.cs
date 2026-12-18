using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Diagnostics;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Diagnostics;

public class IoSnapshotTests
{
    internal static HmiMetadata Meta(long sequence=1,string session="A",long context=1)=>new()
    {Schema=1,SourceSession=session,SourceSequence=sequence,ContextRevision=context,CapabilityRevision=1,Quality="VALID"};
    internal static HmiIoSnapshot Sample(long sequence=1,string session="A",int outputs=0)=>new()
    {
        Success=true,Api=1,SimulationOnly=true,Driver="FirmwareSimulator",MapValid=true,MapRevision="SIM-map-r1",
        Sequence=sequence,Inputs=0,Outputs=outputs,PhysicalState="UNKNOWN",WritePermitted=true,ProgramState="IDLE",ProcessState="IDLE",
        InputChannels=Enumerable.Range(0,16).Select(i=>new HmiIoChannel{Index=i,Name="DI"+i,Owner=i<4?"SYS":"INPUT"}).ToArray(),
        OutputChannels=Enumerable.Range(0,16).Select(i=>new HmiIoChannel{Index=i,Name="DO"+i,Owner=i<3?"SYS":i<13?"PROCESS":"SPARE"}).ToArray(),
        Metadata=Meta(sequence,session)
    };
    private static ControllerStateStore Connected(Func<long>? clock=null)
    {var s=new ControllerStateStore(clock);s.BeginConnection();s.Accept("status",Meta(),JsonSerializer.SerializeToElement(new {live=true}),true);return s;}

    [Fact] public void NoSnapshotIsUnknownAndNeverFalse()
    {var io=new IoSnapshotAdapter(Connected());Assert.Null(io.Cached);Assert.Null(io.Bit(true,13));Assert.Equal(HmiSourceQuality.Unknown,io.Quality);}
    [Fact] public void ActualFreshSnapshotProvidesBitsAndMetadata()
    {var io=new IoSnapshotAdapter(Connected());Assert.True(io.Accept(Sample(outputs:8192)));Assert.True(io.Bit(true,13));Assert.False(io.Bit(false,13));Assert.Equal("SIM-map-r1",io.Cached!.MapRevision);}
    [Fact] public void DuplicateOldAndForeignFramesDoNotOverwrite()
    {var io=new IoSnapshotAdapter(Connected());Assert.True(io.Accept(Sample(3,outputs:8192)));Assert.False(io.Accept(Sample(3)));Assert.False(io.Accept(Sample(2)));Assert.False(io.Accept(Sample(4,"B")));Assert.True(io.Bit(true,13));}
    [Fact] public void IoSequenceAlsoMustAdvanceWhenEnvelopeAdvances()
    {var io=new IoSnapshotAdapter(Connected());Assert.True(io.Accept(Sample(3)));Assert.False(io.Accept(Sample(3) with {Metadata=Meta(4)}));}
    [Fact] public void StalePreservesCacheButHasNoLiveBoolean()
    {long now=0;var s=Connected(()=>now);var io=new IoSnapshotAdapter(s);Assert.True(io.Accept(Sample(outputs:8192)));now=2001;Assert.Equal(HmiSourceQuality.Stale,io.Quality);Assert.Null(io.Bit(true,13));Assert.Equal(8192,io.Cached!.Outputs);}
    [Fact] public void StatusHeartbeatCannotFreshenIo()
    {long now=0;var s=Connected(()=>now);var io=new IoSnapshotAdapter(s);Assert.True(io.Accept(Sample()));now=2100;s.Accept("status",Meta(2),JsonSerializer.SerializeToElement(new {live=true}));Assert.Equal(HmiSourceQuality.Valid,s.Quality("status"));Assert.Equal(HmiSourceQuality.Stale,io.Quality);}
    [Fact] public void NewSessionCanRestartSequenceOnlyAfterExplicitStatusSync()
    {var s=Connected();var io=new IoSnapshotAdapter(s);Assert.True(io.Accept(Sample(99)));s.Disconnect();Assert.Null(io.Bit(true,13));s.BeginConnection();Assert.False(io.Accept(Sample(1,"B")));s.Accept("status",Meta(1,"B"),JsonSerializer.SerializeToElement(new {live=true}),true);Assert.Equal(HmiSourceQuality.Unknown,io.Quality);Assert.False(io.Accept(Sample(100)));Assert.True(io.Accept(Sample(1,"B",8192)));Assert.True(io.Bit(true,13));}
    [Theory][InlineData(-1)][InlineData(65536)] public void OutOfRangeBitsetsRejected(int bits)
    {var io=new IoSnapshotAdapter(Connected());Assert.True(io.Accept(Sample()));Assert.False(io.Accept(Sample(2) with {Outputs=bits}));Assert.False(io.Accept(Sample(2) with {Inputs=bits}));Assert.Equal(0,io.Cached!.Outputs);}
    [Theory][InlineData("driver")][InlineData("map")][InlineData("channels")][InlineData("owner")][InlineData("metadata")][InlineData("physical")][InlineData("missing-bits")]
    public void MalformedOrUnsupportedSnapshotFailsClosed(string kind)
    {
        var io=new IoSnapshotAdapter(Connected());Assert.True(io.Accept(Sample()));var bad=Sample(2);
        bad=kind switch {"driver"=>bad with {Driver="STM32"},"map"=>bad with {MapValid=false},
            "channels"=>bad with {OutputChannels=[]},"owner"=>bad with {OutputChannels=bad.OutputChannels.Select(c=>c.Index==13?c with {Owner="PROCESS"}:c).ToArray()},
            "metadata"=>bad with {Metadata=null},"physical"=>bad with {PhysicalState="SAFE"},_=>bad with {Outputs=null}};
        Assert.False(io.Accept(bad));Assert.Equal(HmiSourceQuality.Unknown,io.Quality);Assert.Equal(0,io.Cached!.Outputs);
    }
}
