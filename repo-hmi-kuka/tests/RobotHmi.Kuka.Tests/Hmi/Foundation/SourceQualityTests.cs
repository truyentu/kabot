using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Foundation;

public class SourceQualityTests
{
    private long _now;
    private ControllerStateStore Create() => new(() => _now);
    internal static HmiMetadata Meta(long seq = 1, string session = "A") => new()
    { Schema = 1, SourceSession = session, SourceSequence = seq, ContextRevision = 1, CapabilityRevision = 1, Quality = "VALID" };
    private static JsonElement Data(int value) => JsonSerializer.SerializeToElement(new { value });

    [Fact]
    public void MissingMetadataAndConnectionDoNotCreateKnownDefaults()
    {
        var store = Create();
        Assert.False(store.Accept("status", Meta(), Data(1), true));
        store.BeginConnection();
        Assert.False(store.Accept("status", null, Data(1), true));
        Assert.False(store.Accept("status", new(), Data(1), true));
        Assert.Null(store.Snapshot("status"));
        Assert.Equal(HmiSourceQuality.Unknown, store.Quality("status"));
    }

    [Fact]
    public void ExplicitSyncAndNewerMatchingSourceEstablishState()
    {
        var store = Create(); store.BeginConnection();
        Assert.False(store.Accept("status", Meta(), Data(1)));
        Assert.True(store.Accept("status", Meta(), Data(1), true));
        Assert.False(store.Accept("status", Meta(), Data(2)));
        Assert.True(store.Accept("status", Meta(2), Data(2)));
        Assert.Equal(2, store.Snapshot("status")!.Value.GetProperty("value").GetInt32());
        Assert.Equal(HmiSourceQuality.Valid, store.Quality("status"));
    }

    [Fact]
    public void ExpiryKeepsCachedValueAndSourcesAreIndependent()
    {
        var store = Create(); store.BeginConnection(); store.Accept("status", Meta(), Data(7), true);
        _now = 500;
        Assert.Equal(HmiSourceQuality.Valid, store.Quality("status"));
        _now = 501;
        Assert.Equal(HmiSourceQuality.Stale, store.Quality("status"));
        Assert.Equal(7, store.Snapshot("status")!.Value.GetProperty("value").GetInt32());
        Assert.Equal(HmiSourceQuality.Unknown, store.Quality("io"));
    }

    [Fact]
    public void ReconnectRequiresExplicitSessionSyncAndRejectsOldPackets()
    {
        var store = Create(); store.BeginConnection(); store.Accept("status", Meta(42), Data(7), true);
        store.Disconnect();
        Assert.Equal(HmiSourceQuality.Offline, store.Quality("status"));
        store.BeginConnection();
        Assert.Equal(HmiSourceQuality.Unknown, store.Quality("status"));
        Assert.False(store.Accept("status", Meta(43), Data(9)));
        Assert.True(store.Accept("status", Meta(1,"B"), Data(8), true));
        Assert.False(store.Accept("status", Meta(44), Data(9)));
        Assert.Equal(8, store.Snapshot("status")!.Value.GetProperty("value").GetInt32());
    }

    [Fact]
    public void ReconnectToSameCoreDoesNotReviveOtherCachedDomains()
    {
        var store = Create(); store.BeginConnection();
        store.Accept("status", Meta(), Data(1), true);
        store.Accept("io", Meta(), Data(7));
        store.Disconnect(); store.BeginConnection();
        store.Accept("status", Meta(2), Data(2), true);
        Assert.Equal(HmiSourceQuality.Unknown, store.Quality("io"));
        Assert.Equal(7, store.Snapshot("io")!.Value.GetProperty("value").GetInt32());
        Assert.True(store.Accept("io", Meta(2), Data(8)));
        Assert.Equal(HmiSourceQuality.Valid, store.Quality("io"));
    }
}
