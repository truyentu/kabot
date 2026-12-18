using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Foundation;

public class TransactionTests
{
    private static JsonElement Value(int n) => JsonSerializer.SerializeToElement(n);
    private static HmiTransactionKey Key(string domain = "override", string id = "request1") => new(domain,id,"A",1,1,10);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AckAndNewerMatchingReadbackAreBothRequiredInEitherOrder(bool feedbackFirst)
    {
        var tx = new HmiTransactionCoordinator(); var key = Key(); tx.Begin(key, Value(30));
        if (feedbackFirst) Assert.True(tx.Observe(key.Domain, SourceQualityTests.Meta(11), Value(30)));
        Assert.NotEqual(HmiTransactionState.Confirmed, tx.Get(key.Domain)?.State);
        Assert.True(tx.Acknowledge(key, true));
        if (!feedbackFirst)
        {
            Assert.Equal(HmiTransactionState.AwaitingReadback, tx.Get(key.Domain)?.State);
            Assert.True(tx.Observe(key.Domain, SourceQualityTests.Meta(11), Value(30)));
        }
        Assert.Equal(HmiTransactionState.Confirmed, tx.Get(key.Domain)?.State);
    }

    [Fact]
    public void OldForeignOrMismatchedReadbackCannotConfirm()
    {
        var tx = new HmiTransactionCoordinator(); var key = Key(); tx.Begin(key, Value(30)); tx.Acknowledge(key,true);
        Assert.False(tx.Observe(key.Domain, SourceQualityTests.Meta(10), Value(30)));
        Assert.False(tx.Observe(key.Domain, SourceQualityTests.Meta(11,"B"), Value(30)));
        Assert.False(tx.Observe(key.Domain, SourceQualityTests.Meta(11), Value(50)));
        Assert.Equal(HmiTransactionState.AwaitingReadback, tx.Get(key.Domain)?.State);
        Assert.False(tx.Acknowledge(key with { RequestId = "foreign" },true));
    }

    [Fact]
    public void ContextTimeoutAndRejectionCannotBeOverturnedByLateReplies()
    {
        long now=0; var tx = new HmiTransactionCoordinator(() => now); var key=Key();
        tx.Begin(key,Value(30)); tx.InvalidateContext();
        Assert.Equal(HmiTransactionState.Unknown, tx.Get(key.Domain)?.State);
        Assert.False(tx.Acknowledge(key,true));
        Assert.False(tx.Observe(key.Domain,SourceQualityTests.Meta(11),Value(30)));
        var retry = key with { RequestId="retry" }; tx.Begin(retry,Value(30)); now=5001; tx.Expire();
        Assert.Equal(HmiTransactionState.Unknown, tx.Get(key.Domain)?.State);
        var rejected = key with { RequestId="reject" }; tx.Begin(rejected,Value(30)); tx.Acknowledge(rejected,false);
        Assert.Equal(HmiTransactionState.Rejected, tx.Get(key.Domain)?.State);
        Assert.False(tx.Observe(key.Domain,SourceQualityTests.Meta(11),Value(30)));
    }

    [Fact]
    public void OnePendingPerDomainAndDomainsRemainIndependent()
    {
        var tx=new HmiTransactionCoordinator(); tx.Begin(Key(),Value(30));
        Assert.Throws<InvalidOperationException>(()=>tx.Begin(Key(id:"other"),Value(50)));
        tx.Begin(Key("jog","jog-request"),Value(10));
        Assert.Equal("request1",tx.Get("override")!.Key.RequestId);
        Assert.Equal("jog-request",tx.Get("jog")!.Key.RequestId);
    }
}
