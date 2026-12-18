using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Foundation;

public class CapabilityTests
{
    private readonly HmiCapabilityPolicy _policy = new();
    private static StatusPayload Sim() => new()
    {
        HmiMeta=SourceQualityTests.Meta(), DriverName="FirmwareSimulator",
        HmiCapabilities=new() { ["sim"]=true, ["status_read"]=true, ["jog"]=true }
    };

    [Fact]
    public void FreshConfirmedSimulatorMayUseOnlyAdvertisedCapabilities()
    {
        Assert.True(_policy.Allows(Sim(),HmiSourceQuality.Valid,"jog"));
        Assert.False(_policy.Allows(Sim(),HmiSourceQuality.Valid,"weld"));
    }

    [Theory]
    [InlineData(HmiSourceQuality.Unknown)] [InlineData(HmiSourceQuality.Stale)]
    [InlineData(HmiSourceQuality.Offline)] [InlineData(HmiSourceQuality.Unsupported)]
    public void CachedOrMissingStateCannotAuthorizeWrites(HmiSourceQuality quality)
        => Assert.False(_policy.Allows(Sim(),quality,"jog"));

    [Fact]
    public void DriverAndMetadataAreRequiredEvenWhenFlagsClaimSupport()
    {
        var status=Sim(); status.DriverName="STM32";
        Assert.False(_policy.Allows(status,HmiSourceQuality.Valid,"jog"));
        status=Sim(); status.HmiMeta=null;
        Assert.False(_policy.Allows(status,HmiSourceQuality.Valid,"jog"));
        status=Sim(); status.HmiCapabilities!["sim"]=false;
        Assert.False(_policy.Allows(status,HmiSourceQuality.Valid,"jog"));
        Assert.False(_policy.Allows(null,HmiSourceQuality.Valid,"jog"));
    }
}
