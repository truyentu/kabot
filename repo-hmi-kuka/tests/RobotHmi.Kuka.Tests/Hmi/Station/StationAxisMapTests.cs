using RobotController.UI.Hmi.Station;
namespace RobotController.Tests.Hmi.Station;
public class StationAxisMapTests
{
    private static StationUnit Unit(string id,params StationAxis[] axes)=>new(id,id,"fixture",false,true,axes);
    private static StationAxis Axis(int slot,string type="rotary",string unit="deg")=>new(slot,"E"+(slot-5),type,unit,-135,135);
    [Fact] public void D500AndTurntableNameSlot6Conflict()
    {Assert.Contains("slot6",StationAxisMap.Validate([Unit("d500",Axis(6),Axis(7)),Unit("turntable",Axis(6))],["d500","turntable"]));}
    [Fact] public void TwoRotaryAxesAreAcceptedWithoutRenumbering()
    {Assert.Equal("",StationAxisMap.Validate([Unit("d500",Axis(6),Axis(7))],["d500"]));}
    [Fact] public void RailHasExplicitLinearMmUnits()
    {Assert.Equal("",StationAxisMap.Validate([Unit("rail",Axis(6,"linear","mm"))],["rail"]));}
    [Theory][InlineData(8,"rotary","deg")][InlineData(6,"linear","deg")][InlineData(6,"unknown","mm")]
    public void UnsupportedSlotOrUnitIsRejected(int slot,string type,string unit)
    {Assert.NotEmpty(StationAxisMap.Validate([Unit("u",Axis(slot,type,unit))],["u"]));}
    [Fact] public void DuplicateAndUnknownIdsAreRejected()
    {Assert.NotEmpty(StationAxisMap.Validate([Unit("u",Axis(6))],["u","u"]));Assert.NotEmpty(StationAxisMap.Validate([], ["invented"]));}
}
