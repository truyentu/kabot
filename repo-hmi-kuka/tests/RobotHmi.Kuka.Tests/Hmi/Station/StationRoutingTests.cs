using RobotController.UI.Hmi.Shell;
namespace RobotController.Tests.Hmi.Station;
public class StationRoutingTests
{
    [Theory]
    [InlineData("UI06-STATION-R09")][InlineData("UI06-COUPLING-R09")]
    [InlineData("UI06-ROOT-R09")][InlineData("UI06-OFFSET-R09")]
    [InlineData("UI06-EXT-JOG-R09")][InlineData("UI06-CONTEXT-R09")]
    public void ApprovedStationRoutesHaveOwner(string id)=>Assert.Contains(id,HmiShellViewModel.ImplementedScreens);
    [Fact] public void ExternalAxesHasStationAndCouplingChildren()
    {
        Assert.True(MainMenuModel.Tree.ContainsKey("external-axes"));
        Assert.Contains(MainMenuModel.Tree["external-axes"].Items,i=>i.Route=="UI06-STATION-R09");
        Assert.Contains(MainMenuModel.Tree["external-axes"].Items,i=>i.Route=="UI06-COUPLING-R09");
    }
}
