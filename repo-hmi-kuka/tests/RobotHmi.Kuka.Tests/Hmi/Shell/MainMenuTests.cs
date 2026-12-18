using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Shell;

public class MainMenuTests
{
    [Theory]
    [InlineData("file","Backup Manager","UI08-BACKUP-R12")]
    [InlineData("file","Restore from…","UI08-RESTORE-R12")]
    [InlineData("diagnosis","Logbook","UI08-LOG-R11")]
    [InlineData("diagnosis","Caller stack","UI08-CALLER-STACK-R11")]
    [InlineData("diagnosis","Interrupts","UI08-INTERRUPTS-R11")]
    public void R11R12OwnersHaveDirectMenuEntries(string parent,string label,string target)
    {
        var router=new HmiRouter(new(),[target]);var menu=new MainMenuModel(router);menu.Open();
        Assert.True(menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(i=>i.Child==parent)));
        Assert.True(menu.Choose(parent,Assert.Single(MainMenuModel.Tree[parent].Items,i=>i.Label==label)));
        Assert.Equal(target,router.Current!.ScreenId);
    }
    [Fact] public void MaintenanceIsUnderStartupService()
    {
        var router=new HmiRouter(new(),["UI08-MAINTENANCE-R12"]);var menu=new MainMenuModel(router);menu.Open();
        foreach(var (parent,child) in new[]{("root","startup"),("startup","service")})
            Assert.True(menu.Choose(parent,Assert.Single(MainMenuModel.Tree[parent].Items,i=>i.Child==child)));
        Assert.True(menu.Choose("service",Assert.Single(MainMenuModel.Tree["service"].Items,i=>i.Route=="UI08-MAINTENANCE-R12")));
        Assert.Equal("UI08-MAINTENANCE-R12",router.Current!.ScreenId);
    }
    [Fact]
    public void TapBackHomeAndReopenRetainOnlyLocalHierarchy()
    {
        var router=new HmiRouter(new(),["UI02-POSITION-R04"]);
        var menu=new MainMenuModel(router); menu.Open();
        menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(x=>x.Child=="configuration"));
        menu.Choose("configuration",MainMenuModel.Tree["configuration"].Items[0]);
        Assert.Equal(new[]{"configuration","config-io"},menu.Path);
        menu.Close(); menu.Open(); Assert.Equal(3,menu.Columns.Count);
        Assert.True(menu.Back()); Assert.Single(menu.Path);
        menu.Home(); Assert.Empty(menu.Path); Assert.Null(router.Current);
    }

    [Fact]
    public void UnimplementedLeafHasNoAliasAndActualPositionRoutesExactly()
    {
        var router=new HmiRouter(new(),["UI02-POSITION-R04"]);
        var menu=new MainMenuModel(router); menu.Open();
        menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(x=>x.Child=="display"));
        Assert.False(menu.Choose("display",new("Variable")));
        Assert.True(menu.Choose("display",MainMenuModel.Tree["display"].Items[0]));
        Assert.Equal("UI02-POSITION-R04",router.Current!.ScreenId);
        Assert.False(menu.IsOpen); Assert.Single(menu.Recent);
    }
    [Fact]
    public void DiagnosisHasSevenItemsAndHelpHasInfoEnabled()
    {
        var allRoutes=new[]{"UI08-DIAGNOSTICS-R11","UI08-MESSAGES-R11","UI08-LOG-R11",
            "UI08-CALLER-STACK-R11","UI08-INTERRUPTS-R11","UI09-HELP-INFO-R01"};
        var router=new HmiRouter(new(),allRoutes);var menu=new MainMenuModel(router);menu.Open();
        var diagItems=MainMenuModel.Tree["diagnosis"].Items;
        Assert.Equal(7,diagItems.Count);
        Assert.Equal("Diagnostics",diagItems[0].Label);Assert.Equal("UI08-DIAGNOSTICS-R11",diagItems[0].Route);
        Assert.Equal("Messages",diagItems[1].Label);Assert.Equal("UI08-MESSAGES-R11",diagItems[1].Route);
        Assert.Equal("Logbook",diagItems[2].Label);Assert.Equal("UI08-LOG-R11",diagItems[2].Route);
        Assert.Equal("Logbook config",diagItems[3].Label);Assert.Equal("UI08-LOG-R11/config",diagItems[3].Route);
        Assert.Equal("Caller stack",diagItems[4].Label);Assert.Equal("UI08-CALLER-STACK-R11",diagItems[4].Route);
        Assert.Equal("Interrupts",diagItems[5].Label);Assert.Equal("UI08-INTERRUPTS-R11",diagItems[5].Route);
        Assert.Equal("Support bundle",diagItems[6].Label);Assert.Equal("UI09-HELP-INFO-R01/bundle",diagItems[6].Route);
        // Help has Info (enabled) + Help detail (disabled)
        var helpItems=MainMenuModel.Tree["help"].Items;
        Assert.Equal(2,helpItems.Count);
        Assert.Equal("Info",helpItems[0].Label);Assert.Equal("UI09-HELP-INFO-R01",helpItems[0].Route);
        Assert.True(menu.IsEnabled(helpItems[0]));
        Assert.Equal("Help detail",helpItems[1].Label);Assert.Null(helpItems[1].Route);
        Assert.False(menu.IsEnabled(helpItems[1]));
    }
    [Fact]
    public void RecentPreservesConfigAndBundleSubRoutes()
    {
        var allRoutes=new[]{"UI08-LOG-R11","UI09-HELP-INFO-R01","UI08-DIAGNOSTICS-R11"};
        var router=new HmiRouter(new(),allRoutes);
        Assert.True(router.Navigate(new("UI08-LOG-R11/config")));
        Assert.Equal("config",router.Current!.SelectionId);
        Assert.Equal("UI08-LOG-R11/config",router.Recent[0]);
        Assert.True(router.Navigate(new("UI09-HELP-INFO-R01/bundle")));
        Assert.Equal("bundle",router.Current!.SelectionId);
        Assert.Equal("UI09-HELP-INFO-R01/bundle",router.Recent[0]);
    }
    [Fact]
    public void CalibrationNumericPinsCatalogKindAndRecentReopensIdentity()
    {
        var router=new HmiRouter(new(),["UI05-FRAME-CATALOG-R08","UI05-FRAME-NUMERIC-R08"]);var menu=new MainMenuModel(router);menu.Open();
        foreach(var (from,child) in new[]{("root","startup"),("startup","calibrate"),("calibrate","calibrate-base")})
            Assert.True(menu.Choose(from,MainMenuModel.Tree[from].Items.Single(i=>i.Child==child)));
        Assert.True(menu.Choose("calibrate-base",MainMenuModel.Tree["calibrate-base"].Items.Single(i=>i.Label=="Numeric input")));
        Assert.Equal("base",router.Current!.SelectionId);Assert.Equal("UI05-FRAME-NUMERIC-R08/base",router.Recent[0]);
        Assert.True(router.Navigate(new(router.Recent[0])));Assert.Equal("base",router.Current.SelectionId);
        Assert.False(menu.IsEnabled(MainMenuModel.Tree["calibrate-base"].Items.Single(i=>i.Label=="Indirect")));
    }
    [Fact]
    public void SubmitInterpreterSubmenuHasFourItemsAndPreservesRecentSubRoutes()
    {
        var router=new HmiRouter(new(),["UI07-SUBMIT-CONFIG-R10","UI03-NAVIGATOR-R05"]);
        var menu=new MainMenuModel(router);menu.Open();
        Assert.True(menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(i=>i.Child=="configuration")));
        Assert.True(menu.Choose("configuration",MainMenuModel.Tree["configuration"].Items.Single(i=>i.Child=="submit-interpreter")));
        var sub=MainMenuModel.Tree["submit-interpreter"].Items;
        Assert.Equal(4,sub.Count);
        Assert.True(menu.Choose("submit-interpreter",sub[1]));
        Assert.Equal("UI07-SUBMIT-CONFIG-R10",router.Current!.ScreenId);
        Assert.Equal("folds",router.Current.SelectionId);
        Assert.Equal("UI07-SUBMIT-CONFIG-R10/folds",router.Recent[0]);
        Assert.True(router.Navigate(new("UI07-SUBMIT-CONFIG-R10/conflicts")));
        Assert.Equal("UI07-SUBMIT-CONFIG-R10/conflicts",router.Recent[0]);
        Assert.True(router.Navigate(new("UI03-NAVIGATOR-R05/system")));
        Assert.Equal("system",router.Current.SelectionId);
        Assert.Equal("UI03-NAVIGATOR-R05/system",router.Recent[0]);
    }

    [Fact]
    public void AutomaticExternalB04MenuUnlocksConfigAndMonitorWithoutTouchingDigitalIo()
    {
        var router=new HmiRouter(new(),["UI08-IO-R11","E06-AUTEXT-CONFIG-R01","E06-AUTEXT-MONITOR-R01"]);
        var menu=new MainMenuModel(router);menu.Open();

        Assert.True(menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(i=>i.Child=="configuration")));
        Assert.True(menu.Choose("configuration",MainMenuModel.Tree["configuration"].Items.Single(i=>i.Child=="config-io")));
        var cfgIo=MainMenuModel.Tree["config-io"].Items;
        Assert.False(menu.IsEnabled(cfgIo.Single(i=>i.Label=="I/O configuration")));
        Assert.False(menu.IsEnabled(cfgIo.Single(i=>i.Label=="I/O drivers")));
        var cfgAutExt=cfgIo.Single(i=>i.Label=="Automatic External");
        Assert.True(menu.Choose("config-io",cfgAutExt));
        Assert.Equal("E06-AUTEXT-CONFIG-R01",router.Current!.ScreenId);

        menu.Open(); menu.Home();
        Assert.True(menu.Choose("root",MainMenuModel.Tree["root"].Items.Single(i=>i.Child=="display")));
        Assert.True(menu.Choose("display",MainMenuModel.Tree["display"].Items.Single(i=>i.Child=="display-io")));
        var dispIo=MainMenuModel.Tree["display-io"].Items;
        Assert.Equal("UI08-IO-R11",dispIo.Single(i=>i.Label=="Digital I/O").Route);
        Assert.False(menu.IsEnabled(dispIo.Single(i=>i.Label=="Analog I/O")));
        var monAutExt=dispIo.Single(i=>i.Label=="Automatic External");
        Assert.True(menu.Choose("display-io",monAutExt));
        Assert.Equal("E06-AUTEXT-MONITOR-R01",router.Current!.ScreenId);
    }
}
