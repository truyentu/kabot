using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Foundation;

public class RouteCatalogTests
{
    [Fact]
    public void ActiveBaselinesArePinnedAndLegacyAliasHasOneOwner()
    {
        var catalog=new HmiRouteCatalog();
        Assert.Equal(66,catalog.Routes.Count);
        var workspace=catalog.Resolve("E05A-WORKSPACE-R01");
        Assert.NotNull(workspace);
        Assert.Equal("E05A-DESIGN-APPROVED",workspace.BaselineId);
        Assert.NotEqual("UI06-STATION-R09",workspace.ScreenId);
        Assert.Contains(workspace.ScreenId,HmiShellViewModel.ImplementedScreens);
        var monitoring=catalog.Resolve("E05B-MONITORING-R01");
        Assert.NotNull(monitoring);
        Assert.Equal("E05B-DESIGN-APPROVED",monitoring.BaselineId);
        Assert.Equal("d7f205f0a9c9917820af6feeb2178bdc69f5c65594210c1ba9bcc1cb28e70434",monitoring.ManifestSha256);
        Assert.Contains(monitoring.ScreenId,HmiShellViewModel.ImplementedScreens);
        var commissioning=catalog.Resolve("E05C-COMMISSIONING-R01");
        Assert.NotNull(commissioning);
        Assert.Equal("E05C-DESIGN-APPROVED",commissioning.BaselineId);
        Assert.Equal("e8680faeb0987af57ec1609643739b79f37c78ad2dfc58e06e275902cbacb107",commissioning.ManifestSha256);
        Assert.Contains(commissioning.ScreenId,HmiShellViewModel.ImplementedScreens);
        var calExt=catalog.Resolve("E05D1-CALIBRATION-R01");
        Assert.NotNull(calExt);
        Assert.Equal("E05D1-DESIGN-APPROVED",calExt.BaselineId);
        Assert.Equal("0d9e8d2a4e59d55c0614568c000fed37eb9893b3d2216f9b73069b94f38e3e9b",calExt.ManifestSha256);
        Assert.Contains(calExt.ScreenId,HmiShellViewModel.ImplementedScreens);
        var loadExt=catalog.Resolve("E05D2-LOAD-R01");
        Assert.NotNull(loadExt);
        Assert.Equal("E05D2-DESIGN-APPROVED",loadExt.BaselineId);
        Assert.Equal("76efe8f2aacf13306be399a658ce221b6d87e10802ac6189be27f75806165fbd",loadExt.ManifestSha256);
        Assert.Contains(loadExt.ScreenId,HmiShellViewModel.ImplementedScreens);
        var sysExt=catalog.Resolve("E05E-SYSTEM-R01");
        Assert.NotNull(sysExt);
        Assert.Equal("E05E-DESIGN-APPROVED",sysExt.BaselineId);
        Assert.Equal("eb60ce800cbb967551a63fe3e3514f295daef07965f2188f38dd44504ed87f92",sysExt.ManifestSha256);
        Assert.Contains(sysExt.ScreenId,HmiShellViewModel.ImplementedScreens);
        var extCalib=catalog.Resolve("E05D3-EXTCALIB-R01");
        Assert.NotNull(extCalib);
        Assert.Equal("E05D3-DESIGN-APPROVED",extCalib.BaselineId);
        Assert.Equal("d1f73709aff1e4b79c4af53427c1e561b94c63421fd468fc5dd0eeaf082255d4",extCalib.ManifestSha256);
        Assert.Contains(extCalib.ScreenId,HmiShellViewModel.ImplementedScreens);
        var bwd=catalog.Resolve("E05F-BACKWARD-R01");
        Assert.NotNull(bwd);
        Assert.Equal("B01",bwd.BaselineId);
        Assert.Equal(64,bwd.ManifestSha256.Length);
        Assert.Contains(bwd.ScreenId,HmiShellViewModel.ImplementedScreens);
        var abcWorld=catalog.Resolve("UI05-ABC-WORLD-R08");
        Assert.NotNull(abcWorld);
        Assert.Equal("B01",abcWorld.BaselineId);
        Assert.Contains(abcWorld.ScreenId,HmiShellViewModel.ImplementedScreens);
        foreach (var weldingId in new[] { "UI07-INLINE-R10", "UI07-RECIPE-R10", "UI07-CONTEXT-R10", "UI07-PROCESS-R10" })
        {
            var route = catalog.Resolve(weldingId);
            Assert.NotNull(route);
            Assert.Equal("B02", route!.BaselineId);
            Assert.Contains(weldingId, HmiShellViewModel.ImplementedScreens);
        }
        // B04/B02/B01 baselines including Stage B Final Wave (B3 AutExt + B5 Backward #BSTEP)
        Assert.Equal("B04",catalog.Resolve("UI01-MENU-R04")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI04-RUNMODE-R07")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI04-BLOCK-MONITOR-R07")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI04-EXECUTION-FLOW-R07")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI01-STATUS-POPOVERS-R13")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI03-NAVIGATOR-R05")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI03-NEW-R05")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI03-EDITOR-OPEN-R06")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI08-LOG-R11")!.BaselineId);
        Assert.Equal("B02",catalog.Resolve("UI08-DIAGNOSTICS-R11")!.BaselineId);
        Assert.Contains("UI08-LOG-R11",HmiShellViewModel.ImplementedScreens);
        Assert.Contains("UI08-DIAGNOSTICS-R11",HmiShellViewModel.ImplementedScreens);
        // New B01 routes including B3 AutExt Config & Monitor
        foreach (var newRoute in new[]{
            "UI08-CALLER-STACK-R11","UI08-INTERRUPTS-R11","UI09-HELP-INFO-R01",
            "UI07-SUBMIT-CONFIG-R10","E06-AUTEXT-CONFIG-R01","E06-AUTEXT-MONITOR-R01"})
        {
            var r=catalog.Resolve(newRoute);
            Assert.NotNull(r);
            Assert.Equal("B01",r!.BaselineId);
            Assert.Contains(r.ScreenId,HmiShellViewModel.ImplementedScreens);
        }
        Assert.Equal("B02",catalog.Resolve("UI01-TOPBAR-R02")!.BaselineId);
        Assert.Equal("UI03-NAVIGATOR-R05",catalog.Resolve("UI01-NAVIGATOR-R02")!.ScreenId);
        Assert.All(catalog.Routes,r=>Assert.Equal(64,r.ManifestSha256.Length));
        Assert.Null(catalog.Resolve("Network"));
    }

    [Fact]
    public void BackRestoresExactOriginAndDeferredLeafCannotAliasAnotherPage()
    {
        var catalog=new HmiRouteCatalog();
        var router=new HmiRouter(catalog,["UI03-EDITOR-OPEN-R06","UI02-JOG-KEYS-R04"]);
        var origin=new HmiRouteContext("UI03-EDITOR-OPEN-R06","module1",12,4,true);
        Assert.True(router.Navigate(origin));
        Assert.True(router.Navigate(new("UI02-JOG-KEYS-R04")));
        Assert.True(router.Back()); Assert.Equal(origin,router.Current);
        Assert.False(router.Navigate(new("UI08-DIAGNOSTICS-R11")));
        Assert.Equal(origin,router.Current);
    }

    [Fact]
    public void PendingGuardBlocksNavigationAndRecentIsUniqueAndBounded()
    {
        var catalog=new HmiRouteCatalog(); bool pending=false;
        var router=new HmiRouter(catalog,catalog.Routes.Select(r=>r.ScreenId),()=>!pending);
        foreach (var route in catalog.Routes.Take(8)) Assert.True(router.Navigate(new(route.ScreenId)));
        Assert.Equal(6,router.Recent.Count); Assert.Equal(6,router.Recent.Distinct().Count());
        var old=router.Current; pending=true;
        Assert.False(router.Navigate(new("UI01-MENU-R04"))); Assert.False(router.Back()); Assert.Equal(old,router.Current);
    }
}
