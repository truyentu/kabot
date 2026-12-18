using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Frames;
using RobotController.UI.Hmi.Shell;
namespace RobotController.Tests.Hmi.Frames;
public class CalibrationPresentationTests
{
    [Fact] public void UnknownAbcCatalogCannotUseAndDoesNotDisplayStoredAnglesAsKnown()
    {
        using var session=new HmiSessionContext(new Mock<IIpcClientService>().Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"),a=>a());
        session.State.BeginConnection();var meta=new HmiMetadata{Schema=1,SourceSession="SIM",SourceSequence=1,ContextRevision=1,CapabilityRevision=1,Quality="VALID"};
        session.State.Accept("status",meta,JsonSerializer.SerializeToElement(new{ready=true}),true);
        session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(new{hmi_meta=meta,role="Expert",sim_mode="T1",worker_active=false,jog_moving=false,execution_state="IDLE",virtual_enable=false,loaded=(object?)null,
            model_id="ma2010",active_tool_id="torch",active_base_id="world",active_tool_revision="rev1",active_base_revision="base1",
            tools=new[]{new{id="torch",name="Torch",revision=new string('B',64),provenance="XYZ4_SIM_SYNTHETIC",xyz_known=true,abc_known=false,
                calibration_report=new{quality="BAD",policy="SIM_EXACT_V1",source="SYNTHETIC",rms_mm=.25,max_error_mm=.4,condition_number=2,equation_rms_mm=.3},data=new{tcp=new{x=1,y=2,z=3,rx=40,ry=50,rz=60}}}},bases=Array.Empty<object>()}));
        using var vm=new FrameWorkspaceViewModel(session.Runtime);
        Assert.False(vm.CanUse);Assert.Equal("—",vm.PoseRows[3][1]);Assert.True(vm.CanEdit);
        Assert.Contains("RMS 0.25 mm",vm.Quality);Assert.Contains("BAD",vm.Quality);
    }
    [Theory]
    [InlineData("BeginMeasuredCommand")][InlineData("CalibrateCommand")][InlineData("ConfirmCaptureCommand")][InlineData("MeasurementPointsCommand")][InlineData("RetakeCommand")]
    public void FramesOwnerExposesCalibrationIntent(string property)=>Assert.NotNull(typeof(FrameWorkspaceViewModel).GetProperty(property));
    [Theory][InlineData("UI05-TCP-XYZ4-R08")][InlineData("UI05-BASE3-R08")]
    public void MeasuredRoutesAreImplemented(string route)=>Assert.Contains(route,HmiShellViewModel.ImplementedScreens);
}
