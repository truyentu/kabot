using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Foundation;

public class SessionContextTests
{
    private static HmiLaunchOptions Options => new(HmiMode.Approved,HmiBackendKind.CoreSim,
        @"E:\isolated", "tcp://127.0.0.1:5511", "tcp://127.0.0.1:5512");
    private static StatusPayload Sim(long seq=1) => new() { HmiMeta=SourceQualityTests.Meta(seq),
        DriverName="FirmwareSimulator",HmiCapabilities=new() { ["sim"]=true } };

    [Fact]
    public async Task ConnectHasOnlyTransportAndSnapshotCalls()
    {
        var ipc=new Mock<IIpcClientService>(MockBehavior.Strict);
        ipc.Setup(x=>x.ConnectAsync(Options.RequestAddress,Options.SubscribeAddress,default)).ReturnsAsync(true);
        ipc.Setup(x=>x.GetStatusAsync(default)).ReturnsAsync(Sim());
        ipc.Setup(x=>x.Dispose());
        using var session=new HmiSessionContext(ipc.Object,Options,a=>a());
        await session.ConnectAsync();
        Assert.Equal(HmiSourceQuality.Valid,session.Quality);
        Assert.Equal(2,ipc.Invocations.Count(i=>i.Method.Name is not ("add_StatusReceived" or "remove_StatusReceived")));
        session.Dispose();
        ipc.VerifyAll();
    }

    [Fact]
    public async Task LateConnectSnapshotCannotReconnectAfterDisconnect()
    {
        var pending=new TaskCompletionSource<StatusPayload?>();
        var ipc=new Mock<IIpcClientService>();
        ipc.Setup(x=>x.ConnectAsync(It.IsAny<string>(),It.IsAny<string>(),default)).ReturnsAsync(true);
        ipc.Setup(x=>x.GetStatusAsync(default)).Returns(pending.Task);
        using var session=new HmiSessionContext(ipc.Object,Options,a=>a());
        var connect=session.ConnectAsync(); session.Disconnect();
        pending.SetResult(Sim()); await connect;
        Assert.False(session.State.IsConnected); Assert.Null(session.Status);
    }

    [Theory] [InlineData("STM32")] [InlineData("UNKNOWN")]
    public async Task NonSimulatorCannotStayConnected(string driver)
    {
        var ipc=new Mock<IIpcClientService>();
        ipc.Setup(x=>x.ConnectAsync(It.IsAny<string>(),It.IsAny<string>(),default)).ReturnsAsync(true);
        var status=Sim(); status.DriverName=driver;
        ipc.Setup(x=>x.GetStatusAsync(default)).ReturnsAsync(status);
        using var session=new HmiSessionContext(ipc.Object,Options,a=>a()); await session.ConnectAsync();
        Assert.False(session.State.IsConnected);
        ipc.Verify(x=>x.Disconnect(),Times.Once);
    }
}
