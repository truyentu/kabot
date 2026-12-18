using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
namespace RobotController.Tests.Hmi.Foundation;

public class RuntimeClientTests
{
    [Fact]
    public async Task MissingSourcePreventsEveryMutation()
    {
        var ipc=new Mock<IIpcClientService>(MockBehavior.Strict);
        using var session=new HmiSessionContext(ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,@"E:\isolated","tcp://127.0.0.1:1","tcp://127.0.0.1:2"),a=>a());
        var runtime=new HmiSimRuntimeClient(ipc.Object,session);
        await Assert.ThrowsAsync<InvalidOperationException>(()=>runtime.SendAsync("RUN"));
        Assert.DoesNotContain(ipc.Invocations,i=>i.Method.Name==nameof(IIpcClientService.SendHmiRequestAsync));
        ipc.Setup(x=>x.Dispose());
    }
}
