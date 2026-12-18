using RobotController.Common.Messages;

namespace RobotController.UI.Hmi.Foundation;

public sealed class HmiCapabilityPolicy
{
    public bool Allows(StatusPayload? status, HmiSourceQuality quality, string capability) =>
        quality == HmiSourceQuality.Valid &&
        KukaBackendAndAxisProjection.IsAllowedStatusBackend(status, out _) &&
        status!.HmiCapabilities!.GetValueOrDefault(capability);
}
