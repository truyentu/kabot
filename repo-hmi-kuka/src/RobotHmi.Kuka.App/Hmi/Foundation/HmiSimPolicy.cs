namespace RobotController.UI.Hmi.Foundation;

/// <summary>UI SIM policy only; these are not hardware safety or realtime limits.</summary>
public sealed record HmiSimPolicy(long StateMaxAgeMs = 500, long IoMaxAgeMs = 2000,
    long RequestTimeoutMs = 5000, long ExpertIdleMs = 300000);
