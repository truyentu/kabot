namespace RobotController.Common.Models;

/// <summary>
/// KUKA KSS 8.3 user groups with ascending privilege levels.
/// </summary>
public enum UserGroup
{
    Operator = 0,       // Run program, adjust override — default on boot
    User = 1,           // Same as Operator (KUKA default)
    Expert = 2,         // Create/edit programs, teach, configure tool/base
    Administrator = 3   // Expert + system config, plugin integration
}

/// <summary>
/// Tracks the current user session with auto-timeout (300s idle → Operator).
/// </summary>
public class UserSession
{
    public UserGroup Group { get; set; } = UserGroup.Operator;
    public DateTime LoginTime { get; set; } = DateTime.Now;
    public DateTime LastActivity { get; set; } = DateTime.Now;

    /// <summary>
    /// KUKA default: 300 seconds of inactivity → auto-logout to Operator.
    /// </summary>
    public const int TimeoutSeconds = 300;

    public bool IsExpired => (DateTime.Now - LastActivity).TotalSeconds > TimeoutSeconds;
}
