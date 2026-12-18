namespace RobotController.UI.Hmi.Programs;

/// <summary>Shared write protection for the reference program; reading and selecting remain available.</summary>
public static class ProgramEditPolicy
{
    public static bool IsProtected(ProgramPairSnapshot? pair)=>pair?.Name.Equals("REFERENCE",StringComparison.OrdinalIgnoreCase)==true;
    public static void RequireWritable(ProgramPairSnapshot pair)
    {
        if(IsProtected(pair)) throw new InvalidOperationException("Protected module is read-only");
    }
}
