using System.Text.Json.Serialization;

namespace RobotController.Common.Messages;

public class ComputeIKRequest
{
    [JsonPropertyName("target_pose")]
    public double[] TargetPose { get; set; } = new double[6]; // [x,y,z,rx,ry,rz] mm/deg

    [JsonPropertyName("current_joints")]
    public double[] CurrentJoints { get; set; } = new double[6]; // [j1..j6] degrees

    [JsonPropertyName("apply")]
    public bool Apply { get; set; } // If true, apply solved joints to firmware driver
}

public class ComputeIKResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("joints")]
    public double[] Joints { get; set; } = new double[6]; // [j1..j6] degrees

    [JsonPropertyName("tcp_pose")]
    public double[] TcpPose { get; set; } = new double[6]; // [x,y,z,rx,ry,rz] C++ FK result (mm/deg)

    [JsonPropertyName("residual_error")]
    public double ResidualError { get; set; }

    [JsonPropertyName("iterations")]
    public int Iterations { get; set; }

    [JsonPropertyName("error")]
    public string Error { get; set; } = "";
}

/// <summary>Response from GOTO_PTP smooth motion command</summary>
public class GotoPtpResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("aborted")]
    public bool Aborted { get; set; }

    [JsonPropertyName("joints")]
    public double[] Joints { get; set; } = new double[6];

    [JsonPropertyName("tcp_pose")]
    public double[] TcpPose { get; set; } = new double[6];

    [JsonPropertyName("error")]
    public string Error { get; set; } = "";
}

public class SetMotionModeResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("mode")]
    public string Mode { get; set; } = "";

    [JsonPropertyName("error")]
    public string Error { get; set; } = "";
}

public class SetAutoGravityResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("enabled")]
    public bool Enabled { get; set; }
}

/// <summary>Response from GOTO_LIN workpiece-frame linear motion command.</summary>
public class GotoLinResponse
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("aborted")]
    public bool Aborted { get; set; }

    [JsonPropertyName("joints")]
    public double[] Joints { get; set; } = new double[6]; // [j1..j6] degrees

    [JsonPropertyName("tcp_pose")]
    public double[] TcpPose { get; set; } = new double[6]; // [x,y,z,rx,ry,rz] mm/deg

    [JsonPropertyName("e1")]
    public double E1 { get; set; }

    [JsonPropertyName("e2")]
    public double E2 { get; set; }

    [JsonPropertyName("error")]
    public string Error { get; set; } = "";
}

/// <summary>Response from COMPUTE_GRAVITY_E1E2 — optimal E1/E2 for gravity alignment.</summary>
public class GravityE1E2Response
{
    [JsonPropertyName("success")]
    public bool Success { get; set; }

    [JsonPropertyName("e1")]
    public double E1 { get; set; } // optimal external axis 1 (degrees)

    [JsonPropertyName("e2")]
    public double E2 { get; set; } // optimal external axis 2 (degrees)

    [JsonPropertyName("error")]
    public string Error { get; set; } = "";
}
