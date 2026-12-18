namespace RobotHmi.Scene3D.Core;

public static class NdofKinematics3D
{
    public const int MinJoints = 3, MaxJoints = 11;

    public static double[] GetHomeJointsSi(RobotKinematicsModel3D model)
    { ArgumentNullException.ThrowIfNull(model); var q = new double[model.Joints.Count]; for (int i = 0; i < q.Length; i++) q[i] = model.Joints[i].HomeSi; return q; }

    public static FkResult3D ComputeFk(RobotKinematicsModel3D model, ReadOnlySpan<double> qSi, Vec3d? overrideTcpXyzMm = null, Vec3d? overrideTcpRpyRad = null)
    {
        ArgumentNullException.ThrowIfNull(model);
        int total = model.ArmDof + model.ExtDof;
        if (total < MinJoints || total > MaxJoints || model.Joints.Count != total || model.ArmDof < MinJoints ||
            model.ExtDof < 0 || model.ExtTrackCount < 0 || model.ExtTrackCount > model.ExtDof)
            throw new InvalidDataException($"Invalid DOF: arm={model.ArmDof}, ext={model.ExtDof}, joints={model.Joints.Count}.");
        if (qSi.Length < total) throw new ArgumentException($"Expected >= {total} joint values.", nameof(qSi));
        for (int i = 0; i < total; i++) if (!double.IsFinite(qSi[i])) throw new ArgumentException($"Non-finite joint[{i}].", nameof(qSi));
        var tcpXyz = overrideTcpXyzMm ?? model.TcpXyzMm; var tcpRpy = overrideTcpRpyRad ?? model.TcpRpyRad;
        if (!tcpXyz.IsFinite || !tcpRpy.IsFinite) throw new InvalidDataException("Non-finite TCP transform.");
        var frames = new List<JointFramePose3D>(total);
        RigidTransform3d wFlange, wTcp, wWp;
        if (model.Convention == KinematicsConventionKind.StandardDh)
        {
            var tf = RigidTransform3d.Identity;
            for (int i = 0; i < model.ArmDof; i++)
            {
                var j = model.Joints[i];
                if (j.Dh is null || j.Kind != JointMotionKind.Revolute) throw new InvalidDataException($"DH joint '{j.Name}' must be revolute.");
                tf = tf.Multiply(DhLinkMatrix(j.Dh, qSi[i])); frames.Add(new JointFramePose3D(j.Name, ExternalAxisRole.Arm, tf));
            }
            wFlange = tf; wTcp = wFlange.Multiply(RigidTransform3d.FromXyzRpy(tcpXyz, tcpRpy));
            wWp = EvaluatePositionerBranch(model, qSi, model.ArmDof, model.ExtDof, frames);
        }
        else
        {
            var tfR = RigidTransform3d.Identity;
            for (int k = 0; k < model.ExtTrackCount; k++)
            { int idx = model.ArmDof + k; tfR = StepUrdfJoint(model.Joints[idx], qSi[idx], tfR); frames.Add(new JointFramePose3D(model.Joints[idx].Name, ExternalAxisRole.Track, tfR)); }
            for (int i = 0; i < model.ArmDof; i++)
            { tfR = StepUrdfJoint(model.Joints[i], qSi[i], tfR); frames.Add(new JointFramePose3D(model.Joints[i].Name, ExternalAxisRole.Arm, tfR)); }
            wFlange = tfR.Multiply(RigidTransform3d.FromXyzRpy(model.FlangeXyzMm, model.FlangeRpyRad));
            wTcp = wFlange.Multiply(RigidTransform3d.FromXyzRpy(tcpXyz, tcpRpy));
            wWp = EvaluatePositionerBranch(model, qSi, model.ArmDof + model.ExtTrackCount, model.ExtDof - model.ExtTrackCount, frames);
        }
        var wpTcp = wWp.Inverse().Multiply(wTcp);
        if (!wFlange.IsFinite || !wTcp.IsFinite || !wWp.IsFinite || !wpTcp.IsFinite) throw new InvalidDataException("FK produced non-finite transform.");
        return new FkResult3D(wFlange, wTcp, wWp, wpTcp, wTcp.R.ToRpy(), wpTcp.R.ToRpy(), frames);
    }

    private static RigidTransform3d EvaluatePositionerBranch(RobotKinematicsModel3D model, ReadOnlySpan<double> qSi, int startIdx, int count, List<JointFramePose3D> frames)
    {
        if (!model.Positioner.Configured && count <= 0) return RigidTransform3d.Identity;
        var wWp = RigidTransform3d.FromXyzRpy(model.Positioner.BaseXyzMm, model.Positioner.BaseRpyRad);
        for (int k = 0; k < count; k++)
        { int idx = startIdx + k; wWp = StepUrdfJoint(model.Joints[idx], qSi[idx], wWp); frames.Add(new JointFramePose3D(model.Joints[idx].Name, ExternalAxisRole.Positioner, wWp)); }
        return wWp.Multiply(RigidTransform3d.FromXyzRpy(model.Positioner.FaceplateXyzMm, model.Positioner.FaceplateRpyRad)).Multiply(model.Positioner.WorkpieceMount);
    }

    private static RigidTransform3d DhLinkMatrix(DhLinkParams dh, double qRad)
    {
        double th = dh.Sign * qRad + dh.ThetaOffsetRad, ct = Math.Cos(th), st = Math.Sin(th), ca = Math.Cos(dh.AlphaRad), sa = Math.Sin(dh.AlphaRad);
        return new(new Mat3d(ct, -st * ca, st * sa, st, ct * ca, -ct * sa, 0.0, sa, ca), new Vec3d(dh.AMm * ct, dh.AMm * st, dh.DMm));
    }

    private static RigidTransform3d StepUrdfJoint(JointSpec3D j, double qSi, RigidTransform3d tf)
    {
        if (j.Urdf is null) throw new InvalidDataException($"Joint '{j.Name}' missing URDF parameters.");
        var u = j.Urdf; var pre = tf.Multiply(RigidTransform3d.FromXyzRpy(u.OriginXyzMm, u.OriginRpyRad));
        var axisUnit = u.Axis.Normalize();
        return j.Kind == JointMotionKind.Revolute
            ? pre.Multiply(new RigidTransform3d(Mat3d.FromAxisAngle(axisUnit, u.Sign * qSi), Vec3d.Zero))
            : new RigidTransform3d(pre.R, pre.P + pre.R.Multiply(axisUnit) * (1000.0 * u.Sign * qSi));
    }
}
