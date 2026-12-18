using System.Globalization;
using System.Text.Json;
namespace RobotController.UI.Hmi.Frames;

/// <summary>R08 XYZ mm / ABC deg. Core: translation * Rz(rz) * Ry(ry) * Rx(rx).</summary>
public sealed record FramePose(double X,double Y,double Z,double A,double B,double C)
{
    public double[] Values=>[X,Y,Z,A,B,C];
    public double[] CoreValues=>[X,Y,Z,C,B,A];
    public static FramePose FromCore(IReadOnlyList<double> v)=>new(v[0],v[1],v[2],v[5],v[4],v[3]);
    public static FramePose Read(JsonElement f)=>FromCore(new[]{"x","y","z","rx","ry","rz"}.Select(k=>f.GetProperty(k).GetDouble()).ToArray());
    public static bool TryParse(IReadOnlyList<string> fields,out FramePose? pose)
    {
        pose=null;if(fields.Count!=6)return false;var values=new double[6];
        for(int i=0;i<6;i++)if(!double.TryParse(fields[i],NumberStyles.Float,CultureInfo.InvariantCulture,out values[i]) || !double.IsFinite(values[i]))return false;
        pose=new(values[0],values[1],values[2],values[3],values[4],values[5]);return true;
    }
    public double[,] Matrix
    {
        get
        {
            double rad=Math.PI/180,ca=Math.Cos(A*rad),sa=Math.Sin(A*rad),cb=Math.Cos(B*rad),sb=Math.Sin(B*rad),cc=Math.Cos(C*rad),sc=Math.Sin(C*rad);
            return new double[,]{{ca*cb,ca*sb*sc-sa*cc,ca*sb*cc+sa*sc,X},{sa*cb,sa*sb*sc+ca*cc,sa*sb*cc-ca*sc,Y},{-sb,cb*sc,cb*cc,Z},{0,0,0,1}};
        }
    }
}
