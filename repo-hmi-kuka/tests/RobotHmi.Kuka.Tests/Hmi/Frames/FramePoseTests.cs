using RobotController.UI.Hmi.Frames;

namespace RobotController.Tests.Hmi.Frames;
public class FramePoseTests
{
    [Theory]
    [InlineData("", "0")][InlineData("NaN","0")][InlineData("Infinity","0")][InlineData("1,5","0")]
    public void InvalidInputNeverBecomesZero(string x,string a)=>Assert.False(FramePose.TryParse([x,"0","0",a,"0","0"],out _));

    [Theory]
    [InlineData(90,0,0,0,1,0)][InlineData(-90,0,0,0,-1,0)]
    [InlineData(0,90,0,0,0,-1)][InlineData(0,-90,0,0,0,1)]
    [InlineData(0,0,90,1,0,0)][InlineData(0,0,-90,1,0,0)]
    public void AbcRotatesXVectorAsKukaZyx(double a,double b,double c,double x,double y,double z)
    {
        var m=new FramePose(0,0,0,a,b,c).Matrix;
        Assert.InRange(Math.Abs(m[0,0]-x),0,1e-12);Assert.InRange(Math.Abs(m[1,0]-y),0,1e-12);Assert.InRange(Math.Abs(m[2,0]-z),0,1e-12);
    }
    [Fact]
    public void CIsRotationAboutXAndCoreAdapterRoundTrips()
    {
        var pose=new FramePose(12,-34,236,37,-21,65);var core=pose.CoreValues;
        Assert.Equal(new double[]{12,-34,236,65,-21,37},core);
        Assert.Equal(pose,FramePose.FromCore(core));
        var rx=new FramePose(0,0,0,0,0,90).Matrix;
        Assert.InRange(Math.Abs(rx[2,1]-1),0,1e-12);Assert.InRange(Math.Abs(rx[1,2]+1),0,1e-12);
        // Inverse rigid transform composed with pose must equal identity, including translation.
        var m=pose.Matrix;var inverse=new double[4,4];inverse[3,3]=1;
        for(int r=0;r<3;r++)for(int col=0;col<3;col++){inverse[r,col]=m[col,r];inverse[r,3]-=m[col,r]*m[col,3];}
        for(int r=0;r<4;r++)for(int col=0;col<4;col++)
        {double v=0;for(int k=0;k<4;k++)v+=inverse[r,k]*m[k,col];Assert.InRange(Math.Abs(v-(r==col?1:0)),0,1e-10);}
    }
    [Fact]
    public void CompositionUsesParentThenLocalAndIdentityIsExactWithinTolerance()
    {
        var identity=new FramePose(0,0,0,0,0,0).Matrix;
        for(int r=0;r<4;r++)for(int c=0;c<4;c++)Assert.Equal(r==c?1:0,identity[r,c],12);
        var parent=new FramePose(10,20,30,90,0,0).Matrix;
        var local=new FramePose(5,0,0,0,0,0).Matrix;
        var translated=new double[3];
        for(int r=0;r<3;r++)for(int k=0;k<4;k++)translated[r]+=parent[r,k]*local[k,3];
        Assert.Equal(10,translated[0],10);Assert.Equal(25,translated[1],10);Assert.Equal(30,translated[2],10);
    }
}
