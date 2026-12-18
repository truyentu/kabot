using System.Runtime.InteropServices;
using System.Security;
using System.Security.Cryptography;

namespace RobotController.UI.Hmi.Service;

/// <summary>Disposable local SIM verifier, explicitly configured by the operator. Never authentication for core/hardware.</summary>
internal sealed class RamSimCredential : IDisposable
{
    private readonly byte[] _salt=RandomNumberGenerator.GetBytes(32);
    private byte[]? _digest;
    public bool Configured=>_digest!=null;
    public byte[] Derive(SecureString input)
    {
        var ptr=Marshal.SecureStringToGlobalAllocUnicode(input);
        var bytes=new byte[input.Length*2];
        try{Marshal.Copy(ptr,bytes,0,bytes.Length);return Rfc2898DeriveBytes.Pbkdf2(bytes,_salt,10000,HashAlgorithmName.SHA256,32);}
        finally{CryptographicOperations.ZeroMemory(bytes);Marshal.ZeroFreeGlobalAllocUnicode(ptr);}
    }
    public bool Matches(SecureString input)
    {
        var candidate=Derive(input);
        try{return _digest!=null && CryptographicOperations.FixedTimeEquals(_digest,candidate);}
        finally{CryptographicOperations.ZeroMemory(candidate);}
    }
    public bool Equal(SecureString first,SecureString second)
    {var a=Derive(first);var b=Derive(second);try{return CryptographicOperations.FixedTimeEquals(a,b);}finally{CryptographicOperations.ZeroMemory(a);CryptographicOperations.ZeroMemory(b);}}
    public void SetDigest(byte[] digest)
    {if(_digest!=null)CryptographicOperations.ZeroMemory(_digest);_digest=digest.ToArray();}
    public void Dispose(){if(_digest!=null)CryptographicOperations.ZeroMemory(_digest);CryptographicOperations.ZeroMemory(_salt);_digest=null;}
}
