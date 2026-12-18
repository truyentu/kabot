namespace RobotHmi.Protocol;

public sealed partial class ZmtpIpcV11Client
{
    private readonly object _capSync = new();
    private ControllerCapabilitiesDto? _lastCapabilities;

    /// <summary>Last validated 4-group controller capabilities from HELLO_ACK or GET_CONTROLLER_CAPABILITIES; fails closed to null whenever disconnected.</summary>
    public ControllerCapabilitiesDto? LastCapabilities
    {
        get
        {
            if (!IsConnected) return null;
            ControllerCapabilitiesDto? caps;
            lock (_capSync) caps = _lastCapabilities;
            return IsConnected ? caps : null;
        }
    }

    /// <summary>Queries GET_CONTROLLER_CAPABILITIES (ipc/1.2) and atomically updates LastCapabilities if the session generation is still active.</summary>
    public ControllerCapabilitiesResponseDto? GetControllerCapabilities(int? timeoutMs = null)
    {
        int to = timeoutMs ?? _defaultRequestTimeoutMs;
        if (to <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        var (gen, leaseSeq) = ReadSessionAndLeaseSeq();
        var dto = SendAndParse(
            "GET_CONTROLLER_CAPABILITIES",
            "CONTROLLER_CAPABILITIES",
            null,
            ControllerCapabilitiesCodec.TryReadCapabilitiesResponse,
            to);
        if (dto is not null && IsConnected)
        {
            lock (_capSync)
            {
                if (_sessionGen == gen)
                {
                    _lastCapabilities = dto.Capabilities;
                    ReconcileLeaseFromAuthorityLocked(dto.Capabilities.ControlAuthority, leaseSeq, remainingTtlMs: null);
                }
            }
        }
        return dto;
    }

    private long ReadSessionGen() { lock (_capSync) return _sessionGen; }
    private void ClearCapabilities() { lock (_capSync) { _lastCapabilities = null; ClearAuthoritySessionStateLocked(); } }

    private void CommitConnectCapabilities(long connectGen, HelloNegotiationDto hello)
    {
        lock (_capSync)
        {
            if (_sessionGen != connectGen) throw new IOException("Disconnected during Connect.");
            _negotiatedVersion = hello.NegotiatedVersion;
            _lastCapabilities = hello.Capabilities;
        }
    }
}
