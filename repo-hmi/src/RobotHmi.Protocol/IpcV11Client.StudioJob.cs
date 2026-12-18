using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed partial class ZmtpIpcV11Client
{
    public StagedWeldJobDto? GetStagedWeldJob(int? timeoutMs = null)
    {
        int to = timeoutMs ?? _defaultRequestTimeoutMs;
        if (to <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        return SendAndParse("GET_STAGED_WELD_JOB", "STAGED_WELD_JOB", null, StagedWeldJobCodec.TryReadStagedWeldJob, to);
    }

    public StagedWeldJobImportAckDto? ImportStagedWeldJobJson(string weldJobV01Json, int? timeoutMs = null)
    {
        int to = timeoutMs ?? _defaultRequestTimeoutMs;
        if (to <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        var payload = StagedWeldJobCodec.BuildImportWeldJobPayload(weldJobV01Json);
        if (payload is null) return null;
        return SendAndParse("IMPORT_WELD_JOB", "WELD_JOB_IMPORTED", payload, StagedWeldJobCodec.TryReadWeldJobImported, to);
    }

    public bool StartStagedWeldJob(bool allowT1DryRun, out string detail, int? timeoutMs = null)
    {
        int to = timeoutMs ?? _defaultRequestTimeoutMs;
        if (to <= 0) throw new ArgumentOutOfRangeException(nameof(timeoutMs));
        try
        {
            var env = SendRaw("START_JOB", new JsonObject { ["allow_t1_dry_run"] = allowT1DryRun }, to);
            if (env is { Type: "JOB_STARTED", IsOk: true })
            {
                detail = env.Payload["job_id"] is JsonValue jv && jv.TryGetValue<string>(out var jid) && !string.IsNullOrWhiteSpace(jid) ? jid : "JOB_STARTED";
                return true;
            }
            string errDet = env.Payload["detail"] is JsonValue dv && dv.TryGetValue<string>(out var ds) && !string.IsNullOrWhiteSpace(ds) ? ds : "";
            string code = !string.IsNullOrWhiteSpace(env.ErrorCode) ? env.ErrorCode : env.Type;
            detail = string.IsNullOrWhiteSpace(errDet) ? code : $"{code}: {errDet}";
            return false;
        }
        catch (Exception ex)
        {
            detail = ex.Message;
            return false;
        }
    }
}
