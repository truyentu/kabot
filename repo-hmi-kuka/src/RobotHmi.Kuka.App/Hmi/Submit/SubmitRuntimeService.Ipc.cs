namespace RobotController.UI.Hmi.Submit;

/// <summary>
/// Explicit ZMQ HMI_SIM IPC operations for SubmitRuntimeService.
/// Never invoked on navigation, open, or tab switch (zero implicit IPC).
/// </summary>
public sealed partial class SubmitRuntimeService
{
    public async Task SyncSubmitAsync()
    {
        AdoptReply(await _session.Runtime.SendAsync(
            "SUBMIT_MGR_SYNC", syncAfter: false));
        AdoptRobStop(await _session.Runtime.SendAsync(
            "ROB_STOP_READ", syncAfter: false));
    }

    public async Task SelectStartAsync()
    {
        if (!CanSelectStart)
            throw new InvalidOperationException(
                ConfigDatErrorDeselected
                    ? "Rectify $CONFIG.DAT error before Select/Start"
                    : "Select/Start requires Expert + T1/T2 and Stopped/Deselected");
        AdoptReply(await _session.Runtime.SendAsync(
            "SUBMIT_MGR_SELECT_START", syncAfter: false));
    }

    public async Task StopAsync()
    {
        if (!CanStop)
            throw new InvalidOperationException(
                "Stop requires Expert + T1/T2 and Running Submit");
        AdoptReply(await _session.Runtime.SendAsync(
            "SUBMIT_MGR_STOP", syncAfter: false));
    }

    public async Task DeselectAsync()
    {
        if (!CanDeselect)
            throw new InvalidOperationException(
                "Deselect requires Expert + T1/T2 and active Submit");
        AdoptReply(await _session.Runtime.SendAsync(
            "SUBMIT_MGR_DESELECT", syncAfter: false));
    }

    public async Task SaveSpsAsync(
        string candidateSource, string? expectedRevision = null)
    {
        if (!CanSaveSps)
            throw new InvalidOperationException(
                "Save SPS.SUB requires Expert + T1/T2 and Stopped/Deselected");
        var check = SubmitValidation.ValidateProtectedFolds(
            candidateSource, Mode);
        if (!check.Ok)
            throw new InvalidOperationException(
                check.Error ?? "Protected fold validation failed");
        var reply = await _session.Runtime.SendAsync(
            "SUBMIT_MGR_SAVE_SPS",
            new()
            {
                ["source"] = SubmitValidation.NormalizeNewlines(
                    candidateSource),
                ["expected_revision"] = expectedRevision ?? Revision
            }, syncAfter: false);
        AdoptReply(reply);
    }

    public async Task<string> GenerateTemplateAsync(
        string templateKind, string moduleName)
    {
        var reply = await _session.Runtime.SendAsync(
            "SUBMIT_MGR_TEMPLATE",
            new()
            {
                ["template_kind"] = templateKind,
                ["module_name"] = moduleName
            }, syncAfter: false);
        var src = Str(reply, "source");
        return string.IsNullOrEmpty(src)
            ? SubmitValidation.GenerateTemplate(templateKind, moduleName)
            : src;
    }
}
