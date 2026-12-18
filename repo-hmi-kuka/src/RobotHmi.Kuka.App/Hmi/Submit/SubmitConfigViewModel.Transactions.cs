namespace RobotController.UI.Hmi.Submit;

/// <summary>
/// Explicit IPC transaction methods for SubmitConfigViewModel:
/// Refresh (SUBMIT_MGR_SYNC + ROB_STOP_READ), Select/Start,
/// Stop, Deselect, Save SPS.SUB, and local Revert Draft.
/// </summary>
public sealed partial class SubmitConfigViewModel
{
    private async Task RefreshAsync()
    {
        try
        {
            await Submit.SyncSubmitAsync();
            if (!FoldDirty) LoadDraftsFromSource();
            Notice = "SUBMIT_MGR_SYNC + ROB_STOP_READ refreshed. " +
                     $"S = {Submit.IconColor}, " +
                     $"state = {Submit.State}, IP = {Submit.CurrentIp}.";
            Refresh();
        }
        catch (Exception ex) { Notice = ex.Message; }
    }

    private async Task SelectStartAsync()
    {
        if (!CanSelectStart) return;
        try
        {
            await Submit.SelectStartAsync();
            Notice = "SUBMIT_MGR_SELECT_START accepted (1451). " +
                     $"S = {Submit.IconColor}, IP = {Submit.CurrentIp}.";
            Refresh();
        }
        catch (Exception ex) { Notice = ex.Message; }
    }

    private async Task StopAsync()
    {
        if (!CanStop) return;
        try
        {
            await Submit.StopAsync();
            Notice = $"SUBMIT_MGR_STOP accepted (1452) at " +
                     $"IP={Submit.CurrentIp}. S = {Submit.IconColor}.";
            Refresh();
        }
        catch (Exception ex) { Notice = ex.Message; }
    }

    private async Task DeselectAsync()
    {
        if (!CanDeselect) return;
        try
        {
            await Submit.DeselectAsync();
            Notice = "SUBMIT_MGR_DESELECT accepted (1453). " +
                     $"S = {Submit.IconColor}.";
            Refresh();
        }
        catch (Exception ex) { Notice = ex.Message; }
    }

    private async Task SaveSpsAsync()
    {
        if (!CanSaveSps)
        {
            FoldError = "Save SPS.SUB requires Expert + T1/T2 " +
                        "and Submit Stopped or Deselected.";
            Notice = FoldError;
            return;
        }
        var candidate = SubmitValidation.InjectUserSections(
            DraftUserInit, DraftUserPlc);
        var check = SubmitValidation.ValidateProtectedFolds(
            candidate, Submit.Mode);
        if (!check.Ok)
        {
            FoldError = check.Error ?? "Validation failed";
            Notice = FoldError;
            return;
        }
        try
        {
            await Submit.SaveSpsAsync(candidate, Submit.Revision);
            FoldError = "";
            FoldDirty = false;
            LoadDraftsFromSource();
            Notice = "SUBMIT_MGR_SAVE_SPS accepted (1450). " +
                     $"Revision = {Submit.Revision}.";
            Refresh();
        }
        catch (Exception ex)
        {
            FoldError = ex.Message;
            Notice = ex.Message;
        }
    }

    private void RevertFolds()
    {
        LoadDraftsFromSource();
        FoldError = "";
        Notice = "Reverted unsaved SPS.SUB fold draft locally (0 IPC).";
        Refresh();
    }
}
