namespace RobotController.UI.Hmi.Support;

/// <summary>Async transaction commands for HelpInfoViewModel.</summary>
public sealed partial class HelpInfoViewModel
{
    private async Task ExecuteRefreshAsync()
    {
        if (_busy || _disposed || !Connected || !Fresh) return;
        _busy = true; Refresh();
        try
        {
            try
            {
                var infoResult = await _session.Runtime.SendAsync(
                    "SUPPORT_INFO_READ", syncAfter: false);
                SupportInfoData = SupportInfo.Parse(infoResult);
                if (infoResult.TryGetProperty("checklist", out var cl)
                    && cl.ValueKind == System.Text.Json.JsonValueKind.Object
                    && cl.TryGetProperty("cycle_timing", out var ctSnap)
                    && ctSnap.ValueKind == System.Text.Json.JsonValueKind.Object)
                {
                    CycleTiming = CycleTimingData.Parse(ctSnap);
                }
            }
            catch { /* gracefully ignore if not available */ }

            try
            {
                if (!_session.Runtime.Fresh && _session.State.IsConnected)
                    await _session.Runtime.SyncAsync();
                var cycleResult = await _session.Runtime.SendAsync(
                    "CYCLE_TIMING_READ", syncAfter: false);
                CycleTiming = CycleTimingData.Parse(cycleResult);
            }
            catch { /* gracefully ignore if not available */ }

            Notice = "SUPPORT_INFO_READ + CYCLE_TIMING_READ complete";
        }
        catch (Exception ex) { Notice = ex.Message; }
        finally { _busy = false; Refresh(); }
    }

    private async Task ExecuteResetCycleAsync()
    {
        if (_busy || _disposed || !Connected || !Fresh || !IsExpert) return;
        _busy = true; Refresh();
        try
        {
            var res = await _session.Runtime.SendAsync(
                "CYCLE_TIMING_RESET", syncAfter: false);
            CycleTiming = CycleTimingData.Parse(res);
            Notice = "CYCLE_TIMING_RESET accepted · ring buffers cleared";
        }
        catch (Exception ex)
        {
            Notice = "CYCLE_TIMING_RESET rejected: " + ex.Message;
        }
        finally { _busy = false; Refresh(); }
    }

    private async Task ExecuteExportBundleAsync()
    {
        if (_busy || _disposed || !Connected || !Fresh) return;
        var v = SupportBundleValidation.ValidateSafeBundleLabel(BundleLabel);
        if (!v.Ok)
        {
            BundleLabelError = v.Error;
            Notice = "SUPPORT_BUNDLE_EXPORT blocked: " + v.Error;
            return;
        }
        _busy = true; Refresh();
        try
        {
            var result = await _session.Runtime.SendAsync(
                "SUPPORT_BUNDLE_EXPORT",
                new() { ["bundle_label"] = BundleLabel },
                syncAfter: true);
            LatestBundleReceipt = BundleReceipt.Parse(result);
            Notice = $"SUPPORT_BUNDLE_EXPORT complete · " +
                $"{LatestBundleReceipt.BundleId} " +
                $"({LatestBundleReceipt.FileCount} SHA-256 verified files)";
        }
        catch (Exception ex)
        {
            Notice = "SUPPORT_BUNDLE_EXPORT failed: " + ex.Message;
        }
        finally { _busy = false; Refresh(); }
    }
}
