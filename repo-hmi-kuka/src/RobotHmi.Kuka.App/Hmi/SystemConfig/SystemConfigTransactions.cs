using System.Globalization;
using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.SystemConfig;

public sealed partial class SystemConfigViewModel
{
    private HmiTransactionKey? _transaction;
    private string? _txDomain; // "variable_overview" | "network_config"
    private JsonElement _target;
    private string? _ackRevision;
    private string? _matchedRevision;
    private string? _txSuccessMessage;

    private bool Pending => _transaction != null && State is SystemEditState.Requested or SystemEditState.Accepted;

    public async Task RefreshMonitorNowAsync()
    {
        if (_refreshingMonitor || Pending || NeedsReadback || !_runtime.Fresh) return;
        _refreshingMonitor = true;
        Notice = "Refreshing read-only Executor variable snapshot (VARIABLE_OVERVIEW_SYNC)…";
        Notify();
        try
        {
            await _runtime.SendAsync("VARIABLE_OVERVIEW_SYNC", new(), syncAfter: true);
            Notice = "Read-only variable snapshot refreshed from CORE_SIM Executor (0 mutations).";
        }
        catch (Exception ex)
        {
            Notice = "Monitor refresh failed: " + ex.Message;
        }
        finally
        {
            _refreshingMonitor = false;
            Notify();
        }
    }

    public async Task SaveVariablesAsync()
    {
        if (!CanSaveVariables || ConfirmedVariables == null)
        {
            if (!_disposed) { Notice = WriteGuardReason(true) is { Length: > 0 } g ? g : "Fix Variable Overview validation errors before saving"; Notify(); }
            return;
        }
        var errs = SystemConfigValidation.ValidateVariableGroups(_workingGroups);
        if (errs.Count > 0)
        {
            ValidationErrors = errs;
            Notify();
            return;
        }

        var targetDoc = SystemConfigDocuments.VariablesTarget(_workingGroups);
        var groupsPayload = _workingGroups.Select(g =>
        {
            int.TryParse(g.ColWidthMmText.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out var cw);
            int.TryParse(g.RowHeightMmText.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out var rh);
            return new Dictionary<string, object?>
            {
                ["id"] = g.Id,
                ["name"] = g.Name.Trim(),
                ["visible_role"] = g.VisibleRole,
                ["editable_role"] = g.EditableRole,
                ["col_width_mm"] = cw,
                ["row_height_mm"] = rh,
                ["rows"] = g.Rows.Select(r => new Dictionary<string, object?>
                {
                    ["id"] = r.Id,
                    ["name"] = r.Name.Trim(),
                    ["path"] = r.Path.Trim(),
                    ["auto_refresh"] = r.AutoRefresh
                }).ToArray()
            };
        }).ToArray();

        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedVariables.Revision,
            ["groups"] = groupsPayload
        };

        await ExecuteCorrelatedWriteAsync(
            "variable_overview",
            "VARIABLE_OVERVIEW_SAVE",
            payload,
            targetDoc,
            $"COMPLETE: Variable overview saved atomically to HmiVariables/variable_overview.yaml ({_workingGroups.Count} groups · 0 runtime variable mutations).");
    }

    public async Task SaveNetworkAsync()
    {
        if (!CanSaveNetwork || ConfirmedNetwork == null)
        {
            if (!_disposed) { Notice = WriteGuardReason(false) is { Length: > 0 } g ? g : "Resolve red-frame Network validation errors before saving"; Notify(); }
            return;
        }
        var errs = SystemConfigValidation.ValidateNetworkDraft(
            "nic_hmi",
            _netAddressType,
            [_ip0, _ip1, _ip2, _ip3],
            [_mask0, _mask1, _mask2, _mask3],
            [_gw0, _gw1, _gw2, _gw3],
            [_dns0, _dns1, _dns2, _dns3],
            out var parsed,
            out _collidingRoles);
        if (errs.Count > 0 || parsed == null)
        {
            ValidationErrors = errs;
            RebuildReservedSubnetRows();
            Notify();
            return;
        }

        var targetDoc = SystemConfigDocuments.NetworkTarget(parsed);
        var payload = new Dictionary<string, object?>
        {
            ["expected_revision"] = ConfirmedNetwork.Revision,
            ["nic_id"] = parsed.NicId,
            ["address_type"] = parsed.AddressType,
            ["ip"] = parsed.Ip,
            ["subnet_mask"] = parsed.SubnetMask,
            ["gateway"] = parsed.Gateway,
            ["dns"] = parsed.Dns
        };

        await ExecuteCorrelatedWriteAsync(
            "network_config",
            "NETWORK_CONFIG_SAVE",
            payload,
            targetDoc,
            $"COMPLETE: Network configuration ({parsed.AddressType}) saved to HmiSystem/network_config.yaml (pending Linux apply; active loopback SIM & Windows NIC untouched).");
    }

    private async Task ExecuteCorrelatedWriteAsync(
        string domain,
        string op,
        Dictionary<string, object?> payload,
        JsonElement targetDoc,
        string successMessage)
    {
        var source = _session.State.Snapshot("hmi")!;
        var key = new HmiTransactionKey(
            "system." + domain,
            Guid.NewGuid().ToString("N"),
            source.Metadata.SourceSession,
            source.Generation,
            source.Metadata.ContextRevision,
            source.Metadata.SourceSequence);

        _target = targetDoc.Clone();
        _transaction = key;
        _txDomain = domain;
        _ackRevision = null;
        _matchedRevision = null;
        _txSuccessMessage = successMessage;

        _coordinator.Begin(key, _target);
        State = SystemEditState.Requested;
        Notice = $"Requested {op} once; waiting for correlated ACK and newer SYNC readback";
        Notify();

        try
        {
            if (NeedsReadback || !Pending || !SameContext(key) || WriteGuardReason(domain == "variable_overview") != "")
            {
                Unknown($"{op} write guards changed before submission");
                return;
            }
            var result = await _runtime.SendAsync(op, payload, syncAfter: false);

            if (_disposed || _transaction != key || NeedsReadback || !Pending) return;
            _coordinator.Expire();
            if (_coordinator.Get(key.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown($"Late ACK after {op} transaction timeout");
                return;
            }
            if (!SameContext(key) || !_runtime.Fresh)
            {
                Unknown($"Source/context changed during {op}");
                return;
            }
            if (!ValidAck(result, domain, out var revision))
            {
                Unknown($"Malformed or mismatched {op} ACK");
                return;
            }
            _ackRevision = revision;
            if (_matchedRevision != null && _matchedRevision != _ackRevision)
            {
                Unknown($"Readback revision differs from correlated {op} ACK");
                return;
            }
            _coordinator.Acknowledge(key, true);
            State = SystemEditState.Accepted;
            Notice = "ACCEPTED; waiting for newer matching SYNC readback";
            CompleteIfConfirmed();
            Notify();
            if (State == SystemEditState.Accepted && !_disposed && _transaction == key && !NeedsReadback)
            {
                await _runtime.SyncAsync();
            }
        }
        catch (Exception ex)
        {
            if (_disposed || _transaction != key || NeedsReadback) return;
            if (Equals(ex.Data["HmiDefinitiveRejection"], true))
            {
                _coordinator.Acknowledge(key, false);
                _transaction = null;
                _txDomain = null;
                State = SystemEditState.Rejected;
                Notice = "REJECTED: " + ex.Message;
                Notify();
            }
            else
            {
                Unknown($"{op} outcome UNKNOWN: " + ex.Message);
            }
        }
    }

    public async Task ReadbackAsync()
    {
        if (!CanReadback) return;
        _reading = true;
        Notice = "Reading back authoritative CORE_SIM variable & network configuration…";
        Notify();
        try
        {
            await _runtime.SyncAsync();
            if (_disposed) return;
            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f &&
                VariableOverviewSnapshot.TryRead(f) is { } vo &&
                NetworkConfigSnapshot.TryRead(f) is { } nc &&
                SystemHonestySnapshot.TryRead(f) is { } sh)
            {
                _observedVariables = vo;
                _observedNetwork = nc;
                _observedHonesty = sh;
                ConfirmedVariables = vo;
                ConfirmedNetwork = nc;
                ConfirmedHonesty = sh;
                RebuildNetworkAndHonestyCollections();
                _readbackReady = true;
                Notice = $"Readback confirmed Variables r{vo.Version} ({ShortHash(vo.Revision)}) / Network r{nc.Version} ({ShortHash(nc.Revision)}). Discard is now enabled.";
            }
            else
            {
                Notice = "Readback failed; authoritative snapshot still unavailable";
            }
        }
        catch (Exception ex)
        {
            Notice = "Readback failed: " + ex.Message;
        }
        finally
        {
            _reading = false;
            Notify();
        }
    }

    public async Task DiscardAsync()
    {
        if (!CanDiscard) return;
        var shouldLeave = _leaveAfterDiscard || PresentationHidden;
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
            _txDomain = null;
        }
        ClearAllDrafts();
        Notice = "Discarded local draft; confirmed Variable Overview and Network Configuration unchanged.";
        Notify();
        if (shouldLeave) LeaveRequested?.Invoke();
        await Task.CompletedTask;
    }

    public void Refresh()
    {
        if (_disposed || _refreshing) return;
        _refreshing = true;
        try
        {
            _coordinator.Expire();
            if (_transaction is { } activeKey && _coordinator.Get(activeKey.Domain)?.State == HmiTransactionState.Unknown)
            {
                Unknown("System configuration transaction timed out before readback");
            }
            if (Pending && _transaction is { } k && !SameContext(k))
            {
                Unknown("Context/session changed while system configuration write was in flight");
            }
            if ((_varEditing || _netEditing) && !Pending && !NeedsReadback &&
                (_draftContext != _runtime.CaptureContext ||
                 _draftGeneration != _session.State.Generation ||
                 WriteGuardReason(_varEditing) != ""))
            {
                Unknown("Context drifted during unsent draft; Readback required before Discard");
            }

            if (_runtime.Fresh && _session.Quality == HmiSourceQuality.Valid && _runtime.Facts is { } f)
            {
                ObserveSnapshots(f);
            }
            else if (Pending)
            {
                Unknown("Connection/freshness lost before system configuration readback");
            }
        }
        finally
        {
            _refreshing = false;
            Notify();
        }
    }

    private void ObserveSnapshots(JsonElement facts)
    {
        var vo = VariableOverviewSnapshot.TryRead(facts);
        var nc = NetworkConfigSnapshot.TryRead(facts);
        var sh = SystemHonestySnapshot.TryRead(facts);
        if (vo == null || nc == null || sh == null) return;

        var hmiSnap = _session.State.Snapshot("hmi");
        var seq = hmiSnap?.Metadata.SourceSequence ?? 0;

        _observedVariables = vo;
        _observedNetwork = nc;
        _observedHonesty = sh;

        if (!Pending && !NeedsReadback)
        {
            bool varRevChanged = ConfirmedVariables?.Revision != vo.Revision;
            bool netRevChanged = ConfirmedNetwork?.Revision != nc.Revision;
            ConfirmedVariables = vo;
            ConfirmedNetwork = nc;
            ConfirmedHonesty = sh;
            RebuildNetworkAndHonestyCollections();
            if (!_varEditing)
            {
                if (varRevChanged || _workingGroups.Count == 0)
                    SyncWorkingGroupsFromConfirmed();
                else
                    RebuildVariableCollections(); // Updates live Monitor values cleanly with 0 config churn!
            }
            if (!_netEditing && netRevChanged)
            {
                SyncNetInputsFromConfirmed();
            }
            else if (!_netEditing && _ip0 == "192" && VarGroups.Count > 0)
            {
                SyncNetInputsFromConfirmed();
            }
            return;
        }

        if (Pending && _transaction is { } key && seq > key.BaselineSequence)
        {
            var incomingRev = _txDomain == "variable_overview" ? vo.Revision : nc.Revision;
            if (_ackRevision != null && incomingRev == _ackRevision)
            {
                _matchedRevision = incomingRev;
                CompleteIfConfirmed();
            }
        }
    }

    private void CompleteIfConfirmed()
    {
        if (_transaction is not { } key || _ackRevision == null || _matchedRevision == null ||
            _observedVariables == null || _observedNetwork == null || _observedHonesty == null)
            return;
        if (_matchedRevision != _ackRevision)
        {
            Unknown("Readback revision mismatch after correlated ACK");
            return;
        }
        var hmiSnap = _session.State.Snapshot("hmi");
        if (hmiSnap == null) return;
        _coordinator.Observe(key.Domain, hmiSnap.Metadata, _target);

        var doneMsg = _txSuccessMessage ?? "COMPLETE: Confirmed by newer CORE_SIM SYNC readback.";
        ConfirmedVariables = _observedVariables;
        ConfirmedNetwork = _observedNetwork;
        ConfirmedHonesty = _observedHonesty;
        _transaction = null;
        _txDomain = null;
        _varEditing = false;
        _netEditing = false;
        _collidingRoles = [];
        _draftContext = null;
        _draftGeneration = 0;
        ValidationErrors = [];
        LeavePrompt = false;
        NeedsReadback = false;
        _readbackReady = false;
        RebuildNetworkAndHonestyCollections();
        SyncWorkingGroupsFromConfirmed();
        SyncNetInputsFromConfirmed();
        State = SystemEditState.Complete;
        Notice = doneMsg;
        Notify();
    }

    private void Unknown(string reason)
    {
        if (_transaction != null)
        {
            _coordinator.InvalidateContext();
            _transaction = null;
            _txDomain = null;
        }
        NeedsReadback = true;
        _readbackReady = false;
        State = SystemEditState.Unknown;
        Notice = "UNKNOWN: " + reason + " · confirmed state preserved · zero replay.";
        Notify();
    }

    private bool SameContext(HmiTransactionKey key)
    {
        var snap = _session.State.Snapshot("hmi");
        return snap != null &&
               snap.Metadata.SourceSession == key.SourceSession &&
               snap.Generation == key.Generation &&
               snap.Metadata.ContextRevision == key.ContextRevision;
    }

    private static bool ValidAck(JsonElement result, string expectedDomain, out string revision)
    {
        revision = "";
        if (!result.TryGetProperty("accepted", out var acc) || acc.ValueKind != JsonValueKind.True) return false;
        if (!result.TryGetProperty("domain", out var dom) || dom.GetString() != expectedDomain) return false;
        if (!result.TryGetProperty("revision", out var rev) || rev.ValueKind != JsonValueKind.String) return false;
        var s = rev.GetString() ?? "";
        if (s.Length != 64 || !s.All(Uri.IsHexDigit)) return false;
        revision = s;
        return true;
    }
}
