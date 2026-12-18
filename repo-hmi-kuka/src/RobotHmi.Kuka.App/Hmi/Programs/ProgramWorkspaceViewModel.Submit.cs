using System.Collections.ObjectModel;
using System.ComponentModel;
using System.IO;
using System.Text;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Submit;

namespace RobotController.UI.Hmi.Programs;

/// <summary>
/// Submit interpreter support for Navigator (R1\System\SPS.SUB & user *.SUB),
/// New dialog (Module / Submit / Expert Submit), and Editor (SPS.SUB fold lock
/// and $INTERPRETER 1 / 0 read-only display switch).
/// User *.SUB files are isolated under &lt;workspace&gt;/HmiSubmit/R1/Program/.
/// </summary>
public partial class ProgramWorkspaceViewModel
{
    public ObservableCollection<SystemFileRow> UserSubRows { get; } = [];
    [ObservableProperty] private SystemFileRow? _selectedSystemRow;
    [ObservableProperty] private bool _editorIsSpsSub;
    public bool IsSpsEditorMode => EditorIsSpsSub;
    [ObservableProperty] private string _spsValidationError = "";
    private int _localInterpreterVar = 1;
    private string _spsDraftText = "";

    public string UserSubDirectory =>
        Path.Combine(_workspace, "HmiSubmit", "R1", "Program");

    public bool ShowSystemFolder =>
        _runtime.Fresh
        && _runtime.Facts is { } f
        && f.GetProperty("role").GetString() == "Expert";

    public bool ShowSystemFiles =>
        NavigatorFolder == "System" && ShowSystemFolder;

    public bool HasUserSubRows =>
        NavigatorFolder == "Program" && ShowSystemFolder
        && UserSubRows.Count > 0;

    public int InterpreterVar
    {
        get => _submit?.InterpreterVar ?? _localInterpreterVar;
        set
        {
            var v = value == 0 ? 0 : 1;
            if (_submit != null) _submit.InterpreterVar = v;
            else _localInterpreterVar = v;
            RefreshEditorFromDocument();
            OnPropertyChanged(nameof(InterpreterVar));
            OnPropertyChanged(nameof(InterpreterSwitch));
            OnPropertyChanged(nameof(IsInterpreterSubView));
        }
    }

    public bool IsInterpreterSubView =>
        !EditorIsSpsSub && InterpreterVar == 0;

    public string InterpreterSwitch =>
        InterpreterVar == 0
            ? "$INTERPRETER = 0 (/R1/SPS() · READ-ONLY)"
            : "$INTERPRETER = 1 (Motion program)";

    public bool HasSpsValidationError =>
        !string.IsNullOrEmpty(SpsValidationError);

    public string NewTemplateDescription => NewTemplateName switch
    {
        "Submit" =>
            "Generates structured 7-section *.SUB (DECLARATIONS, INI/USER INIT, LOOP/USER PLC/ENDLOOP, USER SUBROUTINE · KSS 8.3 §12.5 p456).",
        "Expert Submit" =>
            "Generates empty DEF <name>() / END *.SUB. Without LOOP it runs once and auto-deselects (KSS 8.3 §12.5 p456).",
        _ =>
            "Creates standard motion pair <name>.SRC + <name>.DAT in R1\\Program."
    };

    public string NameValidationHint =>
        NavigatorPopup == "New" && NewTemplateName is "Submit" or "Expert Submit"
            ? @"1–24 ASCII chars, starts with letter; SPS.SUB reserved in R1\System."
            : "1–24 ký tự; bắt đầu bằng chữ; chữ, số, underscore. Không ghi đè.";

    public System.Windows.Visibility BackTemplateVisibility =>
        NavigatorPopup == "New" && NavigatorExpert
            ? System.Windows.Visibility.Visible
            : System.Windows.Visibility.Collapsed;

    [RelayCommand]
    private void BackToNewTemplate()
    {
        if (NavigatorPopup == "New" && NavigatorExpert)
            NavigatorPopup = "NewTemplate";
    }

    [RelayCommand]
    private void ToggleInterpreterView()
    {
        InterpreterVar = InterpreterVar == 1 ? 0 : 1;
        Notice = $"$INTERPRETER display switched locally to {InterpreterVar} (0 IPC).";
    }

    public void OpenSystemFolder()
    {
        NavigatorFolder = ShowSystemFolder ? "System" : "Program";
        RebuildSystemAndSubRows();
        if (NavigatorFolder == "System")
            SelectedSystemRow = SystemRows.FirstOrDefault();
    }

    public void RebuildSystemAndSubRows()
    {
        var nextSys = new List<SystemFileRow>();
        if (ShowSystemFolder && NavigatorFolder == "System")
        {
            var spsBytes = Encoding.UTF8.GetByteCount(
                GetCurrentSpsSource());
            var state = _submit?.State.ToString().ToUpperInvariant()
                        ?? "DESELECTED";
            nextSys.Add(new("SPS", "sub",
                $"SPS · {state} ({spsBytes} B)"));
            nextSys.Add(new("$config", "dat",
                "System data ($CONFIG.DAT)"));
        }
        if (!nextSys.SequenceEqual(SystemRows))
        {
            var prevName = SelectedSystemRow?.Name;
            SystemRows.Clear();
            foreach (var r in nextSys) SystemRows.Add(r);
            SelectedSystemRow = nextSys.FirstOrDefault(r => r.Name == prevName)
                                ?? nextSys.FirstOrDefault();
        }
        else if (nextSys.Count == 0 && SelectedSystemRow != null)
        {
            SelectedSystemRow = null;
        }
        else if (nextSys.Count > 0 && SelectedSystemRow == null)
        {
            SelectedSystemRow = SystemRows.FirstOrDefault();
        }

        var nextUser = new List<SystemFileRow>();
        if (ShowSystemFolder && NavigatorFolder == "Program"
            && Directory.Exists(UserSubDirectory))
        {
            foreach (var file in Directory
                .GetFiles(UserSubDirectory, "*.SUB")
                .OrderBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase))
            {
                var info = new FileInfo(file);
                var name = Path.GetFileNameWithoutExtension(file);
                nextUser.Add(new(name, "sub", $"{info.Length} B"));
            }
        }
        if (!nextUser.SequenceEqual(UserSubRows))
        {
            UserSubRows.Clear();
            foreach (var r in nextUser) UserSubRows.Add(r);
        }
        OnPropertyChanged(nameof(HasUserSubRows));
        OnPropertyChanged(nameof(ShowSystemFiles));
        OnPropertyChanged(nameof(NavigatorSizeText));
    }

    public string GetCurrentSpsSource() =>
        !string.IsNullOrEmpty(_submit?.Source)
            ? _submit.Source
            : SubmitValidation.GenerateTemplate("Submit", "SPS");

    public void OpenSpsSubInEditor()
    {
        if (!ShowSystemFolder)
            throw new InvalidOperationException(
                "R1\\System\\SPS.SUB requires Expert user group (§12.1)");
        if (_submit != null && _submit.State == SubmitState.Running)
            throw new InvalidOperationException(
                "SPS.SUB must be stopped or deselected before opening for edits (KSS 8.3 §12.4)");
        _spsDraftText = GetCurrentSpsSource();
        EditorIsSpsSub = true;
        EditorSelected = false;
        CaretLine = 1;
        SpsValidationError = "";
        RefreshEditorFromDocument();
        Notice = "Opened R1\\System\\SPS.SUB (protected fold editor · §12.4).";
        EditorEntryRequested?.Invoke(false);
    }

    public async Task SaveSpsSubAsync()
    {
        var role = _submit?.Role ?? (_runtime.Fresh && _runtime.Facts is { } f
            ? f.GetProperty("role").GetString() ?? "—" : "—");
        var mode = _submit?.Mode ?? (_runtime.Fresh && _runtime.Facts is { } mf
            ? mf.GetProperty("sim_mode").GetString() ?? "—" : "—");
        var perm = SubmitValidation.CheckExpertTestPermission(
            role, mode, _submit?.Connected ?? _runtime.Fresh,
            _submit?.Fresh ?? _runtime.Fresh);
        if (!perm.Ok)
        {
            SpsValidationError = perm.Error ?? "Permission denied";
            Notice = SpsValidationError;
            return;
        }
        if (_submit != null && _submit.State == SubmitState.Running)
        {
            SpsValidationError =
                "SPS.SUB must be stopped or deselected before saving (KSS 8.3 §12.4)";
            Notice = SpsValidationError;
            return;
        }
        var check = SubmitValidation.ValidateProtectedFolds(
            _spsDraftText, mode);
        if (!check.Ok)
        {
            SpsValidationError = check.Error ?? "Fold violation";
            Notice = SpsValidationError;
            return;
        }
        if (_submit != null)
        {
            await _submit.SaveSpsAsync(_spsDraftText, _submit.Revision);
            _spsDraftText = GetCurrentSpsSource();
        }
        SpsValidationError = "";
        RefreshEditorFromDocument();
        Notice = "Saved R1\\System\\SPS.SUB via SUBMIT_MGR_SAVE_SPS.";
    }

    public async Task CreateUserSubModuleAsync(
        string templateKind, string name)
    {
        if (!ShowSystemFolder)
            throw new InvalidOperationException(
                "Creating *.SUB modules requires Expert user group (§12.5)");
        if (NavigatorFolder != "Program")
            throw new InvalidOperationException(
                "Choose Program folder to create a *.SUB module");
        var existing = Modules.Select(m => m.Name)
            .Concat(UserSubRows.Select(u => u.Name));
        var valid = SubmitValidation.ValidateSubModuleName(name, existing);
        if (!valid.Ok)
            throw new InvalidOperationException(
                valid.Error ?? "Invalid SUB module name");
        var clean = name.Trim();
        var source = _submit != null && _submit.Connected && _submit.Fresh
            ? await _submit.GenerateTemplateAsync(templateKind, clean)
            : SubmitValidation.GenerateTemplate(templateKind, clean);
        Directory.CreateDirectory(UserSubDirectory);
        var target = Path.Combine(UserSubDirectory, clean + ".SUB");
        var pending = target + ".pending";
        File.WriteAllText(pending, source, new UTF8Encoding(false));
        File.Move(pending, target, overwrite: true);
        RebuildSystemAndSubRows();
        Notice = $"Created {clean}.SUB ({templateKind}) in HmiSubmit\\R1\\Program.";
    }

    partial void OnSpsValidationErrorChanged(string value) =>
        OnPropertyChanged(nameof(HasSpsValidationError));

    partial void OnSelectedSystemRowChanged(SystemFileRow? value)
    {
        OnPropertyChanged(nameof(NavigatorSelectionText));
        OnPropertyChanged(nameof(NavigatorSizeText));
    }

    partial void OnEditorIsSpsSubChanged(bool value)
    {
        OnPropertyChanged(nameof(IsInterpreterSubView));
        OnPropertyChanged(nameof(EditorTitle));
        OnPropertyChanged(nameof(EditorReadOnly));
        OnPropertyChanged(nameof(RevisionText));
    }

    private void OnSubmitChanged(
        object? sender, PropertyChangedEventArgs e)
    {
        if (NavigatorFolder == "System" || NavigatorFolder == "Program")
            RebuildSystemAndSubRows();
        OnPropertyChanged(nameof(InterpreterVar));
        OnPropertyChanged(nameof(InterpreterSwitch));
        OnPropertyChanged(nameof(IsInterpreterSubView));
        OnPropertyChanged(nameof(RevisionText));
        if (IsInterpreterSubView || EditorIsSpsSub) RefreshEditorFromDocument();
    }
}
