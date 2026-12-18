using System.Collections.ObjectModel;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Submit;
namespace RobotController.UI.Hmi.Programs;

public sealed record NavigatorRow(ProgramPairSnapshot Pair,ProgramFileKind Kind)
{
 public string Name=>Pair.Name;
 public string Extension=>Kind==ProgramFileKind.Module?"Module":Kind==ProgramFileKind.Data?"dat":"src";
 public long Revision=>Pair.Revision;
}
public sealed record SystemFileRow(string Name,string Extension,string StateLabel);
public partial class ProgramWorkspaceViewModel
{
 public ObservableCollection<NavigatorRow> NavigatorRows {get;}=[];
 public ObservableCollection<SystemFileRow> SystemRows {get;}=[];
 public ObservableCollection<ProgramArchiveSnapshot> ArchiveRows {get;}=[];
 private readonly ProgramRamArchive _archive=new();
 [ObservableProperty,NotifyPropertyChangedFor(nameof(NavigatorSelectionText)),NotifyPropertyChangedFor(nameof(NavigatorSizeText))] private NavigatorRow? _navigatorSelection;
 [ObservableProperty] private string _navigatorFolder="Program";
 [ObservableProperty,NotifyPropertyChangedFor(nameof(NewTemplateName)),NotifyPropertyChangedFor(nameof(NewTemplateDescription)),NotifyPropertyChangedFor(nameof(DialogTitle))] private int _newTemplateIndex;
 public string NewTemplateName=>NewTemplateIndex<SubmitValidation.SubmitTemplates.Length?SubmitValidation.SubmitTemplates[NewTemplateIndex]:"Module";
 [ObservableProperty,NotifyPropertyChangedFor(nameof(NavigatorFilterText))] private bool _modulesFilter;
 public string NavigatorFilterText=>ModulesFilter?"Filter: Modules":"Filter: Detail";
 public string NavigatorSelectionText=>NavigatorFolder=="System"
  ?(SelectedSystemRow is null?"0 Object(s) selected":"1 Object(s) selected")
  :(NavigatorSelection is null?"0 Object(s) selected":"1 Object(s) selected");
 public string NavigatorSizeText=>NavigatorFolder=="System" && SelectedSystemRow is {} sys
  ?(sys.Name=="SPS"?$"{System.Text.Encoding.UTF8.GetByteCount(GetCurrentSpsSource())} Bytes":"System")
  :NavigatorSelection is {} row
   ?$"{System.Text.Encoding.UTF8.GetByteCount(
    row.Kind==ProgramFileKind.Data?row.Pair.Data
    :row.Kind==ProgramFileKind.Module
    ?row.Pair.Source+row.Pair.Data:row.Pair.Source)} Bytes":"—";
 [ObservableProperty] private bool _filterDraft;
 [ObservableProperty] private string _navigatorPopup="";
 [ObservableProperty] private string _operationName="";
 [ObservableProperty] private string _propertyUser="";
 [ObservableProperty] private string _propertyComment="";
 private readonly Dictionary<string,(string User,string Comment)> _properties=[];
 public string PropertyIdentity=>_operationPair is {} p?$"{p.ModuleId} · saved r{p.Revision} · SRC {System.Text.Encoding.UTF8.GetByteCount(p.Source)} bytes / DAT {System.Text.Encoding.UTF8.GetByteCount(p.Data)} bytes":"Folder · General";
 [ObservableProperty] private string _editorText="";
 [ObservableProperty] private ProgramFileKind _editorFileKind=ProgramFileKind.Source;
 [ObservableProperty] private bool _editorSelected;
 [ObservableProperty] private int _caretLine=1;
 [ObservableProperty] private int _executionSourceLine;
 [ObservableProperty] private int _errorSourceLine;
 private string? _operationContext;
 private ProgramPairSnapshot? _operationPair;
 private Func<ProgramPairSnapshot>? _entryTarget;
 private ProgramFileKind _entryKind;
 private bool _entrySelect;
 private bool _editorSync;
 public bool NavigatorExpert=>_runtime.Fresh && _runtime.Facts is {} f && f.GetProperty("role").GetString()=="Expert";
 public bool NavigatorPopupOpen=>NavigatorPopup.Length>0;
 public bool EditorReadOnly=>
  IsInterpreterSubView
  || (EditorIsSpsSub
      ? !NavigatorExpert || (_submit!=null && _submit.State==SubmitState.Running)
      : EditorSelected || ProgramEditPolicy.IsProtected(Document?.Saved) || !NavigatorExpert);
 public string EditorTitle=>
  IsInterpreterSubView ? "Editor · $INTERPRETER == 0 (/R1/SPS()) · Read-only"
  : EditorIsSpsSub ? "Editor · SPS.SUB (Protected Folds · §12.4)"
  : Document is {} d?$"Editor · {d.Saved.Name}.{(EditorFileKind==ProgramFileKind.Data?"DAT":"SRC")} · {(EditorSelected?"Selected":"Open")}":"Editor";
 partial void OnNavigatorPopupChanged(string value)
 {
  foreach(var property in new[]{
   nameof(NavigatorPopupOpen),nameof(NewTemplatePending),
   nameof(DialogHeight),nameof(DialogTitle),
   nameof(DialogSubject),nameof(NameDialog),
   nameof(DirtySubject),nameof(DeleteSubject),
   nameof(PairFiles),nameof(DirtyDialogVisibility),
   nameof(DialogConfirmVisibility),
   nameof(DialogConfirmLabel),
   nameof(DialogConfirmCommand),
   nameof(DialogCancelLabel),nameof(NewTemplateName),
   nameof(NewTemplateDescription),nameof(NameValidationHint),
   nameof(BackTemplateVisibility)})
   OnPropertyChanged(property);
 }
 public bool NewTemplatePending=>NavigatorPopup=="NewTemplate";
 public double DialogHeight=>NavigatorPopup switch {"Properties"=>480,"Archive"=>340,"Delete"=>320,"Edit"=>300,"Dirty"=>330,"Filter"=>260,_=>280};
 public string DialogTitle=>NavigatorPopup switch
 {
  "NewTemplate"=>NewTemplateIndex==0?"New · Template selection":"New · Template selection (Expert · §12.5)",
  "New"=>NewTemplateName=="Module"?"New program":$"New SUB · {NewTemplateName}",
  "Edit"=>"Edit · Navigator","Dirty"=>"Unsaved changes",
  "Duplicate"=>"Duplicate module",_=>NavigatorPopup
 };
 public string DialogSubject=>NavigatorPopup=="New"
  ?(NewTemplateName=="Module"?@"SIM:\R1\Program\ (.SRC + .DAT)":@"SIM:\R1\Program\ (.SUB)")
  :NavigatorPopup=="Archive"?$"Module: {_operationPair?.Name} · revision {_operationPair?.Revision}"
  :$"{_operationPair?.Name} · SRC + DAT";
 public bool NameDialog=>NavigatorPopup is "New" or "Duplicate" or "Rename";
 public string DirtySubject=>$"{Document?.Saved.Name}.{(EditorFileKind==ProgramFileKind.Data?"DAT":"SRC")} có draft chưa lưu.";
 public string DeleteSubject=>$"Xóa module {_operationPair?.Name}?";
 public string PairFiles=>$"{_operationPair?.Name}.SRC + {_operationPair?.Name}.DAT";
 public System.Windows.Visibility DirtyDialogVisibility=>NavigatorPopup=="Dirty"?System.Windows.Visibility.Visible:System.Windows.Visibility.Collapsed;
 public System.Windows.Visibility DialogConfirmVisibility=>NavigatorPopup=="Edit"?System.Windows.Visibility.Collapsed:System.Windows.Visibility.Visible;
 public string DialogCancelLabel=>NavigatorPopup=="Delete"?"No":"Cancel";
 public string DialogConfirmLabel=>NavigatorPopup switch {"Dirty"=>"Save","Delete"=>"Yes","Archive"=>"Archive",_=>"OK"};
 public System.Windows.Input.ICommand DialogConfirmCommand=>NavigatorPopup=="Dirty"?SaveDirtyEntryCommand:ConfirmNavigatorPopupCommand;
 [RelayCommand] private void SaveDirtyEntry()=>ResolveDirty("Save");
 public int FilterIndex {get=>FilterDraft?1:0;set {FilterDraft=value==1;OnPropertyChanged();}}

 partial void OnNavigatorSelectionChanged(NavigatorRow? value) {if(value!=null) SelectedModule=value.Pair;}
 partial void OnNavigatorFolderChanged(string value)
 {NavigatorSelection=null;RebuildNavigator();
  OnPropertyChanged(nameof(ShowSystemFolder));OnPropertyChanged(nameof(ShowSystemFiles));
  OnPropertyChanged(nameof(HasUserSubRows));OnPropertyChanged(nameof(NavigatorSelectionText));}
 partial void OnModulesFilterChanged(bool value)=>RebuildNavigator();
 partial void OnEditorTextChanged(string value)
 {
  if(_editorSync) return;
  if(EditorReadOnly) {RefreshEditorFromDocument();return;}
  if(EditorIsSpsSub) {_spsDraftText=value;SpsValidationError="";return;}
  if(Document==null) return;
  if(EditorFileKind==ProgramFileKind.Data) Document.EditData(value);else {Document.EditSource(value);_updating=true;Source=value;_updating=false;}
  Refresh();
 }
 public void ConfirmNavigatorSelected() {EditorIsSpsSub=false;EditorFileKind=ProgramFileKind.Source;EditorSelected=true;RefreshEditorFromDocument();EditorEntryRequested?.Invoke(true);}
 public void RebuildNavigator()
 {
  var id=NavigatorSelection?.Pair.ModuleId;NavigatorRows.Clear();
  if(NavigatorFolder=="Program") foreach(var p in Modules)
  {if(ModulesFilter) NavigatorRows.Add(new(p,ProgramFileKind.Module));
   else {NavigatorRows.Add(new(p,ProgramFileKind.Data));
    NavigatorRows.Add(new(p,ProgramFileKind.Source));}}
  RebuildSystemAndSubRows();
  NavigatorSelection=NavigatorRows.FirstOrDefault(
   r=>r.Pair.ModuleId==id && r.Kind!=(ProgramFileKind.Data));
 }
 public void RefreshEditorFromDocument()
 {
  _editorSync=true;
  EditorText=IsInterpreterSubView ? GetCurrentSpsSource()
   : EditorIsSpsSub ? _spsDraftText
   : Document==null?"":EditorFileKind==ProgramFileKind.Data?Document.Data:Document.Source;
  _editorSync=false;
  OnPropertyChanged(nameof(EditorTitle));OnPropertyChanged(nameof(EditorReadOnly));
  OnPropertyChanged(nameof(NavigatorExpert));OnPropertyChanged(nameof(EditorPath));
 }
 private void NavigatorGate(bool expert=true)
 {
  if(!_runtime.Fresh || _runtime.Facts is not {} f || f.GetProperty("execution_state").GetString()!="IDLE" || f.GetProperty("worker_active").GetBoolean() || FormOpen || ResetPending)
   throw new InvalidOperationException("Fresh stopped SIM context required");
  if(expert && f.GetProperty("role").GetString()!="Expert") throw new InvalidOperationException("Expert required");
  if(_operationContext!=null && _operationContext!=_runtime.CaptureContext) throw new InvalidOperationException("Context changed; cancel and reopen");
 }
 private ProgramPairSnapshot Row()=>NavigatorSelection?.Pair??SelectedModule??throw new InvalidOperationException("Choose one module");
 private void Free(ProgramPairSnapshot pair)
 {
  var coreSelected=_runtime.Facts is {} facts && facts.TryGetProperty("loaded",out var loaded) && loaded.ValueKind==System.Text.Json.JsonValueKind.Object && loaded.TryGetProperty("program_id",out var id) && id.GetString()==pair.ModuleId;
  if(Document?.Saved.ModuleId==pair.ModuleId || Document?.Loaded?.ModuleId==pair.ModuleId || coreSelected || ProgramEditPolicy.IsProtected(pair))
   throw new InvalidOperationException("Open, Selected or protected module is locked");
 }
 private void ReloadModules(string? id=null)
 {Modules.Clear();foreach(var p in _store.List()) Modules.Add(p);RebuildNavigator();if(id!=null) NavigatorSelection=NavigatorRows.FirstOrDefault(r=>r.Pair.ModuleId==id);}
 [RelayCommand] private void OpenNavigatorPopup(string action)=>Guard(()=>
 {
  if(NavigatorFolder=="System" && action is "Delete" or "Rename" or "Duplicate" or "Archive")
   throw new InvalidOperationException("SPS.SUB is a protected system file in R1\\System and cannot be deleted or renamed (KSS 8.3 §12.1)");
  _operationContext=null;if(action is not "Edit" and not "Properties") NavigatorGate(action!="New");
  _operationPair=action is "New" or "Filter"?null:Row();FilterDraft=ModulesFilter;
  if(action is "Rename" or "Delete") Free(_operationPair!);
  if(action is "Duplicate" or "Archive" && Document?.Saved.ModuleId==_operationPair?.ModuleId && Document?.Dirty==true) throw new InvalidOperationException("Save the source draft first");
  if(action=="Properties" && _operationPair is {} propertyPair) {var fields=_properties.GetValueOrDefault(propertyPair.ModuleId);PropertyUser=fields.User??"";PropertyComment=fields.Comment??"";OnPropertyChanged(nameof(PropertyIdentity));}
  if(action=="New") NewTemplateIndex=0;
  OperationName=action=="Duplicate"?_operationPair!.Name+"_COPY":action=="Rename"?_operationPair!.Name:Name;
  _operationContext=_runtime.CaptureContext;NavigatorPopup=action=="New" && NavigatorExpert?"NewTemplate":action;Notice="";OnPropertyChanged(nameof(FilterIndex));
 });
 [RelayCommand] private void CancelNavigatorPopup() {_closingEntry=false;NavigatorPopup="";_operationContext=null;_entryTarget=null;}
 [RelayCommand] private async Task ConfirmNavigatorPopupAsync()=>await GuardAsync(async()=>
 {
  NavigatorGate(NavigatorPopup is not "New" and not "NewTemplate");
  var p=_operationPair;
  if(NavigatorPopup=="NewTemplate") {NavigatorPopup="New";return;}
  switch(NavigatorPopup)
  {
   case "Filter": ModulesFilter=FilterDraft;break;
   case "New":
    if(NewTemplateName is "Submit" or "Expert Submit")
    {await CreateUserSubModuleAsync(NewTemplateName,OperationName);
     CancelNavigatorPopup();return;}
    if(NavigatorFolder!="Program")
     throw new InvalidOperationException("Choose Program folder");
    var created=_store.Create(OperationName,
     $"DEF {OperationName}()\nEND\n",
     $"DEFDAT {OperationName}\nENDDAT\n");
    ReloadModules(created.ModuleId);break;
   case "Duplicate":
    var copy=_store.Duplicate(p!,OperationName);
    ReloadModules(copy.ModuleId);break;
   case "Rename":
    Free(p!);var renamed=_store.Rename(p!,OperationName);
    ReloadModules(renamed.ModuleId);break;
   case "Delete":
    Free(p!);_store.Delete(p!);ReloadModules();break;
   case "Properties":
    Free(p!);
    var propertyRevision=_store.Save(p!,p!.Source,p.Data);
    _properties[p.ModuleId]=(PropertyUser,PropertyComment);
    ReloadModules(propertyRevision.ModuleId);break;
   case "Archive":
    if(Document?.Saved.ModuleId==p!.ModuleId && Document?.Dirty==true)
     throw new InvalidOperationException("Save source first");
    ArchiveRows.Add(_archive.Capture(_store.Read(p!.ModuleId)));break;
  }
  Notice=NavigatorPopup+" confirmed · saved/load remain independent";
  CancelNavigatorPopup();
 });
 public void RequestNavigatorNew()=>OpenNavigatorPopup("New");
 public void RequestNavigatorOpen()=>Guard(()=>
 {
  if(NavigatorFolder=="System") {OpenSpsSubInEditor();return;}
  RequestEntry(false);
 });
 public bool PrepareNavigatorSelect()
 {
  if(Document?.Dirty==true) {RequestEntry(true);return false;}
  var pair=_store.Read(Row().ModuleId);
  if(Document?.Saved.ModuleId!=pair.ModuleId) ShowDocument(pair);
  EditorIsSpsSub=false;EditorFileKind=ProgramFileKind.Source;RefreshEditorFromDocument();return true;
 }
 private void RequestEntry(bool selected)
 {
  NavigatorGate(false);var row=Row();var kind=selected?ProgramFileKind.Source:NavigatorSelection?.Kind??ProgramFileKind.Source;
  _entryTarget=()=>_store.Read(row.ModuleId);_entryKind=kind==ProgramFileKind.Module?ProgramFileKind.Source:kind;_entrySelect=selected;
  _operationContext=_runtime.CaptureContext;
  if(Document?.Dirty==true) {NavigatorPopup="Dirty";return;}
  ApplyEntry(DirtyDocumentChoice.Discard);
 }
 private void ApplyEntry(DirtyDocumentChoice choice)
 {
  if(_closingEntry){ApplyClose(choice);return;}
  NavigatorGate(false);var next=ProgramDocumentEntry.Resolve(Document,choice,_store,_entryTarget??throw new InvalidOperationException("No pending entry"));
  if(choice==DirtyDocumentChoice.Cancel) {CancelNavigatorPopup();return;}
  EditorIsSpsSub=false;Document=next;_updating=true;Source=next!.Source;_updating=false;EditorFileKind=_entryKind;EditorSelected=false;CaretLine=1;
  var resumeSelect=_entrySelect;RefreshEditorFromDocument();ReloadModules(next.Saved.ModuleId);CancelNavigatorPopup();Refresh();if(resumeSelect) SelectCommand.Execute(null);else EditorEntryRequested?.Invoke(false);
 }
 private bool _closingEntry;
 public event Action? NavigatorEntryRequested;
 public bool CanClose=>(EditorIsSpsSub || Document!=null)
  && _runtime.Fresh && _runtime.Facts is {} f
  && (EditorIsSpsSub || f.GetProperty("loaded").ValueKind==System.Text.Json.JsonValueKind.Null)
  && f.GetProperty("execution_state").GetString()=="IDLE"
  && !f.GetProperty("worker_active").GetBoolean()
  && !f.GetProperty("jog_moving").GetBoolean()
  && !f.GetProperty("virtual_enable").GetBoolean()
  && !FormOpen && !ResetPending && !NavigatorPopupOpen;
 [RelayCommand(CanExecute=nameof(CanClose))] private void Close()=>Guard(()=>
 {
  if(!CanClose)return;
  if(EditorIsSpsSub)
  {
   EditorIsSpsSub=false;SpsValidationError="";
   RefreshEditorFromDocument();Notice="Closed SPS.SUB editor.";
   NavigatorEntryRequested?.Invoke();return;
  }
  NavigatorGate(false);_operationContext=_runtime.CaptureContext;_closingEntry=true;
  if(Document!.Dirty){NavigatorPopup="Dirty";return;}ApplyClose(DirtyDocumentChoice.Discard);
 });
 private void ApplyClose(DirtyDocumentChoice choice)
 {
  NavigatorGate(false);
  if(choice==DirtyDocumentChoice.Cancel){_closingEntry=false;CancelNavigatorPopup();return;}
  if(_runtime.Facts!.Value.GetProperty("loaded").ValueKind!=System.Text.Json.JsonValueKind.Null)
   throw new InvalidOperationException("Deselect before Close");
  if(choice==DirtyDocumentChoice.Save)SaveNavigatorDocument();
  Document=null;_updating=true;Source="";_updating=false;
  EditorSelected=false;_closingEntry=false;CancelNavigatorPopup();
  RefreshEditorFromDocument();
  Notice="Module closed. Saved pair retained; no Deselect/Start sent.";
  NavigatorEntryRequested?.Invoke();
 }
 [RelayCommand] private void ResolveDirty(string choice)=>Guard(()=>ApplyEntry(Enum.Parse<DirtyDocumentChoice>(choice)));
 public void SaveNavigatorDocument()
 {
  NavigatorGate();if(Document is not {} d) return;ProgramEditPolicy.RequireWritable(d.Saved);d.Save(_store);ReloadModules(d.Saved.ModuleId);RefreshEditorFromDocument();Notice="Saved pair. Loaded revision unchanged; explicit Select required.";
 }
}
