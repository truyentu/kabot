namespace RobotController.UI.Hmi.Workspace;

public sealed partial class WorkspaceViewModel
{
    public string Title=>SelectedVariant switch {WorkspaceVariant.Cartesian=>"Workspace monitoring · Configuration",WorkspaceVariant.AxisSpecific=>"Workspace monitoring · Axis-specific",WorkspaceVariant.Signals=>"Workspace signals",_=>"Point coordinate correction limit"};
    public string FieldAccessReason=>CanEditFields?"Local draft · values require Validate and explicit Save":IsEditing?DisabledReason:"Draft controls locked · choose Edit to create a local draft. "+DisabledReason;
    public string DraftHeading=>IsEditing?"Local draft · not confirmed":"Draft controls locked · confirmed values below";
    public string[] SignalWorkspaceTypes {get;}=["CARTESIAN","AXIS_SPECIFIC"];
}
