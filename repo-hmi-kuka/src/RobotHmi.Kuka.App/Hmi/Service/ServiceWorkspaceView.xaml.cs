using System.ComponentModel;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace RobotController.UI.Hmi.Service;

public partial class ServiceWorkspaceView : UserControl
{
    private ServiceWorkspaceViewModel? _subscribed;
    public ServiceWorkspaceView(){InitializeComponent();DataContextChanged+=OnContextChanged;}
    private ServiceWorkspaceViewModel? Model=>DataContext as ServiceWorkspaceViewModel;
    private void Subscribe()
    {
        if(ReferenceEquals(Model,_subscribed))return;
        if(_subscribed!=null)_subscribed.PropertyChanged-=OnModelChanged;
        _subscribed=Model;
        if(_subscribed!=null)_subscribed.PropertyChanged+=OnModelChanged;
        ClearSecrets();
    }
    private void OnContextChanged(object sender,DependencyPropertyChangedEventArgs e)=>Subscribe();
    private void OnLoaded(object sender,RoutedEventArgs e)=>Subscribe();
    private void OnUnloaded(object sender,RoutedEventArgs e)
    {ClearSecrets();if(_subscribed!=null)_subscribed.PropertyChanged-=OnModelChanged;_subscribed=null;}
    private void OnModelChanged(object? sender,PropertyChangedEventArgs e)
    {if(e.PropertyName is nameof(ServiceWorkspaceViewModel.Dialog) or nameof(ServiceWorkspaceViewModel.Page) or nameof(ServiceWorkspaceViewModel.TransientInputRevision))ClearSecrets();}
    private void ClearSecrets()
    {SetupPassword.Clear();SetupRepeat.Clear();LoginPassword.Clear();OldPassword.Clear();NewPassword.Clear();RepeatPassword.Clear();}
    private void SubmitSetup(object sender,RoutedEventArgs e)
    {using var p=SetupPassword.SecurePassword;using var r=SetupRepeat.SecurePassword;try{Model?.SetupSimCredential(p,r);}finally{ClearSecrets();}}
    private void SubmitLogin(object sender,RoutedEventArgs e)
    {using var p=LoginPassword.SecurePassword;try{Model?.SubmitLogin(p);}finally{ClearSecrets();}}
    private void SubmitPassword(object sender,RoutedEventArgs e)
    {using var old=OldPassword.SecurePassword;using var next=NewPassword.SecurePassword;using var repeat=RepeatPassword.SecurePassword;try{Model?.SubmitPasswordChange(old,next,repeat);}finally{ClearSecrets();}}
    private void OnActivity(object sender,InputEventArgs e)=>Model?.ActivityCommand.Execute(null);
}
