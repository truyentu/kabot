using System.Runtime.ExceptionServices;
using System.Windows.Threading;

namespace RobotController.Tests.Hmi;

/// <summary>
/// Provides a single persistent STA UI Dispatcher thread for WPF / HelixToolkit 3D visual tests,
/// matching real WPF's single-UI-thread process model so static 3D resources keep consistent thread affinity.
/// </summary>
internal static class HmiStaTestRunner
{
    private static readonly Lazy<Dispatcher> SharedDispatcher = new(StartStaDispatcher, LazyThreadSafetyMode.ExecutionAndPublication);

    private static Dispatcher StartStaDispatcher()
    {
        Dispatcher? captured = null;
        using var ready = new ManualResetEventSlim(false);
        var thread = new Thread(() =>
        {
            captured = Dispatcher.CurrentDispatcher;
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(captured));
            ready.Set();
            Dispatcher.Run();
        })
        {
            IsBackground = true,
            Name = "HmiSharedStaTestDispatcher"
        };
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        ready.Wait();
        return captured!;
    }

    public static void Run(Action action)
    {
        Exception? failure = null;
        var op = SharedDispatcher.Value.InvokeAsync(() =>
        {
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(SharedDispatcher.Value));
            try { action(); }
            catch (Exception ex) { failure = ex; }
        });
        Assert.True(op.Task.Wait(TimeSpan.FromSeconds(60)), "Shared STA test operation timed out");
        if (failure != null)
            ExceptionDispatchInfo.Capture(failure).Throw();
    }

    public static async Task RunAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        _ = SharedDispatcher.Value.InvokeAsync(async () =>
        {
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(SharedDispatcher.Value));
            try
            {
                await action();
                tcs.TrySetResult();
            }
            catch (Exception ex)
            {
                tcs.TrySetException(ex);
            }
        });
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(60));
        await tcs.Task.WaitAsync(cts.Token);
    }
}
