using System.Globalization;
using System.Windows;

namespace RelaySim.App;

public partial class App : Application
{
    protected override void OnStartup(StartupEventArgs e)
    {
        // Dot decimal separator everywhere (UI, event texts, typed coordinates, CSV) so values
        // read the same on Turkish and English Windows installations.
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;
        base.OnStartup(e);
    }
}
