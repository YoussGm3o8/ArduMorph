// Desktop build: the tuner is the ardumorph Python package, managed by DesktopTuner.
using System;
using Avalonia;

namespace ArduMorph;

static class Program
{
    [STAThread]
    static void Main(string[] args)
    {
        App.Tuner = DesktopTuner.Run;
        AppBuilder.Configure<App>().UsePlatformDetect().StartWithClassicDesktopLifetime(args);
    }
}
