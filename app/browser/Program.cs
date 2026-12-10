// Browser build: the tuner is the ardumorph Python package in Pyodide, in a web worker (wwwroot/tuner.js).
using System;
using System.Runtime.InteropServices.JavaScript;
using System.Runtime.Versioning;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Browser;

[assembly: SupportedOSPlatform("browser")]

namespace ArduMorph;

static partial class Program
{
    static async Task Main()
    {
        await JSHost.ImportAsync("tuner", "../tuner.js");
        App.Tuner = (name, arguments, log, progress, _) => Call(name, arguments, log ?? [], progress); // ponytail: no Stop in the browser, the calls are short
        await AppBuilder.Configure<App>().WithInterFont().StartBrowserAppAsync("out");
    }

    [JSImport("call", "tuner")]
    private static partial Task<string> Call(string name, string arguments, [JSMarshalAs<JSType.MemoryView>] ArraySegment<byte> log,
        [JSMarshalAs<JSType.Function<JSType.Number>>] Action<double> progress);
}
