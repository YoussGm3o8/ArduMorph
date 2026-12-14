// Desktop build: the tuner is the ardumorph Python package, run as a child process.
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using Avalonia;

namespace ArduMorph;

static class Program
{
    [STAThread]
    static void Main(string[] args)
    {
        App.Tuner = Run;
        AppBuilder.Configure<App>().UsePlatformDetect().StartWithClassicDesktopLifetime(args);
    }

    static async Task<string> Run(string name, string arguments, byte[]? log, Action<double> progress, CancellationToken stop)
    {
        var temp = log == null ? null : Path.GetTempFileName();
        try
        {
            if (temp != null)
            {
                await File.WriteAllBytesAsync(temp, log!);
                arguments = new JsonArray([.. JsonNode.Parse(arguments)!.AsArray().Select(x => x?.DeepClone()), temp]).ToJsonString();
            }
            var python = Environment.GetEnvironmentVariable("ARDUMORPH_PYTHON") ?? (OperatingSystem.IsWindows() ? "python" : "python3");
            using var process = Process.Start(new ProcessStartInfo(python, ["-m", "ardumorph.app", name])
                { RedirectStandardInput = true, RedirectStandardOutput = true, RedirectStandardError = true, CreateNoWindow = true })!;
            using var kill = stop.Register(() => TryKill(process));
            EventHandler exit = (_, _) => TryKill(process); // closing the app also ends a training or a tune
            AppDomain.CurrentDomain.ProcessExit += exit;
            string? line, last = null;
            try
            {
                var errors = process.StandardError.ReadToEndAsync();
                await process.StandardInput.WriteAsync(arguments);
                process.StandardInput.Close();
                while ((line = await process.StandardOutput.ReadLineAsync()) != null)
                    if (line.StartsWith("{\"progress\"")) progress((double)JsonNode.Parse(line)!["progress"]!);
                    else last = line;
                await process.WaitForExitAsync();
                if (last == null && !stop.IsCancellationRequested) return Error(await errors);
            }
            finally
            {
                AppDomain.CurrentDomain.ProcessExit -= exit;
            }
            return stop.IsCancellationRequested ? JsonSerializer.Serialize(new { error = "Stopped." }) : last!;
        }
        catch (Exception e)
        {
            return Error(e.Message);
        }
        finally
        {
            if (temp != null)
                try { File.Delete(temp); } catch { }
        }
    }

    static void TryKill(Process process)
    {
        try { if (!process.HasExited) process.Kill(true); } catch { }
    }

    static string Error(string details) => JsonSerializer.Serialize(new
    {
        error = "The tuner did not run. Install Python 3.11 or later and the ardumorph package, or set ARDUMORPH_PYTHON to that Python.", details,
    });
}
