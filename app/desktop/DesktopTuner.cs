// Desktop Python bridge: discovers the Python interpreter, manages a warm worker for fast checks,
// and spawns isolated processes for long-running tune, calibrate, and train operations.
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;

namespace ArduMorph;

internal static class DesktopTuner
{
    static readonly SemaphoreSlim WorkerLock = new(1, 1);
    static Process? worker;
    static StringBuilder workerStderr = new();
    static bool workerExitHooked;

    internal static TimeSpan WorkerTimeout = TimeSpan.FromSeconds(10);
    internal static Func<ProcessStartInfo> WorkerStartInfoFactory = DefaultWorkerStartInfo;

    static ProcessStartInfo DefaultWorkerStartInfo() => new(ResolvePython(), ["-m", "ardumorph.app", "--serve"])
    {
        RedirectStandardInput = true,
        RedirectStandardOutput = true,
        RedirectStandardError = true,
        CreateNoWindow = true,
    };

    internal static string ResolvePython(string? envOverride = null, string? cwd = null, string? baseDir = null)
    {
        var configured = envOverride ?? Environment.GetEnvironmentVariable("ARDUMORPH_PYTHON");
        if (!string.IsNullOrWhiteSpace(configured)) return configured;
        var beside = baseDir ?? AppContext.BaseDirectory;  // the download has its own Python (bench/bundle.py)
        var bundled = OperatingSystem.IsWindows() ? Path.Combine(beside, "python", "python.exe") : Path.Combine(beside, "python", "bin", "python3");
        if (File.Exists(bundled)) return bundled;
        var rel = OperatingSystem.IsWindows()
            ? Path.Combine(".venv", "Scripts", "python.exe")
            : Path.Combine(".venv", "bin", "python");
        foreach (var start in new[] { cwd ?? Environment.CurrentDirectory, beside })
        {
            if (string.IsNullOrWhiteSpace(start)) continue;
            var dir = new DirectoryInfo(start);
            while (dir != null)
            {
                var candidate = Path.Combine(dir.FullName, rel);
                if (File.Exists(candidate)) return candidate;
                dir = dir.Parent;
            }
        }
        return OperatingSystem.IsWindows() ? "python" : "python3";
    }

    // Short calls go to the warm worker: a new Python process imports numpy and the tuner first (several seconds).
    internal static bool UsesWorker(string name, byte[]? log) => log == null && name is "check" or "read" or "write" or "ports" or "motors" or "parts";

    internal static async Task<string> Run(string name, string arguments, byte[]? log, Action<double> progress, CancellationToken stop)
    {
        if (UsesWorker(name, log))
            return await RunWorker(name, arguments, stop);
        return await RunOnce(name, arguments, log, progress, stop);
    }

    internal static async Task<string> RunWorker(string name, string arguments, CancellationToken stop)
    {
        try
        {
            await WorkerLock.WaitAsync(stop);
        }
        catch (OperationCanceledException)
        {
            return JsonSerializer.Serialize(new { error = "Stopped." });
        }
        try
        {
            if (stop.IsCancellationRequested) return JsonSerializer.Serialize(new { error = "Stopped." });
            var request = JsonSerializer.Serialize(new { name, arguments });
            for (var attempt = 0; attempt < 2; attempt++)
            {
                if (worker == null || worker.HasExited)
                {
                    DisposeWorker();
                    var stderrBuf = new StringBuilder();
                    workerStderr = stderrBuf;
                    var proc = Process.Start(WorkerStartInfoFactory())!;
                    proc.ErrorDataReceived += (_, e) =>
                    {
                        if (e.Data == null) return;
                        lock (stderrBuf)
                            if (stderrBuf.Length < 16384) stderrBuf.AppendLine(e.Data);
                    };
                    proc.BeginErrorReadLine();
                    worker = proc;
                    if (!workerExitHooked)
                    {
                        AppDomain.CurrentDomain.ProcessExit += (_, _) => DisposeWorker();
                        workerExitHooked = true;
                    }
                }
                try
                {
                    // Not linked to stop: a superseded check reads its reply (well under a second) and the warm worker stays.
                    // Only the timeout kills the worker; a kill in the middle of a reply would break the JSON-line framing.
                    using var readCts = new CancellationTokenSource(WorkerTimeout);
                    await worker.StandardInput.WriteLineAsync(request.AsMemory(), readCts.Token);
                    await worker.StandardInput.FlushAsync(readCts.Token);
                    var reply = await worker.StandardOutput.ReadLineAsync(readCts.Token);
                    if (reply != null)
                        return stop.IsCancellationRequested ? JsonSerializer.Serialize(new { error = "Stopped." }) : reply;
                    string err;
                    lock (workerStderr) err = workerStderr.ToString().Trim();
                    DisposeWorker();
                    if (attempt == 1) return Error(err);
                }
                catch (OperationCanceledException)
                {
                    DisposeWorker();
                    if (attempt == 1) return Error($"Python worker timed out after {WorkerTimeout.TotalSeconds:0.#} s.");
                }
                catch (IOException)
                {
                    DisposeWorker();
                    if (attempt == 1) throw;
                }
            }
            return Error("Worker terminated unexpectedly.");
        }
        catch (Exception e)
        {
            DisposeWorker();
            return Error(e.Message);
        }
        finally
        {
            WorkerLock.Release();
        }
    }

    internal static void ResetWorkerForTest() => DisposeWorker();

    static void DisposeWorker()
    {
        var proc = Interlocked.Exchange(ref worker, null);
        if (proc == null) return;
        TryKill(proc);
        proc.Dispose();
    }

    static async Task<string> RunOnce(string name, string arguments, byte[]? log, Action<double> progress, CancellationToken stop)
    {
        var temp = log == null ? null : Path.GetTempFileName();
        try
        {
            if (temp != null)
            {
                await File.WriteAllBytesAsync(temp, log!);
                arguments = new JsonArray([.. JsonNode.Parse(arguments)!.AsArray().Select(x => x?.DeepClone()), temp]).ToJsonString();
            }
            var python = ResolvePython();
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
            // Stop kills the process: the pipe I/O can then throw
            return stop.IsCancellationRequested ? JsonSerializer.Serialize(new { error = "Stopped." }) : Error(e.Message);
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
