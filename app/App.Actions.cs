// IPC calls to ardumorph/app.py, HUD telemetry readout, and toolbar command handlers.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Platform.Storage;
using Avalonia.Threading;

namespace ArduMorph;

public partial class MainView
{
    bool factsIsError;

    static string Capitalize(string s) => s.Length == 0 ? s : char.ToUpperInvariant(s[0]) + s[1..];

    void ShowBanner(string? text, bool isError)
    {
        factsIsError = isError;
        factsBanner.IsVisible = !string.IsNullOrWhiteSpace(text);
        facts.Text = text ?? "";
        factsBanner.Background = isError ? UiTheme.ErrBg(darkMode) : UiTheme.WarnBg(darkMode);
        facts.Foreground = isError ? UiTheme.ErrFg(darkMode) : UiTheme.WarnFg(darkMode);
    }

    async Task<(JsonNode? Result, string? Error)> Call(string name, JsonNode?[] arguments, byte[]? log = null, CancellationToken stop = default)
    {
        var reply = JsonNode.Parse(await App.Tuner(name, new JsonArray(arguments).ToJsonString(), log, x => Dispatcher.UIThread.Post(() => bar.Value = x), stop))!;
        return (reply["result"], reply["details"] is { } details ? $"{reply["error"]}\n{details}" : (string?)reply["error"]);
    }

    async Task<(JsonNode? Result, string? Error)> Long(string name, JsonNode?[] arguments, bool steps = true, byte[]? log = null)
    {
        if (!tune.IsEnabled) return (null, "Wait until the current operation ends.");
        tune.IsEnabled = false;
        outputDrawer.IsVisible = true;
        bar.IsVisible = true;
        bar.IsIndeterminate = !steps;
        bar.Value = 0;
        stop.IsVisible = Desktop;
        tune.IsVisible = !Desktop;  // Stop takes the place of the tune button, so the toolbar keeps its width
        try { return await Call(name, arguments, log, stopping.Token); }
        finally
        {
            var old = stopping;
            stopping = new CancellationTokenSource();
            old.Dispose();
            tune.IsEnabled = true;
            bar.IsVisible = stop.IsVisible = false;
            tune.IsVisible = true;
        }
    }

    async Task Check()
    {
        var mine = ++round;
        var cts = new CancellationTokenSource();
        var prev = Interlocked.Exchange(ref checkCts, cts);
        if (prev != null)
            try { prev.Cancel(); } catch (ObjectDisposedException) { }
        try
        {
            var token = cts.Token;
            var (d, error) = Read();
            var (c, problem) = d == null ? (null, error) : await Call("check", [d], stop: token);
            if (mine != round || token.IsCancellationRequested) return;
            shownWings = d?["wings"] as JsonArray;
            if (c == null)
            {
                hudText.Text = Frames[FrameIdx].Class == -2 ? "Fixed-wing plane" : "Hover throttle —, thrust/weight —";
                ShowBanner(problem, isError: true);
                if (!Custom && !explicitMotors) Draw([], 0.254, false, false);
                return;
            }
            if (Frames[FrameIdx].Class == -2)  // no lift rotors: no hover throttle or thrust/weight
                hudText.Text = AsDouble(Get(d!, "aero.cruise_ms")) is double cruise ? $"Fixed-wing plane, cruise {cruise:0.#} m/s" : "Fixed-wing plane";
            else
            {
                double[] hover = [.. c["hover"]!.AsArray().Select(x => (double)x!)], lift = [.. c["thrust_to_weight"]!.AsArray().Select(x => (double)x!)];
                var hoverStr = Math.Abs(hover[0] - hover[1]) < 0.005 ? $"{hover[0]:0%}" : $"{hover[0]:0%}–{hover[1]:0%}";
                var twrStr = Math.Abs(lift[0] - lift[1]) < 0.05 ? $"{lift[0]:0.0}×" : $"{lift[1]:0.0}–{lift[0]:0.0}×";
                hudText.Text = $"Hover throttle {hoverStr}, thrust/weight {twrStr}";
            }
            var warnings = c["warnings"]!.AsArray().Select(w => $"Warning: {w}").ToArray();
            ShowBanner(warnings.Length > 0 ? string.Join("\n", warnings) : null, isError: false);
            for (var i = 0; i < Fields.Length; i++)
                if (Fields[i].Size == 1)
                    boxes[i][0].PlaceholderText = c["estimated"]?[Fields[i].Path] is JsonNode v
                        ? Show(double.Parse(((double)v * Fields[i].Scale).ToString("G2", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture))
                        : null;
            Draw(Motors(c), (double)c["prop_m"]!, false, (bool)c["lua_mixer"]!);
        }
        finally
        {
            Interlocked.CompareExchange(ref checkCts, null, cts);
            cts.Dispose();
        }
    }

    static MotorGeom[] Motors(JsonNode c) =>
        [.. c["motors"]!.AsArray().Select((n, idx) =>
        {
            var ax = n!["axis"] as JsonArray;
            return new MotorGeom(
                (double)n["x"]!, (double)n["y"]!, AsDouble(n["z"]) ?? 0.0,
                (string?)n["spin"] == "cw",
                ax is { Count: 3 } ? AsDouble(ax[0]) ?? 0.0 : 0.0,
                ax is { Count: 3 } ? AsDouble(ax[1]) ?? 0.0 : 0.0,
                ax is { Count: 3 } ? AsDouble(ax[2]) ?? -1.0 : -1.0,
                (int)(AsDouble(n["number"]) ?? (idx + 1)),
                (string?)n["test_letter"] ?? "");
        })];

    async Task Tune()
    {
        var (d, error) = Read();
        if (d == null) { outputDrawer.IsVisible = true; result.Text = error; return; }
        var wing = d["wings"] != null;
        var cls = Frames[FrameIdx].Class;
        var isHeli = cls is 6 or 11;
        var isPlane = cls == -2;
        var hasMultirotorMotors = !isHeli && !isPlane;
        var canCalibrate = hasMultirotorMotors && cls is not (8 or 9 or 10);
        var isTiltrotor = string.Equals((string?)Get(d, "vtol.type"), "tiltrotor", StringComparison.Ordinal);
        var first = firstFlight.IsChecked == true;
        var mine = edits;
        files.Children.Clear();
        marginLine.IsVisible = false;
        outputDrawer.IsVisible = true;
        result.Text = "Computing tune…";
        var (r, problem) = await Long("tune", [d, JsonValue.Create(first), model == null ? null : JsonValue.Create(model)], true);
        if (mine != edits) problem = "Airframe changed during tuning. Run tune again.";
        if (r == null || mine != edits) { outputDrawer.IsVisible = true; result.Text = problem; return; }  // an edit closed the drawer

        var minPm = r["phase_margin"]!.AsArray().Min(x => (double)x!);
        var minGm = r["gain_margin"]!.AsArray().Min(x => (double)x!);
        var factor = (double?)r["factor"] ?? 1.0;
        // one fact on each line: the margins at each mass, between the masses, the disturbance check (the headline has the bandwidth)
        var margins = new List<string> { $"Phase margin {minPm:0}° (limit 45°), gain margin {minGm:0.0} dB (limit 6 dB)" };
        if (r["cross_phase_margin"] is JsonArray cpm && r["cross_gain_margin"] is JsonArray cgm)
            margins.Add($"Gains of one mass at the other: {cpm.Min(x => (double)x!):0}° (limit 25°), {cgm.Min(x => (double)x!):0.0} dB (limit 3 dB)");
        marginWarn = r["disturbance"] != null;
        if (marginWarn) margins.Add("Disturbance check failed: read the report");
        marginLine.Foreground = marginWarn ? UiTheme.WarnFg(darkMode) : UiTheme.OkFg(darkMode);
        marginLine.Text = string.Join("\n", margins);
        marginLine.IsVisible = true;

        var outFiles = r["files"]!.AsObject();
        var hasLua = outFiles.ContainsKey("ardumorph.lua");
        var headline = Capitalize(isHeli
            ? "ArduCopter-Heli 4.7 " + (factor < 0.999 ? $"first-flight tune (bandwidth ×{factor:0.00})." : "full-bandwidth tune ready.")
            : (wing ? "ArduPlane 4.7 " : "") + (factor < 0.999
                ? (wing && VtolKind() == null ? $"first-flight tune (hover bandwidth ×{factor:0.00})." : $"first-flight tune (bandwidth ×{factor:0.00}).")
                : Get(d, "motor.tau_s") != null ? "final calibrated tune." : "full-bandwidth tune ready."));
        var hasSurfaces = d["surfaces"] is JsonArray { Count: > 0 };
        var benchExtra = hasSurfaces && isTiltrotor
            ? " Also verify control-surface directions/throws and tilt-servo directions on the bench."
            : hasSurfaces
                ? " Also verify control-surface directions and throws on the bench."
                : isTiltrotor
                    ? " Also verify tilt-servo directions on the bench."
                    : "";
        var disturbance = r["disturbance"] is JsonObject dist
            ? (bool)dist["ground"]!
                ? "Warning: in the large-disturbance check the tune touches the ground. Do not fly it; read the report."
                : $"Warning: the tune fails the large-disturbance check (attitude error {(double)dist["error"]!:0.0}° of {(double)dist["limit"]!:0.0}°, hard stop {(double)dist["dash"]!:0.0}° of {(double)dist["dash_limit"]!:0.0}°). Read the report before flight."
            : null;
        var step3 = hasLua ? "3." : "2.";
        var step4 = hasLua ? "4." : "3.";
        string?[] lines = isHeli
            ? [
                headline,
                (bool)r["maiden"]! ? "Warning: outside surrogate training range; verify hover carefully." : null,
                "1. Remove main and tail blades (or disconnect motor). Flash arducopter-heli 4.7, then load ardumorph.param in Mission Planner (Config → Full Parameter List → Load from file → Write Params).",
                hasLua ? "2. Copy ardumorph.lua to APM/scripts on the SD card, reboot, and confirm \"ArduMorph adapter loaded\"." : null,
                $"{step3} Bench-verify swashplate cyclic/collective directions, pitch range, tail rotor direction, and head-speed governor blades-off before spool-up.",
                $"{step4} Hover cautiously; hover log calibration (.bin) is not supported for helicopters.",
            ]
            : [
                headline,
                (bool)r["maiden"]! ? "Warning: outside surrogate training range; verify hover carefully." : null,
                disturbance,
                "1. Remove propellers. Load ardumorph.param in Mission Planner (Config → Full Parameter List → Load from file → Write Params)."
                    + (wing && hasMultirotorMotors ? (isTiltrotor
                        ? " Reboot after Q_ENABLE = 1, load and write again, then reboot once more after Q_TILT_ENABLE = 1 and write a final time."
                        : " Reboot, then load and write once more after Q_ENABLE = 1.") : ""),
                hasLua ? "2. Copy ardumorph.lua to APM/scripts on the SD card, reboot, and confirm \"ArduMorph adapter loaded\"."
                    + ((bool)r["lua_mixer"]! ? " Required for custom mixing." : "") : null,
                isPlane
                    ? $"{step3} Verify control-surface directions and throws on the bench before maiden."
                    : $"{step3} Run Motor Test (Setup → Optional Hardware) and verify each letter and spin direction.{benchExtra}",
                isPlane ? null :
                    wing ? $"{step4} Fly with care (see docs/wing.md)." :
                    first && canCalibrate ? $"{step4} Hover 30 s (minimum 25 s airborne) in AltHold (no payload) with 4 quick roll/pitch/yaw inputs, then click Calibrate .bin." :
                    !canCalibrate ? $"{step4} Bench-verify vane/tilt servo directions before maiden, then fly with care." :
                    $"{step4} Fly with care.",
            ];
        lastSummary = string.Join("\n", lines.Where(s => s != null));
        lastReport = (string?)outFiles["report.md"];
        showingReport = false;
        result.Text = lastSummary;

        if (Desktop)
        {
            var allBtn = UiTheme.ToolButton("Export all…", () => Safe(() => ExportAll(outFiles)));
            allBtn.Margin = new Thickness(0, 0, 8, 8);
            files.Children.Add(allBtn);
        }
        if (!string.IsNullOrWhiteSpace(lastReport))
        {
            Button? reportBtn = null;
            reportBtn = UiTheme.ToolButton("View report", () =>
            {
                showingReport = !showingReport;
                result.Text = showingReport ? lastReport : lastSummary;
                if (reportBtn != null) reportBtn.Content = showingReport ? "Hide report" : "View report";
                return Task.CompletedTask;
            });
            reportBtn.Margin = new Thickness(0, 0, 8, 8);
            files.Children.Add(reportBtn);
        }
        foreach (var (name, text) in outFiles)
        {
            var btn = UiTheme.ToolButton($"Save {name}", () => Safe(() => SaveText(name, (string)text!)));
            btn.Margin = new Thickness(0, 0, 8, 8);
            files.Children.Add(btn);
        }
        Draw(Motors(r), (double)r["prop_m"]!, true, (bool)r["lua_mixer"]!);
    }

    async Task ExportAll(JsonObject outFiles)
    {
        var folders = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFolderPickerAsync(new() { Title = "Export ArduMorph files", AllowMultiple = false });
        if (folders.Count == 0 || folders[0].TryGetLocalPath() is not string dir) return;
        Directory.CreateDirectory(dir);
        foreach (var (name, text) in outFiles)
            await File.WriteAllTextAsync(Path.Combine(dir, name), (string)text!);
        result.Text = $"Exported {outFiles.Count} files to {dir}\n\n{lastSummary}";
        showingReport = false;  // the text is the summary again
        foreach (var b in files.Children.OfType<Button>().Where(b => (b.Content as string) == "Hide report")) b.Content = "View report";
    }

    async Task Log()
    {
        if (!tune.IsEnabled) { outputDrawer.IsVisible = true; result.Text = "Wait until the current operation ends."; return; }
        var (d, error) = Read();
        var picked = d == null ? [] : await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("Flight log") { Patterns = ["*.bin", "*.BIN"] }] });
        if (d == null || picked.Count == 0) { if (error != null) { outputDrawer.IsVisible = true; result.Text = error; } return; }
        outputDrawer.IsVisible = true;
        var mine = edits;
        (JsonNode? r, string? problem) reply;
        if (Desktop && picked[0].TryGetLocalPath() is string localPath && File.Exists(localPath))
        {
            result.Text = "Analyzing flight log…";
            reply = await Long("calibrate", [d, JsonValue.Create(localPath)], steps: false);
        }
        else
        {
            var props = await picked[0].GetBasicPropertiesAsync();
            if (props.Size > 80UL * 1024 * 1024)
            {
                result.Text = "This flight log is larger than 80 MB. Use the Desktop app or CLI (`ardumorph calibrate`) to avoid browser memory limits.";
                return;
            }
            await using var stream = await picked[0].OpenReadAsync();
            using var bytes = new MemoryStream();
            await stream.CopyToAsync(bytes);
            result.Text = "Analyzing flight log…";
            reply = await Long("calibrate", [d], steps: false, log: bytes.ToArray());
        }
        var (r, problem) = reply;
        if (mine != edits) problem = "Airframe changed during calibration. Open the log again.";
        if (r == null || mine != edits) { outputDrawer.IsVisible = true; result.Text = problem; return; }  // an edit closed the drawer
        Load(r["spec"]!.DeepClone().AsObject());
        outputDrawer.IsVisible = true;
        static string Change(double x, string more, string less) => Math.Abs(x - 1) < 0.03 ? "as expected" : $"{Math.Abs(x - 1):0%} {(x > 1 ? more : less)}";
        var ka = r["response"]!.AsArray().Select(x => (double)x!).ToArray();
        var warnLines = (r["warnings"] as JsonArray)?.Select(w => $"Warning: {w}").ToArray() ?? [];
        var summary = $"Calibration: hover throttle {(double)r["hover"]![1]!:0%} (expected {(double)r["hover"]![0]!:0%}).\n"
                      + $"Response: roll {Change(ka[0], "higher", "lower")}, pitch {Change(ka[1], "higher", "lower")}, yaw {Change(ka[2], "higher", "lower")}.\n"
                      + $"Motor lag: {Change((double)r["motor_lag"]!, "slower", "faster")}.\nClick Final tune.";
        result.Text = warnLines.Length > 0 ? summary + "\n" + string.Join("\n", warnLines) : summary;
    }

    async Task Train()
    {
        var count = Number(vehicles.Text);
        var start = Number(seed.Text);
        if (count is not (>= 10 and <= 100000) || count % 1 != 0 || start is null || start % 1 != 0)
        {
            trained.Text = "Enter an integer vehicle count (10–100000) and integer seed.";
            return;
        }
        var file = await TopLevel.GetTopLevel(this)!.StorageProvider.SaveFilePickerAsync(new() { SuggestedFileName = "surrogate.npz", DefaultExtension = "npz" });
        if (file?.TryGetLocalPath() is not string path) return;
        trained.Text = "Training surrogate model…";
        var (r, problem) = await Long("train", [JsonValue.Create((int)count), JsonValue.Create((int)start), JsonValue.Create(path)]);
        if (r == null) { trained.Text = problem; return; }
        model = (string)r["path"]!;
        trained.Text = $"Active model: {model}";
    }

    async Task UseModel()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("ArduMorph model") { Patterns = ["*.npz"] }] });
        if (picked.Count == 0 || picked[0].TryGetLocalPath() is not string path) return;
        model = path;
        trained.Text = $"Active model: {path}";
    }

    async Task Open()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("ArduMorph drone") { Patterns = ["*.toml"] }] });
        if (picked.Count == 0) return;
        await using var stream = await picked[0].OpenReadAsync();
        var (d, error) = await Call("read", [JsonValue.Create(await new StreamReader(stream).ReadToEndAsync())]);
        if (d == null) ShowBanner(error, isError: true);
        else Load(d.DeepClone().AsObject());
    }

    async Task Save()
    {
        var (d, error) = Read();
        var (text, problem) = d == null ? (null, error) : await Call("write", [d]);
        if (text == null) ShowBanner(problem, isError: true);
        else await SaveText($"{(string?)spec["name"] ?? "my-drone"}.toml", (string)text!);
    }

    async Task SaveText(string name, string text)
    {
        var file = await TopLevel.GetTopLevel(this)!.StorageProvider.SaveFilePickerAsync(new() { SuggestedFileName = name });
        if (file == null) return;
        await using var stream = await file.OpenWriteAsync();
        await using var writer = new StreamWriter(stream);
        await writer.WriteAsync(text);
    }
}
