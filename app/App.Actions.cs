// IPC calls to ardumorph/app.py, HUD telemetry readout, and toolbar command handlers.
using System;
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
    void ShowBanner(string? text, bool isError)
    {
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

    async Task<(JsonNode? Result, string? Error)> Long(string name, JsonNode?[] arguments, bool steps = true)
    {
        if (!tune.IsEnabled) return (null, "Wait until the current operation ends.");
        tune.IsEnabled = false;
        outputDrawer.IsVisible = true;
        bar.IsVisible = true;
        bar.IsIndeterminate = !steps;
        bar.Value = 0;
        stop.IsVisible = Desktop;
        try { return await Call(name, arguments, null, stopping.Token); }
        finally
        {
            stopping = new CancellationTokenSource();
            tune.IsEnabled = true;
            bar.IsVisible = stop.IsVisible = false;
        }
    }

    async Task Check()
    {
        var mine = ++round;
        var (d, error) = Read();
        var (c, problem) = d == null ? (null, error) : await Call("check", [d]);
        if (mine != round) return;
        shownWings = d?["wings"] as JsonArray;
        if (c == null)
        {
            hudText.Text = "HOVER —   ·   TWR —";
            ShowBanner(problem, isError: true);
            if (!Custom) Draw([], 0.254, false, false);
            return;
        }
        double[] hover = [.. c["hover"]!.AsArray().Select(x => (double)x!)], lift = [.. c["thrust_to_weight"]!.AsArray().Select(x => (double)x!)];
        var hoverStr = Math.Abs(hover[0] - hover[1]) < 0.005 ? $"{hover[0]:0%}" : $"{hover[0]:0%}–{hover[1]:0%}";
        var twrStr = Math.Abs(lift[0] - lift[1]) < 0.05 ? $"{lift[0]:0.0}×" : $"{lift[1]:0.0}–{lift[0]:0.0}×";
        hudText.Text = $"HOVER {hoverStr}   ·   TWR {twrStr}";
        var warnings = c["warnings"]!.AsArray().Select(w => $"Warning: {w}").ToArray();
        ShowBanner(warnings.Length > 0 ? string.Join("\n", warnings) : null, isError: false);
        for (var i = 0; i < Fields.Length; i++)
            if (Fields[i].Size == 1)
                boxes[i][0].PlaceholderText = c["estimated"]?[Fields[i].Path] is JsonNode v
                    ? Show(double.Parse(((double)v * Fields[i].Scale).ToString("G2", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture))
                    : null;
        tune.Content = (bool)c["wing"]! ? "Tune" : Get(d!, "motor.tau_s") == null ? "First-Flight Tune" : "Final Tune";
        Draw(Motors(c), (double)c["prop_m"]!, false, (bool)c["lua_mixer"]!);
    }

    static ShownMotor[] Motors(JsonNode c)
    {
        var defProp = (double)c["prop_m"]!;
        return [.. c["motors"]!.AsArray().Select(n => new ShownMotor(
            (double)n!["x"]!, (double)n["y"]!, (double?)n["z"] ?? 0,
            (double?)n["ax"] ?? 0, (double?)n["ay"] ?? 0, (double?)n["az"] ?? -1,
            (string?)n["spin"] == "cw", (double?)n["prop_m"] ?? defProp))];
    }

    async Task Tune()
    {
        var (d, error) = Read();
        if (d == null) { outputDrawer.IsVisible = true; result.Text = error; return; }
        var wing = d["wings"] != null;
        var first = Get(d, "motor.tau_s") == null;
        var mine = edits;
        files.Children.Clear();
        marginLine.IsVisible = false;
        outputDrawer.IsVisible = true;
        result.Text = "Computing tune…";
        var (r, problem) = await Long("tune", [d, JsonValue.Create(first), model == null ? null : JsonValue.Create(model)], true);
        if (mine != edits) problem = "Airframe changed during tuning. Run tune again.";
        if (r == null || mine != edits) { result.Text = problem; return; }

        var minPm = r["phase_margin"]!.AsArray().Min(x => (double)x!);
        var minGm = r["gain_margin"]!.AsArray().Min(x => (double)x!);
        marginLine.Text = $"PM {minPm:0}° (≥ 45°)   ·   GM {minGm:0.0} dB (≥ 6 dB)";
        marginLine.IsVisible = true;

        string?[] lines =
        [
            wing ? "ArduPlane 4.7 tune ready." : first ? "First-flight tune (extra margin for spec tolerances)." : "Final calibrated tune.",
            (bool)r["maiden"]! ? "Warning: outside surrogate training range; verify hover carefully." : null,
            "1. Remove propellers. Load ardumorph.param in Mission Planner (Config → Full Parameter List → Load from file → Write Params)."
                + (wing ? " Reboot, then load and write once more after Q_ENABLE = 1." : ""),
            "2. Copy ardumorph.lua to APM/scripts on the SD card, reboot, and confirm \"ArduMorph adapter loaded\"."
                + ((bool)r["lua_mixer"]! ? " Required for custom mixing." : ""),
            "3. Run Motor Test (Setup → Optional Hardware) and verify each letter and spin direction.",
            wing ? "4. Fly with care (see docs/wing.md)." : first ? "4. Hover 15 s in AltHold (no payload) with 4 quick roll/pitch/yaw inputs, then click Calibrate .bin." : "4. Fly with care.",
        ];
        result.Text = string.Join("\n", lines.Where(s => s != null));
        foreach (var (name, text) in r["files"]!.AsObject())
        {
            var btn = UiTheme.ToolButton($"Save {name}", () => Safe(() => SaveText(name, (string)text!)));
            btn.Margin = new Thickness(0, 0, 6, 4);
            files.Children.Add(btn);
        }
        Draw(Motors(r), (double)r["prop_m"]!, true, (bool)r["lua_mixer"]!);
    }

    async Task Log()
    {
        if (!tune.IsEnabled) { outputDrawer.IsVisible = true; result.Text = "Wait until the current operation ends."; return; }
        var (d, error) = Read();
        var picked = d == null ? [] : await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("Flight log") { Patterns = ["*.bin", "*.BIN"] }] });
        if (d == null || picked.Count == 0) { if (error != null) { outputDrawer.IsVisible = true; result.Text = error; } return; }
        await using var stream = await picked[0].OpenReadAsync();
        using var bytes = new MemoryStream();
        await stream.CopyToAsync(bytes);
        outputDrawer.IsVisible = true;
        result.Text = "Analyzing flight log…";
        var mine = edits;
        var (r, problem) = await Call("calibrate", [d], bytes.ToArray());
        if (mine != edits) problem = "Airframe changed during calibration. Open the log again.";
        if (r == null || mine != edits) { result.Text = problem; return; }
        Load(r["spec"]!.DeepClone().AsObject());
        outputDrawer.IsVisible = true;
        static string Change(double x, string more, string less) => Math.Abs(x - 1) < 0.03 ? "as expected" : $"{Math.Abs(x - 1):0%} {(x > 1 ? more : less)}";
        var ka = r["response"]!.AsArray().Select(x => (double)x!).ToArray();
        result.Text = $"Calibration: hover {(double)r["hover"]![1]!:0%} (expected {(double)r["hover"]![0]!:0%}) · "
                      + $"roll {Change(ka[0], "higher", "lower")}, pitch {Change(ka[1], "higher", "lower")}, yaw {Change(ka[2], "higher", "lower")} · "
                      + $"motors {Change((double)r["motor_lag"]!, "slower", "faster")}. Click Final Tune.";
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
