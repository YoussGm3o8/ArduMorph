// IPC calls to ardumorph/app.py and button command handlers (Check, Tune, Log, Train, Open, Save).
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using Avalonia.Controls;
using Avalonia.Platform.Storage;
using Avalonia.Threading;

namespace ArduMorph;

public partial class MainView
{
    async Task<(JsonNode? Result, string? Error)> Call(string name, JsonNode?[] arguments, byte[]? log = null, CancellationToken stop = default)
    {
        var reply = JsonNode.Parse(await App.Tuner(name, new JsonArray(arguments).ToJsonString(), log, x => Dispatcher.UIThread.Post(() => bar.Value = x), stop))!;
        return (reply["result"], reply["details"] is { } details ? $"{reply["error"]}\n{details}" : (string?)reply["error"]);
    }

    async Task<(JsonNode? Result, string? Error)> Long(string name, JsonNode?[] arguments, bool steps = true)
    {
        if (!tune.IsEnabled) return (null, "Wait until the tune or the training ends.");
        tune.IsEnabled = false;
        bar.IsVisible = true;
        bar.IsIndeterminate = !steps;
        bar.Value = 0;
        stop.IsVisible = Desktop;
        try
        {
            return await Call(name, arguments, null, stopping.Token);
        }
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
            facts.Text = problem;
            if (!Custom) Draw([], 0.254, false, false);
            return;
        }
        double[] hover = [.. c["hover"]!.AsArray().Select(x => (double)x!)], lift = [.. c["thrust_to_weight"]!.AsArray().Select(x => (double)x!)];
        facts.Text = $"Hovers at {hover[0]:0%} to {hover[1]:0%} throttle. Full thrust is {lift[1]:0.0} to {lift[0]:0.0} times the weight."
                     + string.Concat(c["warnings"]!.AsArray().Select(w => $"\nWarning: {w}"));
        for (var i = 0; i < Fields.Length; i++)
            if (Fields[i].Size == 1)
                boxes[i][0].PlaceholderText = c["estimated"]?[Fields[i].Path] is JsonNode v ? $"about {Show(double.Parse(((double)v * Fields[i].Scale).ToString("G2", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture))}" : null;
        tune.Content = (bool)c["wing"]! ? "Make the tune" : Get(d!, "motor.tau_s") == null ? "Make the first-flight tune" : "Make the final tune";
        Draw(Motors(c), (double)c["prop_m"]!, false, (bool)c["lua_mixer"]!);
    }

    static (double X, double Y, bool Cw)[] Motors(JsonNode c) => [.. c["motors"]!.AsArray().Select(n => ((double)n!["x"]!, (double)n["y"]!, (string?)n["spin"] == "cw"))];

    async Task Tune()
    {
        var (d, error) = Read();
        if (d == null) { result.Text = error; return; }
        var wing = d["wings"] != null;
        var first = Get(d, "motor.tau_s") == null;
        var mine = edits;
        files.Children.Clear();
        result.Text = "Tuning. This takes a few seconds.";
        var (r, problem) = await Long("tune", [d, JsonValue.Create(first), model == null ? null : JsonValue.Create(model)], true);
        if (mine != edits) problem = "The drone changed during the tune. Make the tune again.";
        if (r == null || mine != edits) { result.Text = problem; return; }
        string?[] lines =
        [
            wing ? "Tune for ArduPlane 4.7." : first ? "First-flight tune. It has extra margin for small parameter errors." : "Final tune, calibrated from your flight log.",
            $"Stability: the smallest phase margin is {r["phase_margin"]!.AsArray().Min(x => (double)x!):0} deg (45 or more), the smallest gain margin is {r["gain_margin"]!.AsArray().Min(x => (double)x!):0.0} dB (6 or more).",
            (bool)r["maiden"]! ? "Warning: this drone is not like the drones that ArduMorph learned from. Be very careful in the first hover." : null,
            "",
            "1. Take the propellers off.",
            "2. In Mission Planner, open Config, Full Parameter List. Click Load from file, select ardumorph.param, then click Write Params."
                + (wing ? " Restart the flight controller, then load and write the file again: the Q_ parameters show only after Q_ENABLE is 1 and a restart." : ""),
            "3. Copy ardumorph.lua to the folder APM/scripts on the SD card." + ((bool)r["lua_mixer"]! ? " This frame cannot fly without it." : ""),
            "4. Restart the flight controller. The message \"ArduMorph adapter loaded\" must show in the Messages tab.",
            "5. Open Setup, Optional Hardware, Motor Test. Each letter must turn the motor that has this letter in the drawing, in its direction.",
            wing ? "6. Fly with care. Refer to docs/wing.md." : first ? "6. Fly. Hover in AltHold for 15 seconds without payload. Move the roll stick quickly from side to side, four times. Do the same with pitch, then yaw. Land." : "6. Fly with care.",
            first ? "7. Click Open flight log and select the newest .bin file from APM/LOGS. ArduMorph then makes the final tune." : null,
        ];
        result.Text = string.Join("\n", lines.Where(s => s != null));
        foreach (var (name, text) in r["files"]!.AsObject())
            files.Children.Add(Button($"Save {name}...", () => SaveText(name, (string)text!)));
        Draw(Motors(r), (double)r["prop_m"]!, true, (bool)r["lua_mixer"]!);
    }

    async Task Log()
    {
        if (!tune.IsEnabled) { result.Text = "Wait until the tune or the training ends."; return; }
        var (d, error) = Read();
        var picked = d == null ? [] : await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("Flight log") { Patterns = ["*.bin", "*.BIN"] }] });
        if (d == null || picked.Count == 0) { result.Text = error ?? result.Text; return; }
        await using var stream = await picked[0].OpenReadAsync();
        using var bytes = new MemoryStream();
        await stream.CopyToAsync(bytes);
        result.Text = "Reading the flight log.";
        var mine = edits;
        var (r, problem) = await Call("calibrate", [d], bytes.ToArray());
        if (mine != edits) problem = "The drone changed while the log was read. Open the flight log again.";
        if (r == null || mine != edits) { result.Text = problem; return; }
        Load(r["spec"]!.DeepClone().AsObject());
        static string Change(double x, string more, string less) => Math.Abs(x - 1) < 0.03 ? "as expected" : $"{Math.Abs(x - 1):0%} {(x > 1 ? more : less)} than expected";
        var ka = r["response"]!.AsArray().Select(x => (double)x!).ToArray();
        result.Text = $"What the flight showed:\nHover throttle {(double)r["hover"]![1]!:0%} (expected {(double)r["hover"]![0]!:0%})\n"
                      + $"Roll response {Change(ka[0], "stronger", "weaker")}\nPitch response {Change(ka[1], "stronger", "weaker")}\nYaw response {Change(ka[2], "stronger", "weaker")}\n"
                      + $"Motors {Change((double)r["motor_lag"]!, "slower", "faster")}\n\nClick Make the final tune.";
    }

    async Task Train()
    {
        var count = Number(vehicles.Text);
        var start = Number(seed.Text);
        if (count is not (>= 10 and <= 100000) || count % 1 != 0 || start is null || start % 1 != 0)
        {
            trained.Text = "Enter a whole number of vehicles (10 to 100000) and a whole seed.";
            return;
        }
        var file = await TopLevel.GetTopLevel(this)!.StorageProvider.SaveFilePickerAsync(new() { SuggestedFileName = "surrogate.npz", DefaultExtension = "npz" });
        if (file?.TryGetLocalPath() is not string path) return;
        trained.Text = "Training. Do not close the app.";
        var (r, problem) = await Long("train", [JsonValue.Create((int)count), JsonValue.Create((int)start), JsonValue.Create(path)]);
        if (r == null) { trained.Text = problem; return; }
        model = (string)r["path"]!;
        trained.Text = $"Trained on {count:0} vehicles. Tunes now use {model}.";
    }

    async Task UseModel()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("ArduMorph model") { Patterns = ["*.npz"] }] });
        if (picked.Count == 0 || picked[0].TryGetLocalPath() is not string path) return;
        model = path;
        trained.Text = $"Tunes now use {path}.";
    }

    async Task Open()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("ArduMorph drone") { Patterns = ["*.toml"] }] });
        if (picked.Count == 0) return;
        await using var stream = await picked[0].OpenReadAsync();
        var (d, error) = await Call("read", [JsonValue.Create(await new StreamReader(stream).ReadToEndAsync())]);
        if (d == null) facts.Text = error;
        else Load(d.DeepClone().AsObject());
    }

    async Task Save()
    {
        var (d, error) = Read();
        var (text, problem) = d == null ? (null, error) : await Call("write", [d]);
        if (text == null) facts.Text = problem;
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
