// The Log tab: the results of `ardumorph analyze` for one flight log.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArduMorph;

public partial class MainView
{
    readonly TabItem logTab = Tab("Log");
    readonly StackPanel logPanel = new() { Margin = new Thickness(UiTheme.SpaceLg, UiTheme.SpaceLg, 24, UiTheme.SpaceLg), MaxWidth = Column, HorizontalAlignment = HorizontalAlignment.Left };
    JsonNode? logResult;  // logs.summary of the open log
    string logName = "", logProblem = "";
    const double MinPhase = 45, MinGain = 6;  // the limits of the standard tune

    async Task AnalyzeLog()
    {
        if (await CallWithLog("analyze", []) is var (r, problem, name))
            ShowLog(r, name, problem);
    }

    void ShowLog(JsonNode? r, string name, string? problem = null)
    {
        (logResult, logName, logProblem) = (r, name, r == null ? problem ?? "" : "");
        outputDrawer.IsVisible = false;  // the tab shows the result or the error
        tabs.SelectedItem = logTab;
        RenderLog();
    }

    void RenderLog()
    {
        logPanel.Children.Clear();
        var muted = UiTheme.Muted(darkMode);
        var title = Text(logName == "" ? "Flight log" : logName, size: 16);
        title.FontWeight = FontWeight.Medium;
        title.VerticalAlignment = VerticalAlignment.Center;
        var open = UiTheme.ToolButton("Open log…", () => Safe(AnalyzeLog));
        AutomationProperties.SetName(open, "Open a flight log to analyze");
        open.Margin = new Thickness(UiTheme.SpaceLg, 0, 0, 0);
        Grid.SetColumn(open, 1);
        logPanel.Children.Add(new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto"), Children = { title, open } });
        if (logProblem != "") logPanel.Children.Add(Text(logProblem, UiTheme.ErrFg(darkMode)));
        if (logResult is not { } r)
        {
            if (logProblem == "") logPanel.Children.Add(Text("Open a DataFlash log (.bin) of a flight with the ArduMorph tune. The LOG_BITMASK of the exported file records the necessary messages.", muted));
            return;
        }
        var guard = r["guard"]!.AsArray();
        Section("Oscillation guard", "The gain cuts that ardumorph.lua made in this flight. Each cut stays until the disarm.", logPanel);
        if (guard.Count == 0) logPanel.Children.Add(Text("The log has no gain cuts."));
        foreach (var e in guard)
            logPanel.Children.Add(Text($"{Title(e!["axis"])}: gains cut to {(double)e["factor"]!:0%} at {F((double)e["t"]!, "0.0")} s, {Why((string)e["why"]!)}", UiTheme.WarnFg(darkMode)));

        if (r["transitions"] is JsonArray { Count: > 0 } failed)
        {
            Section("Failed transitions", "These transitions to forward flight did not end in Q_TRANS_FAIL seconds.", logPanel);
            foreach (var e in failed)
                logPanel.Children.Add(Text($"At {F((double)e!["t"]!, "0.0")} s, after {F((double)e["seconds"]!, "0.0")} s: {(string)e["why"]!}", UiTheme.WarnFg(darkMode)));
        }

        var axes = r["axes"]!.AsArray();
        var chirps = r["surfaces"]!.AsArray().Select(a => (Name: Title(a!["axis"]) + " surfaces", Row: a!)).Concat(axes.Select(a => (Name: Title(a!["axis"]), Row: a!))).ToArray();
        Section("Stability margins", $"Measured with a SYSID chirp. The limits are {MinPhase:0}° of phase margin and {MinGain:0} dB of gain margin.", logPanel);
        var measured = chirps.Where(c => c.Row.AsObject().ContainsKey("pm")).ToArray();
        if (measured.Length == 0) logPanel.Children.Add(Text("The log has no complete chirp. The flight test guide tells you how to fly one."));
        else
            logPanel.Children.Add(LogTable(["Axis", "Phase margin", "Gain margin"], measured.Select(c => new[]
            {
                Text(c.Name), Margin(c.Row["pm"], MinPhase, "°"), Margin(c.Row["gm"], MinGain, " dB"),
            })));

        var tracked = axes.Where(a => a!["tracking"] != null).ToArray();
        if (tracked.Length == 0)  // a Plane log with chirps on the surfaces only
            tracked = [.. r["dmod"]!.AsObject().Select(d => new JsonObject { ["axis"] = d.Key })];
        if (tracked.Length > 0)
        {
            Section("Rate controller", "The rate error is the target rate minus the measured rate. If the lowest Dmod is below 1, the firmware lowered P and D because the output changed too fast.", logPanel);
            logPanel.Children.Add(LogTable(["Axis", "Rate error (°/s)", "Target rate (°/s)", "Lowest Dmod"], tracked.Select(a => new[]
            {
                Text(Title(a!["axis"])), Rate(a, "rate_error_rms_deg_s"), Rate(a, "rate_target_rms_deg_s"),
                r["dmod"]![(string)a["axis"]!] is JsonValue m ? Figure(F((double)m, "0.00"), (double)m < 0.995 ? UiTheme.WarnFg(darkMode) : null) : Figure("–", muted),
            })));
        }
        foreach (var (name, row) in chirps.Where(c => c.Row["problem"] != null))
        {
            var line = Text($"{name}: {row["problem"]}", UiTheme.WarnFg(darkMode));
            line.Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0);
            logPanel.Children.Add(line);
        }

        if (r["noise_text"] is JsonArray { Count: > 0 } noise)
        {
            Section("Gyro noise and filters", "Measured in the steady hover of this flight: the motor lines, a possible bending mode of the frame, and what the notch and the gyro filter do.", logPanel);
            foreach (var line in noise.Select(x => (string)x!))
                logPanel.Children.Add(Text(line, line.StartsWith("Check first") || line.StartsWith("Change:") ? UiTheme.WarnFg(darkMode) : null));  // the condition, then the change
        }

        TextBlock Rate(JsonNode a, string key) => a["tracking"]?[key] is JsonValue x ? Figure(F((double)x, "0.0")) : Figure("–", muted);

        // null: the response does not cross the limit line in the band of the chirp
        TextBlock Margin(JsonNode? x, double limit, string unit) =>
            x is JsonValue v ? Figure(F((double)v, "0.0") + unit, (double)v < limit ? UiTheme.ErrFg(darkMode) : null) : Figure("No crossing", muted);
    }

    static string Title(JsonNode? axis) => (string)axis! is { Length: > 0 } s ? char.ToUpperInvariant(s[0]) + s[1..] : "";
    static string Why(string reason) => reason switch
    {
        "slew" => "the output changed too fast",
        "ac" => "the body rate oscillated",
        "fast" => "a severe oscillation",
        _ => reason,
    };

    Grid LogTable(string[] heads, IEnumerable<TextBlock[]> rows)
    {
        var table = new Grid { ColumnDefinitions = new ColumnDefinitions("120" + string.Concat(heads.Skip(1).Select(_ => ",130"))), HorizontalAlignment = HorizontalAlignment.Left };
        void Row(TextBlock[] cells)
        {
            table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            for (var c = 0; c < cells.Length; c++)
            {
                if (c > 0) cells[c].HorizontalAlignment = HorizontalAlignment.Right;
                cells[c].Margin = new Thickness(0, UiTheme.SpaceXs);
                Grid.SetRow(cells[c], table.RowDefinitions.Count - 1);
                Grid.SetColumn(cells[c], c);
                table.Children.Add(cells[c]);
            }
        }
        Row([.. heads.Select(h => Text(h, UiTheme.Muted(darkMode)))]);
        foreach (var row in rows) Row(row);
        return table;
    }

    internal void ShowLogForTest(JsonNode? r, string name, string? problem = null) => ShowLog(r, name, problem);
    internal string[] LogTextsForTest => [.. Texts(logPanel)];
    static IEnumerable<string> Texts(Panel p) => p.Children.SelectMany(c => c is TextBlock t ? [t.Text ?? ""] : c is Panel q ? Texts(q) : []);
}
