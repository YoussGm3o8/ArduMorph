// The Tune tab: headline, safety rows with limit bars, predicted step response, gains table, pre-flight checklist and export.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Collections;
using Avalonia.Controls;
using Avalonia.Controls.Documents;
using Avalonia.Controls.Primitives;
using Avalonia.Controls.Shapes;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArduMorph;

public partial class MainView
{
    readonly TabControl tabs = new() { Padding = new Thickness(0) };
    readonly TabItem airframeTab = Tab("Airframe"), tuneTab = Tab("Tune");
    readonly StackPanel tunePanel = new() { Margin = new Thickness(UiTheme.SpaceLg, UiTheme.SpaceLg, 24, UiTheme.SpaceLg), MaxWidth = Column, HorizontalAlignment = HorizontalAlignment.Left };  // 24 on the right: clear of the scroll bar
    readonly List<string> safetyText = [];
    const double Column = 860;  // most width of the Tune tab content: the rows, the tables and the chart fill it and end on one line
    const double Tick = 0.4;  // the limit tick is at this fraction of every safety bar
    const double Near = 0.10;  // a passing row closer than this fraction to its limit is amber: it passes, but with little to spare
    readonly Canvas chart = new() { Width = 520, Height = 200 };
    readonly Border chartBox = new() { Height = 200, Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0) };  // the chart is drawn again at its width
    Action? redrawChart;
    const double PairWidth = 740;  // at this content width or more the gains and the chart sit side by side
    bool wideTune;
    Action? renderTune;  // draws the Tune tab again, for a theme change or a new axis
    Func<Task>? openUploadMenu;
    bool[] doneSteps = [];
    int chartAxis, gainPoint, failing, near;  // failing: safety rows that do not meet their limit; near: rows that pass within Near

    static TabItem Tab(string header) => new() { Header = header, FontSize = 15, FontWeight = FontWeight.SemiBold, MinHeight = 36, Padding = new Thickness(UiTheme.SpaceMd, 0) };

    // The tune on view is for the old options: a user who then exports it gets other gains than the options say.
    void TuneOptionChanged()
    {
        optionChanges++;
        if (renderTune != null && !loading)
        {
            result.Text = "";
            outputDrawer.IsVisible = false;
            ClearTune();
        }
        else UpdateTuneButtonLabel();
    }

    void ClearTune()
    {
        renderTune = null;
        openUploadMenu = null;
        marginWarn = false;
        UiTheme.Primary(tune, darkMode);  // no tune on view: the tune button is the next step
        UpdateTuneButtonLabel();
        safetyText.Clear();
        tunePanel.Children.Clear();
        tunePanel.Children.Add(new TextBlock { Classes = { "muted" }, Foreground = UiTheme.Muted(darkMode), FontSize = 12, TextWrapping = TextWrapping.Wrap,
            Text = $"No tune for this airframe yet. Click {tune.Content} in the toolbar." });
    }

    // Called once with the scroll viewer of the Tune tab: the tab switches between one column and the side-by-side layout.
    void WatchTuneWidth(Control viewport) => viewport.SizeChanged += (_, e) =>
    {
        var width = Math.Min(e.NewSize.Width - tunePanel.Margin.Left - tunePanel.Margin.Right, Column);
        tunePanel.Width = Math.Max(width, 0);  // a set width: the chart follows the pane when it grows, not only when it shrinks
        var wide = width >= PairWidth;
        if (wide != wideTune) { wideTune = wide; renderTune?.Invoke(); }
    };

    void ShowTune(JsonNode r, JsonObject d, string headline, string[] warnings, string[] steps, JsonObject outFiles)
    {
        doneSteps = new bool[steps.Length];
        chartAxis = gainPoint = 0;
        renderTune = () => RenderTune(r, d, headline, warnings, steps, outFiles);
        UiTheme.Primary(tune, darkMode, false);  // one primary button: Export is the next step
        UpdateTuneButtonLabel();
        renderTune();
        tabs.SelectedItem = tuneTab;
    }

    IBrush InkBrush => UiTheme.Ink(darkMode);
    TextBlock Text(string s, IBrush? fg = null, double size = 12) => new() { Text = s, FontSize = size, Foreground = fg ?? InkBrush, TextWrapping = TextWrapping.Wrap };
    TextBlock Figure(string s, IBrush? fg = null) => new() { Text = s, FontSize = 12, FontFeatures = UiTheme.Tabular, Foreground = fg ?? InkBrush, TextAlignment = TextAlignment.Right, VerticalAlignment = VerticalAlignment.Center };
    void Section(string s, string help, Panel? into = null)
    {
        var host = into ?? tunePanel;
        var paired = into != null && into != tunePanel && into != logPanel;  // a column of the side-by-side layout: equal help heights keep the rows level
        host.Children.Add(new TextBlock { Text = s, FontSize = 13, FontWeight = FontWeight.SemiBold, Foreground = InkBrush, Margin = new Thickness(0, 24, 0, UiTheme.SpaceXs) });
        var line = Text(help, UiTheme.Muted(darkMode));
        line.Margin = new Thickness(0, 0, 0, UiTheme.SpaceSm);
        if (paired) line.MinHeight = 34;
        host.Children.Add(line);
    }
    static string F(double x, string fmt) => x.ToString(fmt, CultureInfo.InvariantCulture);

    void RenderTune(JsonNode r, JsonObject d, string headline, string[] warnings, string[] steps, JsonObject outFiles)
    {
        tunePanel.Children.Clear();
        safetyText.Clear();
        var safety = SafetyRows(r, d);  // first: the badge, the headline and the export follow from the rows
        var pass = failing == 0 && !marginWarn;

        // headline and actions on one row, the overall result under the headline
        var title = Text((pass || marginWarn ? headline : "Tune fails a safety check").TrimEnd('.'), size: 16);
        title.FontWeight = FontWeight.Medium;
        title.VerticalAlignment = VerticalAlignment.Center;
        var bar = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        bar.Children.Add(title);
        var actions = new StackPanel { Orientation = Orientation.Horizontal, Spacing = UiTheme.SpaceSm, Margin = new Thickness(UiTheme.SpaceLg, 0, 0, 0), VerticalAlignment = VerticalAlignment.Top };
        actions.Children.Add(ExportButton(outFiles, pass));
        if (!string.IsNullOrWhiteSpace(lastReport))
            actions.Children.Add(UiTheme.ToolButton(showingReport ? "Hide report" : "View report", () => { showingReport = !showingReport; renderTune?.Invoke(); return Task.CompletedTask; }));
        Grid.SetColumn(actions, 1);
        bar.Children.Add(actions);
        tunePanel.Children.Add(bar);
        var verdict = new StackPanel { Orientation = Orientation.Horizontal, Spacing = UiTheme.SpaceSm, Children = { Badge(pass) } };
        if (pass && near > 0)  // the verdict stays green; the close rows are a note next to it
        {
            var note = Text(near == 1 ? "1 check within 10% of its limit" : $"{near} checks within 10% of their limit", UiTheme.WarnFg(darkMode));
            note.VerticalAlignment = VerticalAlignment.Bottom;
            note.Margin = new Thickness(0, 0, 0, 3);
            verdict.Children.Add(note);
        }
        tunePanel.Children.Add(verdict);
        foreach (var w in warnings)
        {
            var t = Text(w, UiTheme.WarnFg(darkMode));
            t.Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0);
            tunePanel.Children.Add(t);
        }
        if (showingReport)
        {
            tunePanel.Children.Add(new SelectableTextBlock { Text = lastReport, FontSize = 12, FontFamily = UiTheme.Mono, LineHeight = 18, Foreground = InkBrush, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, UiTheme.SpaceLg, 0, 0) });
            return;
        }
        Section("Safety", "A longer bar is safer. The tick is the limit, and Spare is the distance to it. Point at a row for details.");
        tunePanel.Children.Add(safety);
        var gains = r["gains"] as JsonArray is { Count: > 0 } g ? g : null;
        var resp = r["response"] is JsonObject o && o["axes"] is JsonObject { Count: > 0 } ? o : null;
        Panel gainsHost = tunePanel, chartHost = tunePanel;
        if (wideTune && gains != null && resp != null)  // a wide pane: the gains and the chart side by side, both above the fold
        {
            var pair = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,24,*") };
            (gainsHost, chartHost) = (new StackPanel(), new StackPanel());
            Grid.SetColumn(chartHost, 2);
            pair.Children.Add(gainsHost);
            pair.Children.Add(chartHost);
            tunePanel.Children.Add(pair);
        }
        if (gains != null)
        {
            Section("Gains", gains.Count > 1 ? "The gains at each airspeed point. Point at a gain for its parameter name."
                                              : "The gains that Export writes. Point at a gain for its parameter name.", gainsHost);
            AddGains(gains, gainsHost);
        }
        if (resp != null)
        {
            Section("Predicted step response", "Model prediction at minimum mass: a 20° stick step, held for 1 s, then released.", chartHost);
            AddResponse(resp["t"]!.AsArray(), resp["axes"]!.AsObject(), chartHost);
        }
        Section("Before the first flight", "Do these steps in order. The check marks are for your use only and are not saved.");
        AddChecklist(steps);
    }

    // The overall result in words, so that it does not depend on color only.
    Border Badge(bool pass)
    {
        var color = pass ? UiTheme.OkFg(darkMode) : UiTheme.ErrFg(darkMode);
        var text = pass ? "All safety checks pass" : marginWarn && failing == 0 ? "The large-disturbance check fails" : failing == 1 ? "1 safety check fails" : $"{failing} safety checks fail";
        return new Border
        {
            Child = new TextBlock { Text = text, FontSize = 12, FontWeight = FontWeight.Medium, Foreground = color },
            BorderBrush = color, BorderThickness = new Thickness(1), CornerRadius = UiTheme.Radius,
            Background = pass ? UiTheme.OkBg(darkMode) : UiTheme.ErrBg(darkMode),
            Padding = new Thickness(UiTheme.SpaceSm, 2), Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0), HorizontalAlignment = HorizontalAlignment.Left,
        };
    }

    // One row for each check: the value, a bar with a tick at the limit, and the limit.
    Grid SafetyRows(JsonNode r, JsonObject d)
    {
        var (ok, close, bad, muted) = (UiTheme.OkFg(darkMode), darkMode ? UiTheme.CloseOnDark : UiTheme.Cw, UiTheme.ErrFg(darkMode), UiTheme.Muted(darkMode));  // close: the amber of the drawing, brighter than the amber text
        var track = darkMode ? UiTheme.Muted(false) : UiTheme.Hairline(false);  // the empty bar: visible on both themes
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions($"Auto,72,{(wideTune ? 260 : 120)},Auto,Auto"), HorizontalAlignment = HorizontalAlignment.Left };  // label, value with its unit (right-aligned), bar, limit, spare: the figures stay near their labels
        failing = near = 0;
        grid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
        string[] heads = ["Check", "Value", "Margin", "Limit", "Spare"];
        for (var c = 0; c < heads.Length; c++)
        {
            var h = Text(heads[c], muted, 11);
            h.Margin = new Thickness(c == 2 ? UiTheme.SpaceSm : 0, 0, c == 3 ? UiTheme.SpaceMd : 0, UiTheme.SpaceXs);
            if (c == 1 || c == 4) h.HorizontalAlignment = HorizontalAlignment.Right;
            Grid.SetColumn(h, c);
            grid.Children.Add(h);
        }
        // headroom: value over limit for an "at least" row, limit over value for an "at most" row. 1 puts the bar end on the tick.
        void Row(string label, string value, string unit, double headroom, bool pass, string limit, string spare, string tip)
        {
            var row = grid.RowDefinitions.Count;
            grid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var isNear = pass && headroom >= 0 && headroom < 1 + Near;
            if (!pass) failing++;
            if (isNear) near++;
            var color = !pass ? bad : isNear ? close : ok;
            var bar = new Grid { Height = 12, Background = Brushes.Transparent, Margin = new Thickness(UiTheme.SpaceSm, 0, UiTheme.SpaceLg, 0), VerticalAlignment = VerticalAlignment.Center };
            bar.Children.Add(new Border { Height = 4, CornerRadius = new CornerRadius(2), Background = track, Opacity = darkMode ? 0.45 : 1 });
            if (headroom >= 0)
            {
                var f = Math.Clamp(headroom * Tick, 0.02, 1);
                bar.Children.Add(Split(f, new Border { Height = 4, CornerRadius = new CornerRadius(2), Background = color }));
                bar.Children.Add(Split(Tick, new Border { Width = 2, Height = 12, Background = InkBrush, HorizontalAlignment = HorizontalAlignment.Right }));
                if (headroom * Tick > 1)  // off the scale: an arrowhead at the end
                    bar.Children.Add(new Path { Data = Geometry.Parse("M0,0 L6,4 L0,8 Z"), Fill = color, HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Center });
            }
            var limitText = Figure(limit, muted);
            limitText.TextAlignment = TextAlignment.Left;
            var valueText = Figure(value + (unit.Length > 1 ? " " : "") + unit, pass ? InkBrush : bad);
            valueText.HorizontalAlignment = HorizontalAlignment.Right;
            limitText.Margin = new Thickness(0, 0, UiTheme.SpaceMd, 0);
            var spareText = Figure(spare, pass ? muted : bad);
            spareText.HorizontalAlignment = HorizontalAlignment.Right;
            Control[] cells = [Text(label), valueText, bar, limitText, spareText];
            foreach (var cell in cells) ToolTip.SetTip(cell, tip);
            for (var c = 0; c < cells.Length; c++)
            {
                cells[c].Margin += new Thickness(0, UiTheme.SpaceXs);
                if (cells[c] is TextBlock tb) tb.VerticalAlignment = VerticalAlignment.Center;
                Grid.SetRow(cells[c], row);
                Grid.SetColumn(cells[c], c);
                grid.Children.Add(cells[c]);
            }
            safetyText.Add($"{label}: {value}{(unit.Length > 1 ? " " : "")}{unit} ({limit})");
        }
        // the child fills the first fraction of the bar width
        static Grid Split(double fraction, Control child)
        {
            var g = new Grid { ColumnDefinitions = new ColumnDefinitions($"{F(fraction, "0.####")}*,{F(Math.Max(1 - fraction, 1e-4), "0.####")}*") };
            g.Children.Add(child);
            return g;
        }
        // the shown value rounds toward the limit side that fails, so a failing 44.7° never reads as 45°
        void AtLeast(string label, double value, string unit, double limit, string fmt, string tip)
        {
            var shown = Toward(value, fmt, Math.Floor);
            Row(label, F(shown, fmt), unit.Trim(), value / limit, value >= limit, $"min {F(limit, fmt)}{unit}", Spare(shown - limit, fmt, unit), tip);
        }
        void AtMost(string label, double value, string unit, double limit, string fmt, string tip)
        {
            var shown = Toward(value, fmt, Math.Ceiling);
            Row(label, F(shown, fmt), unit.Trim(), value > 0 ? limit / value : 1 / Tick, value <= limit, $"max {F(limit, fmt)}{unit}", Spare(limit - shown, fmt, unit), tip);
        }
        static double Toward(double x, string fmt, Func<double, double> round)
        {
            var scale = Math.Pow(10, fmt.Contains('.') ? fmt.Length - fmt.IndexOf('.') - 1 : 0);
            return round(Math.Round(x * scale, 6)) / scale;  // the inner round drops float noise such as 44.99999999
        }
        // the distance to the limit, signed: negative is a failure
        static string Spare(double x, string fmt, string unit) => (x >= 0 ? "+" : "−") + F(Math.Abs(x), fmt) + unit;
        const string pmTip = "Phase margin: how far the loop is from oscillation. More margin gives a calmer response and tolerates errors in the airframe values. The value is the worst axis.";
        const string gmTip = "Gain margin: how much the gains can increase before the loop oscillates. The value is the worst axis.";
        const string crossTip = " This row flies the gains of one payload end at the other end: the margin when the mass estimate of the Lua script is wrong.";
        const string stallTip = " This row is the wing stall in a transition: the gains of the points on each side, flown between them.";

        // the margin floor of the tune profile (sport: 35 deg, 4.5 dB); an older tuner without "limits" is the standard floor
        var floor = r["limits"] is JsonArray lim ? ((double)lim[0]!, (double)lim[1]!) : (45.0, 6.0);
        AtLeast("Phase margin", r["phase_margin"]!.AsArray().Min(x => (double)x!), "°", floor.Item1, "0", pmTip);
        AtLeast("Gain margin", r["gain_margin"]!.AsArray().Min(x => (double)x!), " dB", floor.Item2, "0.0", gmTip);
        if (r["cross_phase_margin"] is JsonArray cpm && r["cross_gain_margin"] is JsonArray cgm)
        {
            var range = AsDouble(Get(d, "mass.min_kg")) is double lo && AsDouble(Get(d, "mass.max_kg")) is double hi ? $", any mass {F(lo, "0.0#")}–{F(hi, "0.0#")} kg" : ", any payload";
            AtLeast($"Phase margin{range}", cpm.Min(x => (double)x!), "°", 25, "0", pmTip + crossTip);
            AtLeast($"Gain margin{range}", cgm.Min(x => (double)x!), " dB", 3, "0.0", gmTip + crossTip);
        }
        if (r["stall_phase_margin"] is JsonArray spm && r["stall_gain_margin"] is JsonArray sgm)
        {
            AtLeast("Phase margin through the stall", spm.Min(x => (double)x!), "°", 25, "0", pmTip + stallTip);
            AtLeast("Gain margin through the stall", sgm.Min(x => (double)x!), " dB", 3, "0.0", gmTip + stallTip);
        }
        if (r["disturbance"] is JsonObject dist)
        {
            if (dist["ground"]?.GetValue<bool>() == true)
                Row("Large disturbance", "ground", "", -1, false, "touches the ground", "", "In the simulated updrafts, gusts or hard stop the vehicle falls to the ground. Do not fly this tune.");
            else
            {
                AtMost("Attitude error, large disturbance", (double)dist["error"]!, "°", (double)dist["limit"]!, "0.0",
                    "Worst RMS attitude error in simulated updrafts up to 5 m/s and gusts of 6 m/s, in hover and at cruise.");
                AtMost("Attitude error, hard stop", (double)dist["dash"]!, "°", (double)dist["dash_limit"]!, "0.0",
                    "RMS pitch error in a simulated hard stop from cruise (full back stick for 4 s). With a payload range, the worse of no payload and full payload.");
            }
        }
        return grid;
    }

    // The predicted step response, one axis at a time.
    void AddResponse(JsonArray t, JsonObject axes, Panel host)
    {
        var names = axes.Select(a => a.Key).ToArray();
        chartAxis = Math.Clamp(chartAxis, 0, names.Length - 1);
        host.Children.Add(Segments(names, chartAxis, i => chartAxis = i));
        double[] Values(string key) => [.. axes[names[chartAxis]]![key]!.AsArray().Select(x => (double)x!)];
        double[] time = [.. t.Select(x => (double)x!)], target = Values("target"), angle = Values("angle");
        redrawChart = () => DrawChart(time, target, angle);
        if (chartBox.Child == null)
        {
            chartBox.Child = chart;
            chartBox.SizeChanged += (_, e) => { if (Math.Abs(e.NewSize.Width - chart.Width) > 1) { chart.Width = e.NewSize.Width; redrawChart?.Invoke(); } };
        }
        else if (chartBox.Bounds.Width > 0) chart.Width = chartBox.Bounds.Width;
        redrawChart();
        if (chartBox.Parent is Panel old) old.Children.Remove(chartBox);
        host.Children.Add(chartBox);
    }

    // The gains table, one airspeed point at a time.
    void AddGains(JsonArray points, Panel host)
    {
        var muted = UiTheme.Muted(darkMode);
        gainPoint = Math.Clamp(gainPoint, 0, points.Count - 1);
        if (points.Count > 1)
            host.Children.Add(Segments([.. points.Select(p => (string)p!["label"]!)], gainPoint, i => gainPoint = i));
        var tipOf = new Dictionary<string, string>
        {
            ["P"] = "Rate P: the push against a rate error.", ["I"] = "Rate I: removes a steady rate error (wind, off-centre weight).",
            ["D"] = "Rate D: damps fast rate changes.", ["FF"] = "Rate FF: feed-forward from the rate target.", ["angle_P"] = "Angle P: rate target for each degree of attitude error.",
        };
        // no FF column when every point has FF off: a column of dashes says nothing
        var hasFf = points.Any(p => p!["axes"]!.AsArray().Any(a => (double)a!["FF"]! != 0));
        string[] keys = hasFf ? ["P", "I", "D", "FF", "angle_P"] : ["P", "I", "D", "angle_P"];
        var table = new Grid { ColumnDefinitions = new ColumnDefinitions("56" + string.Concat(keys.Select(_ => ",72"))), HorizontalAlignment = HorizontalAlignment.Left, Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0) };
        void Cell(Control c, int row, int col) { Grid.SetRow(c, row); Grid.SetColumn(c, col); c.Margin = new Thickness(0, UiTheme.SpaceXs); table.Children.Add(c); }
        table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
        Cell(Text("Axis", muted), 0, 0);
        for (var c = 0; c < keys.Length; c++)
        {
            var h = Text(keys[c] == "angle_P" ? "Angle P" : keys[c], muted);
            h.TextAlignment = TextAlignment.Right;
            h.HorizontalAlignment = HorizontalAlignment.Right;
            ToolTip.SetTip(h, tipOf[keys[c]]);
            Cell(h, 0, c + 1);
        }
        var axisGains = points[gainPoint]!["axes"]!.AsArray();
        for (var i = 0; i < axisGains.Count; i++)
        {
            table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            Cell(Text((string)axisGains[i]!["axis"]!), i + 1, 0);
            for (var c = 0; c < keys.Length; c++)
            {
                var x = (double)axisGains[i]![keys[c]]!;
                var cell = Figure(x == 0 ? "–" : F(x, keys[c] == "angle_P" ? "0.00" : "0.0000"), x == 0 ? muted : null);  // a dash: zero, the loop term is off
                cell.HorizontalAlignment = HorizontalAlignment.Right;
                ToolTip.SetTip(cell, axisGains[i]!["names"] is JsonObject names
                    ? (string?)names[keys[c]] ?? "Not in the parameter file: the firmware default is used."
                    : "Set by ardumorph.lua in flight at this airspeed. Not in the parameter file.");
                Cell(cell, i + 1, c + 1);
            }
        }
        host.Children.Add(table);
    }

    // The steps before the first flight as a checklist; removing the propellers is the safety step.
    void AddChecklist(string[] steps)
    {
        for (var i = 0; i < steps.Length; i++)
        {
            var step = steps[i];
            var label = new TextBlock { FontSize = 12, Foreground = InkBrush, TextWrapping = TextWrapping.Wrap };
            var cut = step.IndexOf(". ", StringComparison.Ordinal);
            if (step.StartsWith("Remove", StringComparison.Ordinal) && cut > 0)
                label.Inlines = [new Run(step[..(cut + 1)]) { Foreground = UiTheme.WarnFg(darkMode), FontWeight = FontWeight.SemiBold }, new Run(step[(cut + 1)..])];
            else label.Text = step;
            var index = i;
            var box = new CheckBox { Content = label, IsChecked = doneSteps[i], Margin = new Thickness(0, 0, 0, UiTheme.SpaceXs), HorizontalAlignment = HorizontalAlignment.Stretch, HorizontalContentAlignment = HorizontalAlignment.Stretch };  // the text wraps at the pane edge
            box.IsCheckedChanged += (_, _) => doneSteps[index] = box.IsChecked == true;
            tunePanel.Children.Add(box);
        }
    }

    // A row of toggle buttons; one is on.
    WrapPanel Segments(string[] names, int on, Action<int> pick)
    {
        var row = new WrapPanel { Orientation = Orientation.Horizontal, LineSpacing = UiTheme.SpaceXs };  // joined: one segmented control
        var r = UiTheme.Radius.TopLeft;
        for (var i = 0; i < names.Length; i++)
        {
            var index = i;
            var corner = new CornerRadius(i == 0 ? r : 0, i == names.Length - 1 ? r : 0, i == names.Length - 1 ? r : 0, i == 0 ? r : 0);
            var b = new ToggleButton { Content = names[i], IsChecked = i == on, FontSize = 12, MinHeight = 28, Padding = UiTheme.PadBtn, CornerRadius = corner, Margin = new Thickness(i == 0 ? 0 : -1, 0, 0, 0) };
            b.Click += (_, _) => { pick(index); renderTune?.Invoke(); };
            row.Children.Add(b);
        }
        return row;
    }

    Control ExportButton(JsonObject outFiles, bool primary)
    {
        var menu = new MenuFlyout();
        foreach (var (name, text) in outFiles)
        {
            var item = new MenuItem { Header = $"Save {name}…" };
            item.Click += async (_, _) => await Safe(() => SaveText(name, (string)text!));
            menu.Items.Add(item);
        }
        ContentControl button;
        if (Desktop)
        {
            AddUploadItems(menu, outFiles);
            var split = new SplitButton { Content = "Export tune…", Flyout = menu };
            ToolTip.SetTip(split, "Write all the files to a folder. The arrow saves one file, uploads the tune to the flight controller or undoes the last upload.");
            split.Click += async (_, _) => await Safe(() => ExportAll(outFiles));
            button = split;
        }
        else button = new DropDownButton { Content = "Export tune", Flyout = menu };
        (button.FontSize, button.FontWeight, button.MinHeight, button.CornerRadius) = (12, FontWeight.SemiBold, 28, UiTheme.Radius);
        if (primary)  // a tune that fails a safety check keeps the export, without the primary look
            UiTheme.Primary(button, darkMode);
        return button;
    }

    // The ports are read when the menu opens: a flight controller plugged in after the tune shows.
    void AddUploadItems(MenuFlyout menu, JsonObject outFiles)
    {
        var upload = new MenuItem { Header = "Upload to flight controller" };
        ToolTip.SetTip(upload, "Compare the tune with the parameters of the vehicle. Then upload it: set the parameters, write ardumorph.lua and reboot. The vehicle must be disarmed.");
        var undo = new MenuItem { Header = "Undo the last upload" };
        ToolTip.SetTip(undo, "Compare the vehicle with its parameters from before the last upload of this app. Then put them back, with the old ardumorph.lua, and reboot. The vehicle must be disarmed.");
        menu.Items.Add(new Separator());
        menu.Items.Add(upload);
        menu.Items.Add(undo);
        (MenuItem Menu, Func<string, Task> Run)[] both = [(upload, device => CompareWith(device, outFiles)), (undo, CompareUndo)];
        Task Refresh() => Safe(async () =>
        {
            var (r, error) = await Call("ports", []);
            foreach (var (sub, _) in both) sub.Items.Clear();
            var targets = (r as JsonArray)?.Select(x => ($"USB {(string)x!}", (string)x!)).ToList() ?? [];
            targets.Add(("Telemetry over the network (udpin:0.0.0.0:14550)", "udpin:0.0.0.0:14550"));
            targets.Add(("SITL (tcp:127.0.0.1:5760)", "tcp:127.0.0.1:5760"));
            foreach (var (label, device) in targets)
                foreach (var (sub, run) in both)
                {
                    var item = new MenuItem { Header = label };
                    item.Click += async (_, _) => await Safe(() => run(device));
                    sub.Items.Add(item);
                }
            if (error != null) throw new InvalidOperationException(error);  // last: the network targets stay in the menu
        });
        openUploadMenu = Refresh;
        menu.Opening += async (_, _) => await Refresh();
    }

    // The undo is an upload of the undo folder that the last upload to this vehicle wrote.
    async Task CompareUndo(string device)
    {
        outputDrawer.IsVisible = true;
        result.Text = $"Reading the ID of the vehicle on {device}…";
        var (last, error) = await Long("undo", [JsonValue.Create(device)], steps: false);
        if (last?["folder"] is JsonValue folder) await CompareWith(device, folder, (string)last["when"]!);
        else result.Text = error ?? "There is no upload to undo: the folder ArduMorph/backups in your home folder has no undo folder of this vehicle.";
    }

    // Show what the upload changes. Nothing is set before a click on the button below the list.
    // files: name -> text, or the path of an undo folder. undoes: the time of the upload that this one undoes
    async Task CompareWith(string device, JsonNode files, string? undoes = null)
    {
        var mine = (edits, optionChanges);
        outputDrawer.IsVisible = true;
        result.Text = $"Reading the parameters of {device}…";
        var (r, problem) = await Long("upload", [files.DeepClone(), JsonValue.Create(device), JsonValue.Create(true)], steps: false);
        outputDrawer.IsVisible = true;
        if (undoes == null && mine != (edits, optionChanges)) { result.Text = "Airframe or tune options changed during the comparison. Run tune again."; return; }
        result.Text = r == null ? $"No comparison with {device}: {problem}" : ChangesText(r, device, undoes);
        var vehicle = r?["vehicle"]?.DeepClone();  // the board of this list: another one on the same port is an error
        uploadNow = () => UploadTo(device, files, undoes, vehicle);
        uploadButton.Content = undoes == null ? $"Upload to {device}" : $"Undo the upload on {device}";
        uploadButton.IsVisible = r != null;  // last: a new text in the drawer hides it
    }

    static string Plural(int n) => $"{n} parameter{(n == 1 ? "" : "s")}";

    static string ChangesText(JsonNode r, string device, string? undoes)
    {
        static string G(JsonNode x) => ((double)x).ToString("G6", CultureInfo.InvariantCulture);
        var changes = r["changes"]!.AsArray();
        var (what, target, script) = undoes == null ? ("upload", "of this tune", "") : ("undo", $"from before the upload of {undoes}", "the old ");
        var text = changes.Count == 0 ? $"{device} already has all the parameters {target}." : $"The {what} changes {Plural(changes.Count)} of {device}{(undoes == null ? "" : $" to the values {target}")}:";
        if (r["script"] is JsonValue s) text += $"\nIt also writes {script}{(string)s!}.";
        if (r["removed"] is JsonValue old) text += $"\nIt also removes {(string)old!}.";
        foreach (var w in r["warnings"]?.AsArray() ?? []) text += $"\nWarning: {(string)w!}";
        foreach (var c in changes) text += c![1] is { } was ? $"\n{(string)c[0]!}: {G(was)} → {G(c[2]!)}" : $"\n{(string)c[0]!}: {G(c[2]!)} (new)";
        return text;
    }

    async Task UploadTo(string device, JsonNode files, string? undoes = null, JsonNode? vehicle = null)
    {
        outputDrawer.IsVisible = true;
        result.Text = (undoes == null ? $"Uploading the tune to {device}" : $"Undoing the upload of {undoes} on {device}") + ". The vehicle reboots at the end…";
        var start = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture);
        var (r, problem) = await Long("upload", [files.DeepClone(), JsonValue.Create(device), JsonValue.Create(false), vehicle?.DeepClone()], steps: false);
        outputDrawer.IsVisible = true;
        result.Text = r != null ? DoneText(r, device, undoes) : (undoes == null ? $"Upload to {device}" : $"The undo on {device}") + $" failed: {problem}";
        if (r != null) return;
        // The upload writes its undo folder just before it sets the first parameter. Stop ends the process, so only the app can tell what it leaves.
        var (last, _) = await Call("undo", []);
        var set = undoes != null || last != null && string.CompareOrdinal((string)last["when"]!, start) >= 0;
        if (problem == "Stopped.") result.Text += set ? "\nThe vehicle can have new parameters with the old ardumorph.lua: do not fly it." : " Nothing was set.";
        if (set && last?["folder"] is JsonValue) result.Text += $"\n{(undoes == null ? "Upload again, or open" : "Open")} the arrow menu of Export tune… and click Undo the last upload{(undoes == null ? "" : " again")}.";
    }

    static string DoneText(JsonNode r, string device, string? undoes)
    {
        var n = (int)r["set"]!;
        var text = undoes == null ? $"Uploaded {Plural(n)}" : $"The undo set {Plural(n)}";
        if (r["script"] is JsonValue s) text += undoes == null ? $" and {(string)s!}" : $" and wrote {(string)s!}";
        text += undoes == null ? $" to {device}" : $" on {device}";
        if (r["removed"] is JsonValue old) text += $" and removed {(string)old!}";
        text += ". The vehicle rebooted. Check the parameters before you arm.";
        if (r["backup"] is JsonValue b) text += $" The old parameters are in {(string)b!}.";
        if (r["undo"] is JsonValue) text += "\nTo undo it, open the arrow menu of Export tune… and click Undo the last upload.";
        foreach (var w in r["warnings"]?.AsArray() ?? []) text += $"\nWarning: {(string)w!}";
        return text;
    }

    void DrawChart(double[] t, double[] target, double[] angle)
    {
        chart.Children.Clear();
        var (muted, hair) = (UiTheme.Muted(darkMode), UiTheme.Hairline(darkMode));
        const double left = 44, right = 24, top = 24, bottom = 24;  // top: room for the legend above the plot
        var (w, h) = (chart.Width - left - right, chart.Height - top - bottom);
        var tMax = t.Length > 0 && t[^1] > 0 ? t[^1] : 1;
        var yMax = Math.Max(1.25, angle.Concat(target).DefaultIfEmpty(1).Max() * 1.05);
        var yMin = Math.Min(0, angle.DefaultIfEmpty(0).Min() * 1.05);
        Point At(double x, double y) => new(left + x / tMax * w, top + (yMax - y) / (yMax - yMin) * h);
        void Label(string s, double x, double y, TextAlignment align)
        {
            var tb = new TextBlock { Text = s, FontSize = 11, FontFeatures = UiTheme.Tabular, Foreground = muted, Width = 40, TextAlignment = align };
            Canvas.SetLeft(tb, x); Canvas.SetTop(tb, y); chart.Children.Add(tb);
        }
        foreach (var deg in yMax >= 1.25 ? new[] { 0.0, 10, 20, 25 } : new[] { 0.0, 10, 20 })  // 25°: room for an overshoot
        {
            var y = At(0, deg / 20).Y;
            chart.Children.Add(new Line { StartPoint = new Point(left, y), EndPoint = new Point(left + w, y), Stroke = hair, StrokeThickness = 1 });
            Label($"{deg:0}°", 0, y - 8, TextAlignment.Right);
        }
        for (var s = 0.0; s <= tMax + 0.05; s += 0.4)
            Label($"{s.ToString("0.0", CultureInfo.InvariantCulture)} s", At(s, 0).X - 20, top + h + 6, TextAlignment.Center);
        Points Line(double[] y) => new(t.Select((x, i) => At(x, y[i])));
        chart.Children.Add(new Polyline { Points = Line(target), Stroke = muted, StrokeThickness = 1.5, StrokeDashArray = new AvaloniaList<double> { 4, 3 } });
        // a legend in the plot, top right: the dash pattern and the line, with their names
        var lx = left + w - 150;
        chart.Children.Add(new Line { StartPoint = new Point(lx, 8), EndPoint = new Point(lx + 18, 8), Stroke = muted, StrokeThickness = 1.5, StrokeDashArray = new AvaloniaList<double> { 4, 3 } });
        Label("Target", lx + 22, 0, TextAlignment.Left);
        chart.Children.Add(new Line { StartPoint = new Point(lx + 74, 8), EndPoint = new Point(lx + 92, 8), Stroke = darkMode ? UiTheme.CcwOnDark : UiTheme.Ccw, StrokeThickness = 2 });
        Label("Angle", lx + 96, 0, TextAlignment.Left);
        chart.Children.Add(new Polyline { Points = Line(angle), Stroke = darkMode ? UiTheme.CcwOnDark : UiTheme.Ccw, StrokeThickness = 2 });
    }
}
