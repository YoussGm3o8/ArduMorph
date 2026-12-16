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
    readonly StackPanel tunePanel = new() { Margin = UiTheme.PadPage, MaxWidth = 760, HorizontalAlignment = HorizontalAlignment.Left };
    readonly List<string> safetyText = [];
    readonly Canvas chart = new() { Width = 520, Height = 200 };
    readonly Viewbox chartBox = new() { Stretch = Stretch.Uniform, StretchDirection = StretchDirection.DownOnly, HorizontalAlignment = HorizontalAlignment.Left, Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0) };
    Action? renderTune;  // draws the Tune tab again, for a theme change or a new axis
    bool[] doneSteps = [];
    int chartAxis, gainPoint;

    static TabItem Tab(string header) => new() { Header = header, FontSize = 13, MinHeight = 36, Padding = new Thickness(UiTheme.SpaceMd, 0) };

    void ClearTune()
    {
        renderTune = null;
        marginWarn = false;
        safetyText.Clear();
        tunePanel.Children.Clear();
        tunePanel.Children.Add(new TextBlock { Classes = { "muted" }, Foreground = UiTheme.Muted(darkMode), FontSize = 12, TextWrapping = TextWrapping.Wrap,
            Text = $"No tune for this airframe yet. Click {tune.Content} in the toolbar." });
    }

    void ShowTune(JsonNode r, JsonObject d, string headline, string[] warnings, string[] steps, JsonObject outFiles)
    {
        doneSteps = new bool[steps.Length];
        chartAxis = gainPoint = 0;
        renderTune = () => RenderTune(r, d, headline, warnings, steps, outFiles);
        renderTune();
        tabs.SelectedItem = tuneTab;
    }

    IBrush InkBrush => UiTheme.Ink(darkMode);
    TextBlock Text(string s, IBrush? fg = null, double size = 12) => new() { Text = s, FontSize = size, Foreground = fg ?? InkBrush, TextWrapping = TextWrapping.Wrap };
    TextBlock Figure(string s, IBrush? fg = null) => new() { Text = s, FontSize = 12, FontFamily = UiTheme.Mono, Foreground = fg ?? InkBrush, TextAlignment = TextAlignment.Right, VerticalAlignment = VerticalAlignment.Center };
    void Section(string s) => tunePanel.Children.Add(new TextBlock { Text = s, FontSize = 13, FontWeight = FontWeight.Medium, Foreground = InkBrush, Margin = new Thickness(0, 24, 0, UiTheme.SpaceSm) });
    static string F(double x, string fmt) => x.ToString(fmt, CultureInfo.InvariantCulture);

    void RenderTune(JsonNode r, JsonObject d, string headline, string[] warnings, string[] steps, JsonObject outFiles)
    {
        tunePanel.Children.Clear();
        safetyText.Clear();

        // headline and actions
        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        var title = Text(headline.TrimEnd('.'), size: 16);
        title.FontWeight = FontWeight.Medium;
        title.VerticalAlignment = VerticalAlignment.Center;
        head.Children.Add(title);
        var actions = new StackPanel { Orientation = Orientation.Horizontal, Spacing = UiTheme.SpaceSm, Margin = new Thickness(UiTheme.SpaceLg, 0, 0, 0) };
        actions.Children.Add(ExportButton(outFiles));
        if (!string.IsNullOrWhiteSpace(lastReport))
            actions.Children.Add(UiTheme.ToolButton(showingReport ? "Hide report" : "View report", () => { showingReport = !showingReport; renderTune?.Invoke(); return Task.CompletedTask; }));
        Grid.SetColumn(actions, 1);
        head.Children.Add(actions);
        tunePanel.Children.Add(head);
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
        Section("Safety");
        tunePanel.Children.Add(Sideways(SafetyRows(r, d)));
        var hint = Text("Point at a row or a gain name to see what it means.", UiTheme.Muted(darkMode));
        hint.Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0);
        tunePanel.Children.Add(hint);
        if (r["response"] is JsonObject resp && resp["axes"] is JsonObject axes && axes.Count > 0)
        {
            Section("Predicted step response");
            AddResponse(resp["t"]!.AsArray(), axes);
        }
        if (r["gains"] is JsonArray { Count: > 0 } points)
        {
            Section("Gains");
            AddGains(points);
        }
        Section("Before the first flight");
        AddChecklist(steps);
    }

    // One row for each check: the value, a bar with a tick at the limit, and the limit.
    Grid SafetyRows(JsonNode r, JsonObject d)
    {
        var (ok, warn, muted, hair) = (UiTheme.OkFg(darkMode), UiTheme.WarnFg(darkMode), UiTheme.Muted(darkMode), UiTheme.Hairline(darkMode));
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,72,200,Auto") };
        void Row(string label, string value, double fraction, double tick, bool pass, string limit, string tip)
        {
            var row = grid.RowDefinitions.Count;
            grid.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var color = pass ? ok : warn;
            var bar = new Canvas { Width = 180, Height = 12, Background = Brushes.Transparent, Margin = new Thickness(UiTheme.SpaceLg, 0, UiTheme.SpaceMd, 0), VerticalAlignment = VerticalAlignment.Center };
            bar.Children.Add(new Border { Width = 180, Height = 4, CornerRadius = new CornerRadius(2), Background = hair, [Canvas.TopProperty] = 4.0 });
            if (fraction >= 0)
                bar.Children.Add(new Border { Width = Math.Clamp(fraction, 0.02, 1) * 180, Height = 4, CornerRadius = new CornerRadius(2), Background = color, [Canvas.TopProperty] = 4.0 });
            if (tick >= 0)
                bar.Children.Add(new Border { Width = 2, Height = 12, Background = InkBrush, [Canvas.LeftProperty] = Math.Clamp(tick, 0, 1) * 180 - 1 });
            Control[] cells = [Text(label), Figure(value, color), bar, Text(limit, muted)];
            foreach (var cell in cells) ToolTip.SetTip(cell, tip);
            for (var c = 0; c < 4; c++)
            {
                cells[c].Margin += new Thickness(0, UiTheme.SpaceXs);
                if (cells[c] is TextBlock tb) tb.VerticalAlignment = VerticalAlignment.Center;
                Grid.SetRow(cells[c], row);
                Grid.SetColumn(cells[c], c);
                grid.Children.Add(cells[c]);
            }
            safetyText.Add($"{label}: {value} ({limit})");
        }
        void AtLeast(string label, double value, string unit, double limit, double scale, string fmt, string tip) =>
            Row(label, F(value, fmt) + unit, value / scale, limit / scale, value >= limit, $"min {F(limit, fmt)}{unit}", tip);
        void AtMost(string label, double value, string unit, double limit, string fmt, string tip) =>
            Row(label, F(value, fmt) + unit, value / (2 * limit), 0.5, value <= limit, $"max {F(limit, fmt)}{unit}", tip);
        const string pmTip = "Phase margin: how far the loop is from oscillation. More margin gives a calmer response and tolerates errors in the airframe values. The value is the worst axis.";
        const string gmTip = "Gain margin: how much the gains can increase before the loop oscillates. The value is the worst axis.";
        const string crossTip = " This row flies the gains of one payload end at the other end: the margin when the mass estimate of the Lua script is wrong.";
        const string stallTip = " This row is the wing stall in a transition: the gains of the points on each side, flown between them.";

        AtLeast("Phase margin", r["phase_margin"]!.AsArray().Min(x => (double)x!), "°", 45, 90, "0", pmTip);
        AtLeast("Gain margin", r["gain_margin"]!.AsArray().Min(x => (double)x!), " dB", 6, 20, "0.0", gmTip);
        if (r["cross_phase_margin"] is JsonArray cpm && r["cross_gain_margin"] is JsonArray cgm)
        {
            var range = AsDouble(Get(d, "mass.min_kg")) is double lo && AsDouble(Get(d, "mass.max_kg")) is double hi ? $" from {F(lo, "0.0#")} to {F(hi, "0.0#")} kg" : " across payload";
            AtLeast($"Phase margin{range}", cpm.Min(x => (double)x!), "°", 25, 90, "0", pmTip + crossTip);
            AtLeast($"Gain margin{range}", cgm.Min(x => (double)x!), " dB", 3, 20, "0.0", gmTip + crossTip);
        }
        if (r["stall_phase_margin"] is JsonArray spm && r["stall_gain_margin"] is JsonArray sgm)
        {
            AtLeast("Phase margin through the stall", spm.Min(x => (double)x!), "°", 25, 90, "0", pmTip + stallTip);
            AtLeast("Gain margin through the stall", sgm.Min(x => (double)x!), " dB", 3, 20, "0.0", gmTip + stallTip);
        }
        if (r["disturbance"] is JsonObject dist)
        {
            if (dist["ground"]?.GetValue<bool>() == true)
                Row("Large disturbance", "ground", -1, -1, false, "touches the ground", "In the simulated updrafts, gusts or hard stop the vehicle falls to the ground. Do not fly this tune.");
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
    void AddResponse(JsonArray t, JsonObject axes)
    {
        var names = axes.Select(a => a.Key).ToArray();
        chartAxis = Math.Clamp(chartAxis, 0, names.Length - 1);
        tunePanel.Children.Add(Segments(names, chartAxis, i => chartAxis = i));
        double[] Values(string key) => [.. axes[names[chartAxis]]![key]!.AsArray().Select(x => (double)x!)];
        DrawChart([.. t.Select(x => (double)x!)], Values("target"), Values("angle"));
        chartBox.Child ??= chart;  // the chart scales down in a narrow window
        tunePanel.Children.Add(chartBox);
        tunePanel.Children.Add(Text("Model prediction at minimum mass for a 20° stick step, held for 1 s and then released. Dashed line: target. Blue line: predicted angle.", UiTheme.Muted(darkMode)));
    }

    // The gains table, one airspeed point at a time.
    void AddGains(JsonArray points)
    {
        var muted = UiTheme.Muted(darkMode);
        gainPoint = Math.Clamp(gainPoint, 0, points.Count - 1);
        if (points.Count > 1)
            tunePanel.Children.Add(Segments([.. points.Select(p => (string)p!["label"]!)], gainPoint, i => gainPoint = i));
        var table = new Grid { ColumnDefinitions = new ColumnDefinitions("64,80,80,80,80,80"), Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0) };
        string[] keys = ["P", "I", "D", "FF", "angle_P"];
        string[] tips = ["Rate P: the push against a rate error.", "Rate I: removes a steady rate error (wind, off-centre weight).",
            "Rate D: damps fast rate changes.", "Rate FF: feed-forward from the rate target.", "Angle P: rate target for each degree of attitude error."];
        void Cell(Control c, int row, int col) { Grid.SetRow(c, row); Grid.SetColumn(c, col); c.Margin = new Thickness(0, UiTheme.SpaceXs); table.Children.Add(c); }
        table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
        Cell(Text("Axis", muted), 0, 0);
        for (var c = 0; c < keys.Length; c++)
        {
            var h = Text(c == 4 ? "Angle P" : keys[c], muted);
            h.TextAlignment = TextAlignment.Right;
            ToolTip.SetTip(h, tips[c]);
            Cell(h, 0, c + 1);
        }
        var axisGains = points[gainPoint]!["axes"]!.AsArray();
        for (var i = 0; i < axisGains.Count; i++)
        {
            table.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            Cell(Text((string)axisGains[i]!["axis"]!), i + 1, 0);
            for (var c = 0; c < keys.Length; c++)
                Cell(Figure(F((double)axisGains[i]![keys[c]]!, c == 4 ? "0.00" : "0.0000")), i + 1, c + 1);
        }
        tunePanel.Children.Add(Sideways(table));
    }

    // A fixed-width table scrolls sideways in a narrow pane; the text around it wraps.
    static ScrollViewer Sideways(Control content) => new()
    {
        Content = content, HorizontalScrollBarVisibility = ScrollBarVisibility.Auto, VerticalScrollBarVisibility = ScrollBarVisibility.Disabled,
    };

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
            var box = new CheckBox { Content = label, IsChecked = doneSteps[i], Margin = new Thickness(0, 0, 0, UiTheme.SpaceXs) };
            box.IsCheckedChanged += (_, _) => doneSteps[index] = box.IsChecked == true;
            tunePanel.Children.Add(box);
        }
    }

    // A row of toggle buttons; one is on.
    WrapPanel Segments(string[] names, int on, Action<int> pick)
    {
        var row = new WrapPanel { Orientation = Orientation.Horizontal, ItemSpacing = UiTheme.SpaceXs, LineSpacing = UiTheme.SpaceXs };
        for (var i = 0; i < names.Length; i++)
        {
            var index = i;
            var b = new ToggleButton { Content = names[i], IsChecked = i == on, FontSize = 12, MinHeight = 28, Padding = UiTheme.PadBtn, CornerRadius = UiTheme.Radius };
            b.Click += (_, _) => { pick(index); renderTune?.Invoke(); };
            row.Children.Add(b);
        }
        return row;
    }

    Control ExportButton(JsonObject outFiles)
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
            var split = new SplitButton { Content = "Export tune…", Flyout = menu };
            ToolTip.SetTip(split, "Write all the files to a folder. The arrow saves one file.");
            split.Click += async (_, _) => await Safe(() => ExportAll(outFiles));
            button = split;
        }
        else button = new DropDownButton { Content = "Export tune", Flyout = menu };
        (button.FontSize, button.FontWeight, button.MinHeight, button.CornerRadius) = (12, FontWeight.SemiBold, 28, UiTheme.Radius);
        if (!marginWarn)  // a tune that fails the disturbance check keeps the export, without the primary look
            (button.Background, button.Foreground) = (UiTheme.PrimaryBg(darkMode), UiTheme.PrimaryFg(darkMode));
        return button;
    }

    void DrawChart(double[] t, double[] target, double[] angle)
    {
        chart.Children.Clear();
        var (muted, hair) = (UiTheme.Muted(darkMode), UiTheme.Hairline(darkMode));
        const double left = 44, right = 24, top = 8, bottom = 24;
        var (w, h) = (chart.Width - left - right, chart.Height - top - bottom);
        var tMax = t.Length > 0 && t[^1] > 0 ? t[^1] : 1;
        var yMax = Math.Max(1.25, angle.Concat(target).DefaultIfEmpty(1).Max() * 1.05);
        var yMin = Math.Min(0, angle.DefaultIfEmpty(0).Min() * 1.05);
        Point At(double x, double y) => new(left + x / tMax * w, top + (yMax - y) / (yMax - yMin) * h);
        void Label(string s, double x, double y, TextAlignment align)
        {
            var tb = new TextBlock { Text = s, FontSize = 11, FontFamily = UiTheme.Mono, Foreground = muted, Width = 40, TextAlignment = align };
            Canvas.SetLeft(tb, x); Canvas.SetTop(tb, y); chart.Children.Add(tb);
        }
        foreach (var deg in new[] { 0.0, 10, 20 })
        {
            var y = At(0, deg / 20).Y;
            chart.Children.Add(new Line { StartPoint = new Point(left, y), EndPoint = new Point(left + w, y), Stroke = hair, StrokeThickness = 1 });
            Label($"{deg:0}°", 0, y - 8, TextAlignment.Right);
        }
        for (var s = 0.0; s <= tMax + 0.05; s += 0.4)
            Label($"{s.ToString("0.0", CultureInfo.InvariantCulture)} s", At(s, 0).X - 20, top + h + 6, TextAlignment.Center);
        Points Line(double[] y) => new(t.Select((x, i) => At(x, y[i])));
        chart.Children.Add(new Polyline { Points = Line(target), Stroke = muted, StrokeThickness = 1.5, StrokeDashArray = new AvaloniaList<double> { 4, 3 } });
        chart.Children.Add(new Polyline { Points = Line(angle), Stroke = UiTheme.Ccw, StrokeThickness = 2 });
    }
}
