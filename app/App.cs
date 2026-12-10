// The ArduMorph app: one view, shared by the desktop and the browser builds.
// The tuner is the ardumorph Python package (ardumorph/app.py). Each build gives App.Tuner.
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
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Controls.Shapes;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;
using Avalonia.Styling;
using Avalonia.Themes.Simple;
using Avalonia.Threading;

namespace ArduMorph;

/// <summary>Calls a function of ardumorph/app.py with a JSON list of arguments and an optional flight log. Returns {"result": ...} or {"error": ...}.
/// The desktop build stops the call when `stop` is cancelled.</summary>
public delegate Task<string> Tuner(string name, string arguments, byte[]? log, Action<double> progress, CancellationToken stop);

public class App : Application
{
    public static Tuner Tuner = null!;

    public override void Initialize()
    {
        Styles.Add(new SimpleTheme());
        RequestedThemeVariant = ThemeVariant.Light;
    }

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
            desktop.MainWindow = new Window { Title = "ArduMorph", Width = 1000, Height = 800, Content = new MainView() };
        else if (ApplicationLifetime is ISingleViewApplicationLifetime view)
            view.MainView = new MainView();
        base.OnFrameworkInitializationCompleted();
    }
}

public class MainView : UserControl
{
    // group, label, path in the specification, the app unit over the specification unit, number of values
    static readonly (string Group, string Label, string Path, double Scale, int Size)[] Fields =
    [
        ("main", "Frame size, motor to opposite motor (mm)", "frame.size_m", 1000, 1),
        ("main", "Weight ready to fly, with battery (kg)", "mass.min_kg", 1, 1),
        ("main", "Heaviest payload (kg)", "payload", 1, 1),
        ("main", "Motor stator diameter (mm)", "motor.stator_diameter_mm", 1, 1),
        ("main", "Motor stator height (mm)", "motor.stator_height_mm", 1, 1),
        ("main", "Motor KV", "motor.kv", 1, 1),
        ("main", "Propeller diameter (in)", "prop.diameter_in", 1, 1),
        ("main", "Propeller pitch (in)", "prop.pitch_in", 1, 1),
        ("main", "Propeller blades", "prop.blades", 1, 1),
        ("main", "Battery cells in series", "battery.cells", 1, 1),
        ("more", "Weight of one propeller (g)", "prop.mass_kg", 1000, 1),
        ("more", "Weight of one motor (g)", "motor.mass_kg", 1000, 1),
        ("more", "Weight of the battery (g)", "battery.mass_kg", 1000, 1),
        ("more", "Thrust of one motor at full throttle (g)", "prop.thrust_max_n", 101.97162, 1),
        ("more", "Payload centre: forward, right, down (mm)", "mass.payload_position_m", 1000, 3),
        ("more", "Inertia Ixx, Iyy, Izz from CAD (kg m²)", "mass.inertia_kgm2", 1, 3),
        ("wing", "Cruise airspeed (m/s)", "aero.cruise_ms", 1, 1),
    ];
    // the wing table: span (mm), area (dm²), angle to the rotor plane (deg), weight (g), centre forward, right, down (mm)
    static readonly (string Key, double Scale)[] WingColumns =
        [("span_m", 1000), ("area_m2", 100), ("incidence_deg", 1), ("mass_kg", 1000), ("position_m", 1000), ("position_m", 1000), ("position_m", 1000)];
    static readonly (string Name, int Class, int Type)[] Frames =
        [("Quad X", 1, 1), ("Quad X, Betaflight order", 1, 12), ("Quad +", 1, 0), ("Hexa X", 2, 1), ("Hexa +", 2, 0),
         ("Octa X", 3, 1), ("Octa +", 3, 0), ("X8, coaxial", 4, 1), ("Custom layout", 0, 0)];
    static readonly string[] Measured = ["motor.tau_s", "mass.inertia_kgm2", "prop.thrust_max_n"]; // from a flight log
    static readonly int Prop = Array.FindIndex(Fields, f => f.Path == "prop.diameter_in");
    static readonly bool Desktop = !OperatingSystem.IsBrowser(); // the training needs torch: desktop only
    const string Example = """
        {"name": "example", "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 2.1},
         "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4}}
        """;

    record MotorRow(Border Row, TextBlock Number, TextBox[] Position, ComboBox Spin, JsonObject Extra);

    JsonObject spec = new(); // the specification: it keeps the values that the form does not show
    string? model; // a trained surrogate model; null is the model of the package
    bool loading;
    int round, edits, selected = -1; // edits: changes of the form, to drop the result of an older form
    CancellationTokenSource stopping = new();
    readonly ComboBox frame = new() { ItemsSource = Frames.Select(f => f.Name).ToList(), SelectedIndex = 0, HorizontalAlignment = HorizontalAlignment.Stretch };
    readonly TextBox[][] boxes = [.. Fields.Select(f => Enumerable.Range(0, f.Size).Select(_ => new TextBox { Width = f.Size == 1 ? double.NaN : 64 }).ToArray())];
    readonly CheckBox telemetry = new() { Content = "My ESCs report motor RPM (bidirectional DShot or telemetry)" };
    readonly CheckBox hasWing = new() { Content = "This drone has a wing (QuadPlane tailsitter, ArduPlane)" };
    readonly List<MotorRow> rows = [];
    readonly List<TextBox[]> wingRows = [];
    readonly StackPanel wingTable = new();
    readonly StackPanel table = new();
    readonly StackPanel custom = new() { Spacing = 4, IsVisible = false };
    readonly Canvas drawing = new() { Width = 280, Height = 290, Background = Brushes.White };
    readonly Canvas view = new() { Width = 280, Height = 250, Background = Brushes.White };
    readonly Border viewBorder = new() { BorderBrush = Brushes.Black, BorderThickness = new Thickness(1), HorizontalAlignment = HorizontalAlignment.Left, IsVisible = false };
    readonly TextBlock about = new() { TextWrapping = TextWrapping.Wrap };
    readonly TextBlock facts = new() { TextWrapping = TextWrapping.Wrap };
    readonly SelectableTextBlock result = new() { TextWrapping = TextWrapping.Wrap };
    readonly Button tune = new() { Content = "Make the first-flight tune" };
    readonly Button stop = new() { Content = "Stop", IsVisible = false };
    readonly ProgressBar bar = new() { Maximum = 1, IsVisible = false, Foreground = Brushes.Black, Background = Brushes.White, BorderBrush = Brushes.Black, BorderThickness = new Thickness(1) };
    readonly WrapPanel files = new();
    readonly TextBox vehicles = new() { Text = "5000", Width = 80 }, seed = new() { Text = "0", Width = 80 };
    readonly TextBlock trained = new() { TextWrapping = TextWrapping.Wrap, Text = "Tunes use the model of the package." };
    readonly DispatcherTimer timer = new() { Interval = TimeSpan.FromMilliseconds(400) };

    // the drawing: motors (m), propeller diameter (m), motor test letters shown, scripting mixer; pixels per metre
    (double X, double Y, bool Cw)[] shown = [];
    double shownProp = 0.254, k = 1;
    bool shownLetters, shownLua;
    JsonArray? shownWings;
    double yaw = 1.0, tilt = 0.5; // rad, the angles of the 3D view
    Point? dragged;

    public MainView()
    {
        Grid Form(string group)
        {
            var form = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,200") };
            void Row(string label, Control input)
            {
                form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
                var text = new TextBlock { Text = label, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, 12, 6) };
                input.Margin = new Thickness(0, 0, 0, 6);
                Grid.SetRow(text, form.RowDefinitions.Count - 1);
                Grid.SetRow(input, form.RowDefinitions.Count - 1);
                Grid.SetColumn(input, 1);
                form.Children.Add(text);
                form.Children.Add(input);
            }
            if (group == "main") Row("Frame", frame);
            for (var i = 0; i < Fields.Length; i++)
                if (Fields[i].Group == group)
                    Row(Fields[i].Label, Fields[i].Size == 1 ? boxes[i][0] : new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Children = { boxes[i][0], boxes[i][1], boxes[i][2] } });
            return form;
        }
        static TextBlock Text(string text) => new() { Text = text, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 4, 0, 4) };

        custom.Children.AddRange([
            Text("Motor 1 is output 1 of the flight controller. Click the drawing to add a motor there. Click a motor to select it. Positions are from the centre of gravity."),
            new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Margin = new Thickness(26, 0, 0, 0),
                Children = { new TextBlock { Text = "Forward", Width = 70 }, new TextBlock { Text = "Right", Width = 70 }, new TextBlock { Text = "Down (mm)", Width = 70 }, new TextBlock { Text = "Spin" } } },
            table,
            Button("Add a motor", () => { AddRow([0, 0, 0], false); MotorsChanged(); Select(rows.Count - 1); return Task.CompletedTask; }),
        ]);
        var left = new StackPanel
        {
            Width = 480, Margin = new Thickness(0, 0, 24, 0),
            Children =
            {
                new WrapPanel { Children = { Button("Example", () => { Load(JsonNode.Parse(Example)!.AsObject()); return Task.CompletedTask; }), Button("Open...", Open), Button("Save...", Save) } },
                Form("main"),
                custom,
                Text("Take the stator size from the datasheet of the motor. The number in the name is often the stator size (2212 is 22 x 12 mm), but not always: a MAD 1005 has a 100 x 5 mm stator."),
                new Expander { Header = "More details (optional, for a better first tune)", HorizontalAlignment = HorizontalAlignment.Stretch, Content = new StackPanel { Children = {
                    Form("more"), telemetry,
                    Text("Empty boxes show the estimate. Inertia: take it from the mass properties of a CAD model with all parts and their real masses, about the centre of gravity with the battery and without payload, x forward, y right, z down. 1 kg m² = 1 000 000 kg mm²."),
                } } },
                new Expander { Header = "Wing", HorizontalAlignment = HorizontalAlignment.Stretch, Content = new StackPanel { Children = { hasWing, Form("wing"),
                    Text("One row for each wing. The first wing is the reference wing: its angle sets the fixed-wing frame of ArduPlane."),
                    WingHeader(),
                    wingTable,
                    Button("Add a wing", () => { AddWing(); Changed(); return Task.CompletedTask; }),
                    Text("A vehicle with a wing has no first-flight tune and no calibration from a flight log. The tune takes up to 10 minutes. Refer to docs/wing.md.") } } },
                new Expander { Header = "Train the model (advanced)", IsVisible = Desktop, HorizontalAlignment = HorizontalAlignment.Stretch, Content = new StackPanel { Children = {
                    Text("The model gives the start gains of each tune. Train it again only when you change the method. 5000 vehicles take hours without a GPU."),
                    new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Children = {
                        new TextBlock { Text = "Vehicles", VerticalAlignment = VerticalAlignment.Center }, vehicles, new TextBlock { Text = "Seed", VerticalAlignment = VerticalAlignment.Center }, seed } },
                    new WrapPanel { Margin = new Thickness(0, 6, 0, 0), Children = { Button("Train...", Train), Button("Use a model...", UseModel) } },
                    trained,
                } } },
            },
        };
        var right = new StackPanel
        {
            Width = 420, Spacing = 8,
            Children = { new Border { BorderBrush = Brushes.Black, BorderThickness = new Thickness(1), Child = drawing, HorizontalAlignment = HorizontalAlignment.Left },
                viewBorder, about, facts, tune, bar, stop, result, files, Button("Open flight log...", Log) },
        };
        viewBorder.Child = view;
        Content = new ScrollViewer { Content = new WrapPanel { Margin = new Thickness(12), Children = { left, right } } };

        frame.SelectionChanged += (_, _) =>
        {
            var isCustom = Frames[frame.SelectedIndex].Class == 0;
            boxes[0][0].IsEnabled = !isCustom; // the frame size
            custom.IsVisible = isCustom;
            if (isCustom && !loading) // start from the layout in the drawing
            {
                table.Children.Clear();
                rows.Clear();
                foreach (var m in shown) AddRow([m.X * 1000, m.Y * 1000, 0], m.Cw);
            }
            if (isCustom && !loading) spec.Remove("frame"); // a custom layout uses the scripting mixer
            Changed();
        };
        foreach (var box in boxes.SelectMany(b => b)) box.TextChanging += (_, _) => Changed(box); // TextChanged comes later, after Load
        telemetry.IsCheckedChanged += (_, _) => Changed();
        hasWing.IsCheckedChanged += (_, _) =>
        {
            if (hasWing.IsChecked == true && wingRows.Count == 0 && !loading) AddWing();
            Changed();
        };
        tune.Click += async (_, _) => await Safe(Tune);
        stop.Click += (_, _) => stopping.Cancel();
        drawing.PointerPressed += (_, e) => Click(e.GetPosition(drawing));
        view.PointerPressed += (_, e) => dragged = e.GetPosition(view);
        view.PointerReleased += (_, _) => dragged = null;
        view.PointerMoved += (_, e) =>
        {
            if (dragged is not Point from) return;
            var to = e.GetPosition(view);
            (yaw, tilt, dragged) = (yaw + (to.X - from.X) * 0.01, Math.Clamp(tilt + (to.Y - from.Y) * 0.01, -1.5, 1.5), to);
            DrawWing();
        };
        timer.Tick += async (_, _) => { timer.Stop(); await Safe(Check); };
        Changed();
    }

    Button Button(string text, Func<Task> click)
    {
        var button = new Button { Content = text, Margin = new Thickness(0, 0, 8, 8) };
        button.Click += async (_, _) => await Safe(click);
        return button;
    }

    /// <summary>Runs a click: an error shows in the result text and does not close the app.</summary>
    async Task Safe(Func<Task> click)
    {
        try { await click(); }
        catch (Exception e) { result.Text = $"Error: {e.Message}"; }
    }

    static string Show(double x) => x.ToString("0.#########", CultureInfo.InvariantCulture);

    static double? Number(string? text, double scale = 1) =>
        double.TryParse((text ?? "").Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out var x) && double.IsFinite(x) ? x / scale : null;

    static JsonNode? Get(JsonObject d, string path) => path.Split('.').Aggregate((JsonNode?)d, (node, key) => node is JsonObject o ? o[key] : null);

    static void Set(JsonObject d, string path, JsonNode? value)
    {
        var keys = path.Split('.');
        var table = keys.Length == 1 ? d : (d[keys[0]] ??= new JsonObject()).AsObject();
        if (value == null) table.Remove(keys[^1]);
        else table[keys[^1]] = value;
    }

    bool Custom => Frames[frame.SelectedIndex].Class == 0;

    /// <summary>The specification in the form, or the error of a field that is not a number.</summary>
    (JsonObject? Spec, string? Error) Read()
    {
        var d = spec.DeepClone().AsObject();
        var wing = hasWing.IsChecked == true;
        for (var i = 0; i < Fields.Length; i++)
        {
            var (group, label, path, scale, size) = Fields[i];
            if (group == "wing" && !wing) continue;
            var text = boxes[i].Select(b => (b.Text ?? "").Trim()).ToArray();
            var x = text.Select(t => Number(t, scale)).ToArray();
            if (text.All(t => t == "")) Set(d, path, null);
            else if (x.Any(v => v == null)) return (null, size == 1 ? $"{label}: enter a number." : $"{label}: enter the {size} numbers, or none.");
            else Set(d, path, size == 1 ? x[0] : new JsonArray([.. x.Select(v => JsonValue.Create(v!.Value))]));
        }
        d.Remove("wing"); // Load changed a [wing] table to [[wings]] and [aero]
        if (wing)
        {
            var wings = new JsonArray();
            for (var i = 0; i < wingRows.Count; i++)
            {
                var x = wingRows[i].Select((b, j) => Number(b.Text, WingColumns[j].Scale)).ToArray();
                if (x.Any(v => v == null)) return (null, $"Wing {i + 1}: enter the span, area, angle, weight and the forward, right and down positions.");
                var t = new JsonObject();
                for (var j = 0; j < 4; j++) t[WingColumns[j].Key] = x[j];
                t["position_m"] = new JsonArray([.. x.Skip(4).Select(v => JsonValue.Create(v!.Value))]);
                wings.Add((JsonNode)t);
            }
            d["wings"] = wings;
        }
        else
        {
            d.Remove("wings");
            d.Remove("aero");
        }
        Set(d, "esc.telemetry", telemetry.IsChecked == true ? JsonValue.Create(true) : null);
        if (d["esc"] is JsonObject { Count: 0 }) d.Remove("esc");
        var payload = (double?)d["payload"];
        d.Remove("payload");
        Set(d, "mass.max_kg", payload + (double?)Get(d, "mass.min_kg"));
        var (_, kind, type) = Frames[frame.SelectedIndex];
        if (kind == 0)
        {
            Set(d, "frame.size_m", null);
            var motors = new JsonArray();
            for (var i = 0; i < rows.Count; i++)
            {
                var p = rows[i].Position.Select(b => Number(b.Text, 1000)).ToArray();
                if (p.Any(v => v == null)) return (null, $"Motor {i + 1}: enter the forward, right and down positions in mm.");
                var m = rows[i].Extra.DeepClone().AsObject();
                m["position_m"] = new JsonArray([.. p.Select(v => JsonValue.Create(v!.Value))]);
                m["spin"] = rows[i].Spin.SelectedIndex == 1 ? "cw" : "ccw";
                motors.Add((JsonNode)m); // the non-generic Add: safe to trim
            }
            d["motors"] = motors;
        }
        else
        {
            d.Remove("motors");
            Set(d, "frame.class", kind);
            Set(d, "frame.type", type);
        }
        if (d["frame"] is JsonObject { Count: 0 }) d.Remove("frame");
        return (d, null);
    }

    void Load(JsonObject d)
    {
        var index = d["motors"] != null ? Frames.Length - 1 : Array.FindIndex(Frames, f => f.Class == (int?)(double?)Get(d, "frame.class") && f.Type == (int?)(double?)Get(d, "frame.type"));
        if (index < 0)
        {
            facts.Text = "The app does not have this frame class and type. Use a custom layout ([[motors]]) or the command line.";
            return;
        }
        edits++;
        loading = true;
        if (d["wing"] is JsonObject one) // one [wing] table: the app shows it as a wing table, and writes [[wings]] with [aero]
        {
            var aero = new JsonObject();
            foreach (var key in new[] { "cruise_ms", "cd0", "body_drag_area_m2" })
                if (one[key] is JsonNode v) aero[key] = v.DeepClone();
            d["aero"] = aero;
            d["wings"] = new JsonArray(one.DeepClone());
            d.Remove("wing");
        }
        spec = d;
        table.Children.Clear();
        rows.Clear();
        wingTable.Children.Clear();
        wingRows.Clear();
        foreach (var w in (d["wings"] as JsonArray ?? []).OfType<JsonObject>()) AddWing(w);
        foreach (var m in (d["motors"] as JsonArray ?? []).OfType<JsonObject>())
        {
            var extra = m.DeepClone().AsObject();
            extra.Remove("position_m");
            extra.Remove("spin");
            AddRow([.. (m["position_m"] as JsonArray ?? []).Select(x => (double)x! * 1000)], (string?)m["spin"] == "cw", extra);
        }
        frame.SelectedIndex = index;
        for (var i = 0; i < Fields.Length; i++)
        {
            var (_, _, path, scale, size) = Fields[i];
            var node = Get(d, path);
            double?[] x = path == "payload" ? [(double?)Get(d, "mass.max_kg") - (double?)Get(d, "mass.min_kg")]
                : size == 1 ? [(double?)node] : node is JsonArray a ? [.. a.Select(v => (double?)v)] : new double?[size];
            for (var j = 0; j < size; j++) boxes[i][j].Text = x[j] is double v ? Show(v * scale) : "";
        }
        telemetry.IsChecked = (bool?)Get(d, "esc.telemetry") == true;
        hasWing.IsChecked = wingRows.Count > 0;
        loading = false;
        selected = -1;
        tune.Content = Get(d, "motor.tau_s") == null ? "Make the first-flight tune" : "Make the final tune";
        Renumber();
        files.Children.Clear();
        result.Text = "";
        if (Custom) DrawTable();
        timer.Stop();
        timer.Start();
    }

    void Changed(TextBox? source = null)
    {
        if (loading) return;
        edits++;
        result.Text = "";
        if (Get(spec, "motor.tau_s") != null) // calibrated from a flight log
        {
            foreach (var p in Measured) Set(spec, p, null);
            loading = true;
            foreach (var b in Fields.Select((f, i) => (f.Path, i)).Where(f => Measured.Contains(f.Path)).SelectMany(f => boxes[f.i]).Where(b => b != source))
                b.Text = ""; // the measured inertia and thrust
            loading = false;
            result.Text = "The drone changed, so the values from the flight log are removed.";
            tune.Content = "Make the first-flight tune";
        }
        files.Children.Clear();
        if (Custom) DrawTable();
        timer.Stop();
        timer.Start();
    }

    // --- the custom motor table, linked to the drawing ---

    void AddRow(double[] mm, bool cw, JsonObject? extra = null)
    {
        var position = mm.Concat([0, 0, 0]).Take(3).Select(v => new TextBox { Width = 70, Text = Show(Math.Round(v, 1)) }).ToArray();
        var spin = new ComboBox { ItemsSource = new[] { "CCW", "CW" }, SelectedIndex = cw ? 1 : 0, Width = 70 };
        var number = new TextBlock { Width = 22, VerticalAlignment = VerticalAlignment.Center, Text = $"{rows.Count + 1}" };
        var panel = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4 };
        var row = new MotorRow(new Border { Child = panel, Padding = new Thickness(0, 1) }, number, position, spin, extra ?? new JsonObject());
        var remove = new Button { Content = "Remove" };
        remove.Click += (_, _) =>
        {
            table.Children.Remove(row.Row);
            rows.Remove(row);
            selected = -1;
            MotorsChanged();
        };
        panel.Children.AddRange([number, .. position, spin, remove]);
        foreach (var control in panel.Children) control.GotFocus += (_, _) => Select(rows.IndexOf(row));
        foreach (var box in position) box.TextChanging += (_, _) => MotorsChanged();
        spin.SelectionChanged += (_, _) => MotorsChanged();
        rows.Add(row);
        table.Children.Add(row.Row);
    }

    // --- the wing table ---

    static StackPanel WingHeader()
    {
        var header = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4 };
        header.Children.AddRange(new[] { "Span mm", "Area dm²", "Angle °", "Weight g", "Fwd mm", "Right mm", "Down mm" }.Select(t => new TextBlock { Text = t, Width = 50, FontSize = 11 }));
        return header;
    }

    void AddWing(JsonObject? w = null)
    {
        double?[] x = w == null ? new double?[7] : [.. WingColumns.Take(4).Select(c => (double?)w[c.Key]), .. (w["position_m"] as JsonArray ?? [null, null, null]).Select(v => (double?)v)];
        var boxes = WingColumns.Select((c, j) => new TextBox { Width = 50, Text = x.ElementAtOrDefault(j) is double v ? Show(v * c.Scale) : "" }).ToArray();
        var remove = new Button { Content = "Remove" };
        var row = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Margin = new Thickness(0, 1) };
        row.Children.AddRange([.. boxes, remove]);
        remove.Click += (_, _) =>
        {
            wingTable.Children.Remove(row);
            wingRows.Remove(boxes);
            Changed();
        };
        foreach (var box in boxes) box.TextChanging += (_, _) => Changed();
        wingRows.Add(boxes);
        wingTable.Children.Add(row);
    }

    void MotorsChanged()
    {
        if (loading) return;
        spec.Remove("frame"); // a file can give [frame] with [[motors]]; an edited table uses the scripting mixer
        Renumber();
        Changed();
    }

    void Renumber()
    {
        for (var i = 0; i < rows.Count; i++) rows[i].Number.Text = $"{i + 1}";
    }

    /// <summary>Draws the motors of the table at once, without the tuner.</summary>
    void DrawTable()
    {
        // every row, also one with a number not complete yet: the index in the drawing is the row index
        var m = rows.Select(r => (Number(r.Position[0].Text, 1000) ?? 0, Number(r.Position[1].Text, 1000) ?? 0, r.Spin.SelectedIndex == 1)).ToArray();
        Draw(m, (Number(boxes[Prop][0].Text) ?? 10) * 0.0254, false, spec["frame"] == null);
    }

    void Click(Point p)
    {
        var hit = Enumerable.Range(0, shown.Length).Where(i => Math.Abs(140 + shown[i].Y * k - p.X) + Math.Abs(160 - shown[i].X * k - p.Y) < 1.4 * Radius).ToList();
        if (hit.Count > 0 || !Custom)
        {
            Select(hit.Count > 0 ? hit[^1] : -1);
            return;
        }
        AddRow([Math.Round((160 - p.Y) / k * 100) * 10, Math.Round((p.X - 140) / k * 100) * 10, 0], rows.Count > 0 && rows[^1].Spin.SelectedIndex == 0); // 10 mm steps; the spin alternates
        MotorsChanged();
        Select(rows.Count - 1);
    }

    void Select(int i)
    {
        selected = i;
        Redraw();
    }

    // --- the tuner ---

    async Task<(JsonNode? Result, string? Error)> Call(string name, JsonNode?[] arguments, byte[]? log = null, CancellationToken stop = default)
    {
        var reply = JsonNode.Parse(await App.Tuner(name, new JsonArray(arguments).ToJsonString(), log, x => Dispatcher.UIThread.Post(() => bar.Value = x), stop))!;
        return (reply["result"], reply["details"] is { } details ? $"{reply["error"]}\n{details}" : (string?)reply["error"]);
    }

    /// <summary>Runs a long call with the progress bar and, on the desktop, the Stop button.</summary>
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
        if (!(bool)c["wing"]!) tune.Content = Get(d!, "motor.tau_s") == null ? "Make the first-flight tune" : "Make the final tune";
        else tune.Content = "Make the tune";
        Draw(Motors(c), (double)c["prop_m"]!, false, (bool)c["lua_mixer"]!);
    }

    static (double X, double Y, bool Cw)[] Motors(JsonNode c) => [.. c["motors"]!.AsArray().Select(n => ((double)n!["x"]!, (double)n["y"]!, (string?)n["spin"] == "cw"))];

    async Task Tune()
    {
        var (d, error) = Read();
        if (d == null)
        {
            result.Text = error;
            return;
        }
        var wing = d["wings"] != null;
        var first = Get(d, "motor.tau_s") == null && !wing;
        var mine = edits;
        files.Children.Clear();
        result.Text = wing ? "Tuning. This takes up to 10 minutes." : "Tuning. This takes up to a minute.";
        var (r, problem) = await Long("tune", [d, JsonValue.Create(first), model == null ? null : JsonValue.Create(model)], !wing); // JsonValue.Create: the browser build has no reflection for Add<T>
        if (mine != edits) problem = "The drone changed during the tune. Make the tune again.";
        if (r == null || mine != edits)
        {
            result.Text = problem;
            return;
        }
        string?[] lines =
        [
            wing ? "Tune for ArduPlane 4.7, QuadPlane tailsitter." : first ? "First-flight tune. It is a little softer than the final tune, so small errors in your values do no harm." : "Final tune, corrected with your flight log.",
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
        if (!tune.IsEnabled)
        {
            result.Text = "Wait until the tune or the training ends.";
            return;
        }
        var (d, error) = Read();
        var picked = d == null ? [] : await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("Flight log") { Patterns = ["*.bin", "*.BIN"] }] });
        if (d == null || picked.Count == 0)
        {
            result.Text = error ?? result.Text;
            return;
        }
        await using var stream = await picked[0].OpenReadAsync();
        using var bytes = new MemoryStream();
        await stream.CopyToAsync(bytes);
        result.Text = "Reading the flight log.";
        var mine = edits;
        var (r, problem) = await Call("calibrate", [d], bytes.ToArray());
        if (mine != edits) problem = "The drone changed while the log was read. Open the flight log again.";
        if (r == null || mine != edits)
        {
            result.Text = problem;
            return;
        }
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
        if (r == null)
        {
            trained.Text = problem;
            return;
        }
        model = (string)r["path"]!;
        trained.Text = $"Trained on {r["vehicles"]} vehicles ({r["dropped"]} did not meet the margin limits). Tunes now use {model}.";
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

    // --- the drawing ---

    double Radius => Math.Max(shownProp / 2 * k, 18);

    void Draw((double X, double Y, bool Cw)[] motors, double prop, bool letters, bool lua)
    {
        (shown, shownProp, shownLetters, shownLua) = (motors, prop, letters, lua);
        Redraw();
    }

    /// <summary>Top view, front up. Each motor: output number, spin and, after a tune, the letter of the Mission Planner motor test.</summary>
    void Redraw()
    {
        drawing.Children.Clear();
        if (selected >= shown.Length) selected = -1;
        for (var j = 0; j < rows.Count; j++) rows[j].Row.Background = j == selected ? Brushes.LightGray : null;
        var m = shown;
        k = 115 / (Math.Max(m.Select(p => Math.Sqrt(p.X * p.X + p.Y * p.Y)).DefaultIfEmpty(0).Max(), 0.1) + shownProp / 2);
        // the motor test goes clockwise from the front; with the scripting mixer it goes in output order
        var test = Enumerable.Range(0, m.Length).OrderBy(i => shownLua ? 0 : Math.Round((Math.Atan2(m[i].Y, m[i].X) * 180 / Math.PI + 360) % 360)).ThenBy(i => i).ToList();
        string Letter(int i) => shownLetters ? $" {(char)('A' + test.IndexOf(i))}" : "";
        void Add(Control control, double x, double y)
        {
            Canvas.SetLeft(control, x);
            Canvas.SetTop(control, y);
            drawing.Children.Add(control);
        }
        Add(new TextBlock { Text = "Front", Width = 280, TextAlignment = TextAlignment.Center }, 0, 2);
        (double X, double Y) At(int i) => (140 + m[i].Y * k, 160 - m[i].X * k);
        for (var i = 0; i < m.Length; i++)
            drawing.Children.Add(new Line { StartPoint = new Point(140, 160), EndPoint = new Point(At(i).X, At(i).Y), Stroke = Brushes.Black, StrokeThickness = 1 });
        for (var i = 0; i < m.Length; i++)
        {
            var (x, y) = At(i);
            var r = Radius;
            var pair = Enumerable.Range(0, m.Length).Where(j => Math.Abs(m[j].X - m[i].X) + Math.Abs(m[j].Y - m[i].Y) < 1e-3).ToList(); // coaxial motors share a place
            if (pair[0] == i)
                Add(new Ellipse { Width = 2 * r, Height = 2 * r, Stroke = Brushes.Black, StrokeThickness = pair.Contains(selected) ? 3 : 1, Fill = Brushes.White }, x - r, y - r);
            Add(new TextBlock { Text = $"{i + 1}{Letter(i)} {(m[i].Cw ? "CW" : "CCW")}", Width = 80, TextAlignment = TextAlignment.Center, FontWeight = i == selected ? FontWeight.Bold : FontWeight.Normal },
                x - 40, y - 9 + (pair.Count > 1 ? (pair[0] == i ? -9 : 9) : 0));
        }
        DrawWing();
        if (selected < 0) about.Text = Custom ? "Click the drawing to add a motor. Click a motor to select it." : m.Length > 0 ? "Click a motor to see where it is." : "";
        else
        {
            var (fx, fy, cw) = m[selected];
            about.Text = $"Motor {selected + 1}{(shownLetters ? $", motor test letter{Letter(selected)}" : "")}: {Math.Abs(fx) * 1000:0} mm {(fx >= 0 ? "forward" : "back")}, "
                         + $"{Math.Abs(fy) * 1000:0} mm {(fy >= 0 ? "right" : "left")}. It turns {(cw ? "clockwise" : "counter-clockwise")} when you look from above.";
        }
    }

    /// <summary>3D wireframe of a vehicle with wings: rotor discs, arms, each wing (thick line: leading edge) and the front.
    /// Drag the view to turn it. The motors are drawn in the rotor plane.</summary>
    void DrawWing()
    {
        view.Children.Clear();
        viewBorder.IsVisible = shownWings is { Count: > 0 };
        if (shownWings is not { Count: > 0 } wings) return;
        var reach = shown.Select(m => Math.Sqrt(m.X * m.X + m.Y * m.Y)).DefaultIfEmpty(0.1).Max() + shownProp / 2;
        var lines = new List<((double X, double Y, double Z)[] Points, double Width)> { ([(0, 0, 0), (reach, 0, 0)], 1) };
        var plates = new List<(double X, double Y, double Z)[]>();
        foreach (var w in wings.OfType<JsonObject>())
        {
            double N(string key) => w[key] is JsonValue v && v.TryGetValue(out double x) ? x : 0;
            double span = N("span_m"), chord = N("area_m2") / Math.Max(span, 1e-6), a = N("incidence_deg") * Math.PI / 180;
            double[] c = w["position_m"] is JsonArray { Count: 3 } p ? [.. p.Select(x => x is JsonValue v && v.TryGetValue(out double d) ? d : 0)] : [0, 0, 0];
            var (ux, uz) = (Math.Cos(a), -Math.Sin(a)); // the chord, to the leading edge
            (double X, double Y, double Z) Wing(double along, double side) => (c[0] + along * chord / 2 * ux, c[1] + side * span / 2, c[2] + along * chord / 2 * uz);
            plates.Add([Wing(1, 1), Wing(-1, 1), Wing(-1, -1), Wing(1, -1)]);
            lines.Add(([Wing(1, -1), Wing(1, 1)], 3));
            lines.Add((plates[^1], 1));
        }
        foreach (var m in shown)
        {
            lines.Add(([(0, 0, 0), (m.X, m.Y, 0)], 1));
            lines.Add(([.. Enumerable.Range(0, 25).Select(i => (m.X + shownProp / 2 * Math.Cos(i * Math.PI / 12), m.Y + shownProp / 2 * Math.Sin(i * Math.PI / 12), 0.0))], 1));
        }
        // orthographic projection: screen right and screen down, as body vectors (x forward, y right, z down)
        var (cy, sy, ct, st) = (Math.Cos(yaw), Math.Sin(yaw), Math.Cos(tilt), Math.Sin(tilt));
        (double X, double Y) Project((double X, double Y, double Z) q) => (cy * q.X + sy * q.Y, -sy * st * q.X + cy * st * q.Y + ct * q.Z);
        // one scale and centre for all angles, from the 3D points: the view turns as a rigid body
        var all = lines.SelectMany(l => l.Points).ToList();
        (double X, double Y, double Z) mid = (all.Average(q => q.X), all.Average(q => q.Y), all.Average(q => q.Z));
        var scale = 112 / Math.Max(all.Max(q => Math.Sqrt(Math.Pow(q.X - mid.X, 2) + Math.Pow(q.Y - mid.Y, 2) + Math.Pow(q.Z - mid.Z, 2))), 1e-6);
        Point Screen((double X, double Y, double Z) q)
        {
            var (x, y) = Project((q.X - mid.X, q.Y - mid.Y, q.Z - mid.Z));
            return new Point(140 + x * scale, 134 + y * scale);
        }
        foreach (var plate in plates)
            view.Children.Add(new Polygon { Points = [.. plate.Select(Screen)], Fill = Brushes.LightGray, Opacity = 0.6 });
        foreach (var (points, width) in lines)
            view.Children.Add(new Polyline { Points = [.. points.Select(Screen)], Stroke = Brushes.Black, StrokeThickness = width });
        var front = Screen((reach, 0, 0));
        var label = new TextBlock { Text = "Front" };
        Canvas.SetLeft(label, Math.Min(front.X + 4, 240));
        Canvas.SetTop(label, front.Y - 10);
        view.Children.Add(label);
        var title = new TextBlock { Text = "3D view: drag to turn. Thick line: leading edge." };
        Canvas.SetLeft(title, 4);
        Canvas.SetTop(title, 2);
        view.Children.Add(title);
    }
}
