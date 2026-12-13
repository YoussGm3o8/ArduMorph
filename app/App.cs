// The ArduMorph app: main view fields, layout construction, and event wiring.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Styling;
using Avalonia.Themes.Simple;
using Avalonia.Threading;

namespace ArduMorph;

/// <summary>Calls a function of ardumorph/app.py with a JSON list of arguments and an optional flight log. Returns {"result": ...} or {"error": ...}.</summary>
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

public partial class MainView : UserControl
{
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
    static readonly (string Key, double Scale)[] WingColumns =
        [("span_m", 1000), ("area_m2", 100), ("incidence_deg", 1), ("mass_kg", 1000), ("position_m", 1000), ("position_m", 1000), ("position_m", 1000)];
    static readonly (string Name, int Class, int Type)[] Frames =
        [("Quad X", 1, 1), ("Quad X, Betaflight order", 1, 12), ("Quad X, BF reversed", 1, 18), ("Quad +", 1, 0),
         ("Quad H", 1, 3), ("Quad V", 1, 2), ("Quad DJI X", 1, 13), ("Quad CW X", 1, 14), ("Quad Y4", 1, 19),
         ("Hexa X", 2, 1), ("Hexa +", 2, 0), ("Hexa H", 2, 3), ("Hexa DJI X", 2, 13), ("Hexa CW X", 2, 14),
         ("Octa X", 3, 1), ("Octa +", 3, 0), ("Octa H", 3, 3), ("Octa V", 3, 2), ("Octa I", 3, 15), ("Octa DJI X", 3, 13), ("Octa CW X", 3, 14),
         ("X8, coaxial", 4, 1), ("OctaQuad +", 4, 0), ("OctaQuad H", 4, 3), ("OctaQuad BF X", 4, 12), ("OctaQuad BF X Rev", 4, 18),
         ("Y6A", 5, 0), ("Y6B", 5, 10), ("Y6F", 5, 11),
         ("DodecaHexa +", 12, 0), ("DodecaHexa X", 12, 1), ("Deca +", 14, 0), ("Deca X", 14, 1),
         ("Tricopter", 7, 0), ("SingleCopter", 8, 0), ("CoaxCopter", 9, 0), ("Bicopter", 10, 0),
         ("Custom layout", 0, 0)];
    static readonly string[] Measured = ["motor.tau_s", "mass.inertia_kgm2", "prop.thrust_max_n"];
    static readonly int Prop = Array.FindIndex(Fields, f => f.Path == "prop.diameter_in");
    static readonly bool Desktop = !OperatingSystem.IsBrowser();
    const string Example = """
        {"name": "example", "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 2.1},
         "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4}}
        """;

    record MotorRow(Border Row, TextBlock Number, TextBox[] Position, ComboBox Spin, JsonObject Extra);

    JsonObject spec = new();
    string? model;
    bool loading;
    int round, edits, selected = -1;
    CancellationTokenSource stopping = new();
    readonly ComboBox frame = new() { ItemsSource = Frames.Select(f => f.Name).ToList(), SelectedIndex = 0, HorizontalAlignment = HorizontalAlignment.Stretch };
    readonly TextBox[][] boxes = [.. Fields.Select(f => Enumerable.Range(0, f.Size).Select(_ => new TextBox { Width = f.Size == 1 ? double.NaN : 64 }).ToArray())];
    readonly CheckBox telemetry = new() { Content = "My ESCs report motor RPM (bidirectional DShot or telemetry)" };
    readonly CheckBox hasWing = new() { Content = "This vehicle has a wing (QuadPlane, tailsitter, or fixed-wing)" };
    readonly List<MotorRow> rows = [];
    readonly List<TextBox[]> wingRows = [];
    readonly StackPanel wingTable = new(), table = new(), custom = new() { Spacing = 4, IsVisible = false };
    readonly Canvas drawing = new() { Width = 280, Height = 290, Background = Brushes.White };
    readonly Canvas view = new() { Width = 280, Height = 250, Background = Brushes.White };
    readonly Border viewBorder = new() { BorderBrush = Brushes.Black, BorderThickness = new Thickness(1), HorizontalAlignment = HorizontalAlignment.Left, IsVisible = false };
    readonly TextBlock about = new() { TextWrapping = TextWrapping.Wrap }, facts = new() { TextWrapping = TextWrapping.Wrap };
    readonly SelectableTextBlock result = new() { TextWrapping = TextWrapping.Wrap };
    readonly Button tune = new() { Content = "Make the first-flight tune" }, stop = new() { Content = "Stop", IsVisible = false };
    readonly ProgressBar bar = new() { Maximum = 1, IsVisible = false, Foreground = Brushes.Black, Background = Brushes.White, BorderBrush = Brushes.Black, BorderThickness = new Thickness(1) };
    readonly WrapPanel files = new();
    readonly TextBox vehicles = new() { Text = "5000", Width = 80 }, seed = new() { Text = "0", Width = 80 };
    readonly TextBlock trained = new() { TextWrapping = TextWrapping.Wrap, Text = "Tunes use the model of the package." };
    readonly DispatcherTimer timer = new() { Interval = TimeSpan.FromMilliseconds(400) };

    (double X, double Y, bool Cw)[] shown = [];
    double shownProp = 0.254, k = 1, yaw = 1.0, tilt = 0.5;
    bool shownLetters, shownLua;
    JsonArray? shownWings;
    Point? dragged;

    public MainView()
    {
        BuildLayout();
        WireEvents();
        Changed();
    }

    Grid BuildForm(string group)
    {
        var form = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,200") };
        if (group == "main") AddRowToForm(form, "Frame", frame);
        for (var i = 0; i < Fields.Length; i++)
            if (Fields[i].Group == group)
                AddRowToForm(form, Fields[i].Label, Fields[i].Size == 1
                    ? boxes[i][0]
                    : new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Children = { boxes[i][0], boxes[i][1], boxes[i][2] } });
        return form;
    }

    static void AddRowToForm(Grid form, string label, Control input)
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

    static TextBlock InfoText(string text) => new() { Text = text, TextWrapping = TextWrapping.Wrap, Margin = new Thickness(0, 4, 0, 4) };

    void BuildLayout()
    {
        custom.Children.AddRange([
            InfoText("Motor 1 is output 1 of the flight controller. Click the drawing to add a motor there. Click a motor to select it. Positions are from the centre of gravity."),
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
                BuildForm("main"), custom,
                InfoText("Take the stator size from the datasheet of the motor. The number in the name is often the stator size (2212 is 22 x 12 mm), but not always: a MAD 1005 has a 100 x 5 mm stator."),
                new Expander { Header = "More details (optional, for a better first tune)", HorizontalAlignment = HorizontalAlignment.Stretch, Content = new StackPanel { Children = {
                    BuildForm("more"), telemetry,
                    InfoText("Empty boxes show the estimate. Inertia: take it from the mass properties of a CAD model with all parts and their real masses, about the centre of gravity with the battery and without payload, x forward, y right, z down. 1 kg m² = 1 000 000 kg mm²."),
                } } },
                new Expander { Header = "Wing", HorizontalAlignment = HorizontalAlignment.Stretch, Content = new StackPanel { Children = { hasWing, BuildForm("wing"),
                    InfoText("One row for each wing. The first wing is the reference wing: its angle sets the fixed-wing frame of ArduPlane."),
                    WingHeader(), wingTable,
                    Button("Add a wing", () => { AddWing(); Changed(); return Task.CompletedTask; }),
                    InfoText("Use hover logs to calibrate VTOL frames, or check docs/wing.md for fixed-wing options.") } } },
                new Expander { Header = "Train the model (advanced)", IsVisible = Desktop, HorizontalAlignment = HorizontalAlignment.Stretch, Content = new StackPanel { Children = {
                    InfoText("The model gives the start gains of each tune. Train it again only when you change the method. 5000 vehicles take hours without a GPU."),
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
    }

    void WireEvents()
    {
        frame.SelectionChanged += (_, _) =>
        {
            var isCustom = Frames[frame.SelectedIndex].Class == 0;
            boxes[0][0].IsEnabled = !isCustom;
            custom.IsVisible = isCustom;
            if (isCustom && !loading)
            {
                table.Children.Clear();
                rows.Clear();
                foreach (var m in shown) AddRow([m.X * 1000, m.Y * 1000, 0], m.Cw);
                spec.Remove("frame");
            }
            Changed();
        };
        foreach (var box in boxes.SelectMany(b => b)) box.TextChanging += (_, _) => Changed(box);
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
    }

    Button Button(string text, Func<Task> click)
    {
        var button = new Button { Content = text, Margin = new Thickness(0, 0, 8, 8) };
        button.Click += async (_, _) => await Safe(click);
        return button;
    }

    async Task Safe(Func<Task> click)
    {
        try { await click(); }
        catch (OperationCanceledException) { result.Text = "Stopped."; }
        catch (Exception error) { result.Text = error.Message; }
    }
}
