// ArduMorph native split-pane workbench: top toolbar, left property inspector, center blueprint viewport, bottom output drawer.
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
using Avalonia.Threading;

namespace ArduMorph;

/// <summary>Calls a function of ardumorph/app.py with a JSON list of arguments and an optional flight log. Returns {"result": ...} or {"error": ...}.</summary>
public delegate Task<string> Tuner(string name, string arguments, byte[]? log, Action<double> progress, CancellationToken stop);

public class App : Application
{
    public static Tuner Tuner = null!;

    public override void Initialize() => UiTheme.ApplyTo(this);

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
            desktop.MainWindow = new Window { Title = "ArduMorph", Width = 1220, Height = 820, MinWidth = 860, MinHeight = 600, Content = new MainView() };
        else if (ApplicationLifetime is ISingleViewApplicationLifetime view)
            view.MainView = new MainView();
        base.OnFrameworkInitializationCompleted();
    }
}

public partial class MainView : UserControl
{
    static readonly (string Group, string Label, string Unit, string Path, double Scale, int Size)[] Fields =
    [
        ("frame", "Size (motor-to-motor)", "mm", "frame.size_m", 1000, 1),
        ("frame", "Takeoff weight (no payload)", "kg", "mass.min_kg", 1, 1),
        ("frame", "Max payload", "kg", "payload", 1, 1),
        ("prop", "Stator diameter", "mm", "motor.stator_diameter_mm", 1, 1),
        ("prop", "Stator height", "mm", "motor.stator_height_mm", 1, 1),
        ("prop", "Motor KV", "KV", "motor.kv", 1, 1),
        ("prop", "Propeller diameter", "in", "prop.diameter_in", 1, 1),
        ("prop", "Propeller pitch", "in", "prop.pitch_in", 1, 1),
        ("prop", "Propeller blades", "", "prop.blades", 1, 1),
        ("prop", "Battery series cells", "S", "battery.cells", 1, 1),
        ("more", "Control loop rate", "Hz", "controller.loop_hz", 1, 1),
        ("more", "One propeller mass", "g", "prop.mass_kg", 1000, 1),
        ("more", "One motor mass", "g", "motor.mass_kg", 1000, 1),
        ("more", "Battery mass", "g", "battery.mass_kg", 1000, 1),
        ("more", "Max thrust per motor", "g", "prop.thrust_max_n", 101.97162, 1),
        ("more", "Payload CG (fwd, right, dn)", "mm", "mass.payload_position_m", 1000, 3),
        ("more", "CAD inertia (Ixx, Iyy, Izz)", "kg·m²", "mass.inertia_kgm2", 1, 3),
        ("wing", "Cruise airspeed", "m/s", "aero.cruise_ms", 1, 1),
    ];
    static readonly (string Key, double Scale)[] WingColumns =
        [("span_m", 1000), ("area_m2", 100), ("incidence_deg", 1), ("mass_kg", 1000), ("position_m", 1000), ("position_m", 1000), ("position_m", 1000)];
    static readonly (string Name, int Class, int Type)[] Frames =
        [("Quad X", 1, 1), ("Quad X (Betaflight)", 1, 12), ("Quad X (BF Rev)", 1, 18), ("Quad +", 1, 0),
         ("Quad H", 1, 3), ("Quad V", 1, 2), ("Quad DJI X", 1, 13), ("Quad CW X", 1, 14), ("Quad Y4", 1, 19),
         ("Hexa X", 2, 1), ("Hexa +", 2, 0), ("Hexa H", 2, 3), ("Hexa DJI X", 2, 13), ("Hexa CW X", 2, 14),
         ("Octa X", 3, 1), ("Octa +", 3, 0), ("Octa H", 3, 3), ("Octa V", 3, 2), ("Octa I", 3, 15), ("Octa DJI X", 3, 13), ("Octa CW X", 3, 14),
         ("X8 Coaxial", 4, 1), ("OctaQuad +", 4, 0), ("OctaQuad H", 4, 3), ("OctaQuad BF X", 4, 12), ("OctaQuad BF X Rev", 4, 18),
         ("Y6A", 5, 0), ("Y6B", 5, 10), ("Y6F", 5, 11),
         ("DodecaHexa +", 12, 0), ("DodecaHexa X", 12, 1), ("Deca +", 14, 0), ("Deca X", 14, 1),
         ("Tricopter", 7, 0), ("SingleCopter", 8, 0), ("CoaxCopter", 9, 0), ("Bicopter", 10, 0),
         ("Custom layout", 0, 0)];
    static readonly string[] Measured = ["motor.tau_s", "mass.inertia_kgm2", "prop.thrust_max_n"];
    static readonly int Prop = Array.FindIndex(Fields, f => f.Path == "prop.diameter_in");
    static readonly bool Desktop = !OperatingSystem.IsBrowser();

    record MotorRow(Border Row, TextBlock Number, TextBox[] Position, ComboBox Spin, JsonObject Extra);
    record OverrideRow(Panel Row, TextBox Index, TextBox PropIn, TextBox PitchIn, TextBox Kv, TextBox StatorD, TextBox StatorH);

    JsonObject spec = new();
    string? model;
    bool loading, darkMode;
    int round, edits, selected = -1;
    CancellationTokenSource stopping = new();

    readonly ComboBox preset = new() { ItemsSource = PresetNames, SelectedIndex = 0, Width = 185, FontSize = 12, MinHeight = 28, Padding = new Thickness(8, 3) };
    readonly ComboBox frame = new() { ItemsSource = Frames.Select(f => f.Name).ToList(), SelectedIndex = 0, HorizontalAlignment = HorizontalAlignment.Stretch, FontSize = 12, MinHeight = 28, Padding = new Thickness(8, 3) };
    readonly TextBox[][] boxes = [.. Fields.Select(f => Enumerable.Range(0, f.Size).Select(_ => new TextBox
    {
        Width = f.Size == 1 ? 84 : 52, MinHeight = 26, Height = 26, FontSize = 12, FontFamily = UiTheme.Mono,
        Padding = new Thickness(6, 3), HorizontalContentAlignment = HorizontalAlignment.Right, VerticalContentAlignment = VerticalAlignment.Center,
    }).ToArray())];
    readonly CheckBox fastRate = new() { Content = "Fast rate loop (FSTRATE_ENABLE)", FontSize = 12 };
    readonly CheckBox telemetry = new() { Content = "ESC RPM telemetry / DShot", FontSize = 12 };
    readonly CheckBox hasWing = new() { Content = "Enable wings (ArduPlane 4.7)", FontSize = 12 };
    readonly List<MotorRow> rows = [];
    readonly List<OverrideRow> overrideRows = [];
    readonly List<TextBox[]> wingRows = [];
    readonly StackPanel wingTable = new() { Spacing = 4 }, table = new() { Spacing = 4 }, overrideTable = new() { Spacing = 4 };
    readonly StackPanel custom = new() { Spacing = 6, IsVisible = false };
    readonly Expander overrideCard = new() { Header = "Per-motor overrides", HorizontalAlignment = HorizontalAlignment.Stretch, Padding = new Thickness(0, 6, 0, 4), BorderThickness = new Thickness(0), Background = Brushes.Transparent };
    readonly Canvas drawing = new() { Width = 420, Height = 360, Background = Brushes.Transparent };
    readonly Canvas view = new() { Width = 360, Height = 300, Background = Brushes.Transparent };
    readonly Border viewBorder = new() { BorderThickness = new Thickness(1, 0, 0, 0), Padding = new Thickness(16, 0, 0, 0), IsVisible = false, VerticalAlignment = VerticalAlignment.Center };
    readonly TextBlock hudText = new() { FontFamily = UiTheme.Mono, FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
    readonly TextBlock about = new() { Classes = { "muted" }, FontSize = 11.5, VerticalAlignment = VerticalAlignment.Center };
    readonly TextBlock facts = new() { TextWrapping = TextWrapping.Wrap, FontSize = 12 };
    readonly Border factsBanner = new() { Padding = new Thickness(14, 7), IsVisible = false };
    readonly TextBlock marginLine = new() { FontFamily = UiTheme.Mono, FontSize = 12, FontWeight = FontWeight.SemiBold, IsVisible = false };
    readonly SelectableTextBlock result = new() { TextWrapping = TextWrapping.Wrap, FontSize = 12, LineHeight = 18 };
    readonly Button tune, stop = new() { Content = "Stop", IsVisible = false, FontSize = 12, CornerRadius = new CornerRadius(5), Padding = new Thickness(10, 5), MinHeight = 28 };
    readonly Button themeBtn = new() { Content = "Dark", FontSize = 12, CornerRadius = new CornerRadius(5), Padding = new Thickness(9, 5), MinHeight = 28 };
    readonly ProgressBar bar = new() { Maximum = 1, Height = 3, IsVisible = false };
    readonly WrapPanel files = new() { Orientation = Orientation.Horizontal };
    readonly Border outputDrawer = new() { BorderThickness = new Thickness(0, 1, 0, 0), Padding = new Thickness(18, 12), IsVisible = false };
    readonly TextBox vehicles = new() { Text = "5000", Width = 72, Height = 26, MinHeight = 26, FontSize = 12, FontFamily = UiTheme.Mono };
    readonly TextBox seed = new() { Text = "0", Width = 56, Height = 26, MinHeight = 26, FontSize = 12, FontFamily = UiTheme.Mono };
    readonly TextBlock trained = new() { Classes = { "muted" }, FontSize = 11, TextWrapping = TextWrapping.Wrap, Text = "Using bundled surrogate model." };
    readonly DispatcherTimer timer = new() { Interval = TimeSpan.FromMilliseconds(350) };

    readonly Border toolbarBorder = new() { BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(14, 8) };
    readonly Border sidebarBorder = new() { Width = 385, BorderThickness = new Thickness(0, 0, 1, 0) };
    readonly Border hudBar = new() { BorderThickness = new Thickness(0, 1, 0, 0), Padding = new Thickness(16, 7) };
    readonly Grid viewportArea = new() { RowDefinitions = new RowDefinitions("Auto,*,Auto,Auto") };

    (double X, double Y, bool Cw)[] shown = [];
    double shownProp = 0.254, k = 1, yaw = 1.0, tilt = 0.5;
    bool shownLetters, shownLua;
    JsonArray? shownWings;
    Point? dragged;

    public MainView()
    {
        tune = UiTheme.ToolButton("First-Flight Tune", () => Safe(Tune), primary: true);
        BuildLayout();
        ApplyTheme();
        WireEvents();
        Load(JsonNode.Parse(Presets[0].Json)!.AsObject());
    }

    static Border Divider() => new() { Classes = { "hairline" }, Height = 1, Margin = new Thickness(0, 8, 0, 2) };

    static Expander FlatSection(string header, Control content) => new()
    {
        Header = header,
        HorizontalAlignment = HorizontalAlignment.Stretch,
        Padding = new Thickness(0, 6, 0, 4),
        BorderThickness = new Thickness(0),
        Background = Brushes.Transparent,
        Content = content,
    };

    Grid BuildForm(string group)
    {
        var form = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto,38") };
        if (group == "frame")
        {
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var lbl = new TextBlock { Text = "Frame", VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 6) };
            frame.Margin = new Thickness(0, 0, 0, 6);
            Grid.SetRow(lbl, 0); Grid.SetRow(frame, 0); Grid.SetColumn(frame, 1); Grid.SetColumnSpan(frame, 2);
            form.Children.Add(lbl); form.Children.Add(frame);
        }
        for (var i = 0; i < Fields.Length; i++)
        {
            if (Fields[i].Group != group) continue;
            var r = form.RowDefinitions.Count;
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var lbl = new TextBlock { Text = Fields[i].Label, VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 5) };
            Control input = Fields[i].Size == 1
                ? boxes[i][0]
                : new StackPanel { Orientation = Orientation.Horizontal, Spacing = 3, Children = { boxes[i][0], boxes[i][1], boxes[i][2] } };
            input.Margin = new Thickness(0, 0, 0, 5);
            var unit = new TextBlock { Classes = { "muted" }, Text = Fields[i].Unit, FontSize = 11, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(6, 0, 0, 5) };
            Grid.SetRow(lbl, r); Grid.SetRow(input, r); Grid.SetColumn(input, 1); Grid.SetRow(unit, r); Grid.SetColumn(unit, 2);
            form.Children.Add(lbl); form.Children.Add(input); form.Children.Add(unit);
        }
        return form;
    }

    void BuildLayout()
    {
        // Top toolbar
        var leftTools = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 8, VerticalAlignment = VerticalAlignment.Center,
            Children =
            {
                new TextBlock { Text = "ArduMorph", FontSize = 14, FontWeight = FontWeight.Bold, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(2, 0, 6, 0) },
                preset,
                UiTheme.ToolButton("Open…", () => Safe(Open)),
                UiTheme.ToolButton("Save…", () => Safe(Save)),
            },
        };
        var rightTools = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 8, VerticalAlignment = VerticalAlignment.Center,
            Children =
            {
                UiTheme.ToolButton("Calibrate .bin…", () => Safe(Log)),
                stop,
                tune,
                themeBtn,
            },
        };
        var topGrid = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        topGrid.Children.Add(leftTools);
        Grid.SetColumn(rightTools, 1);
        topGrid.Children.Add(rightTools);
        toolbarBorder.Child = topGrid;

        // Left inspector sidebar
        custom.Children.AddRange([
            UiTheme.Hint("Click the canvas to place a motor, or edit coordinates from CG (mm)."),
            new StackPanel { Orientation = Orientation.Horizontal, Spacing = 4, Margin = new Thickness(22, 0, 0, 0),
                Children = { new TextBlock { Text = "Fwd", Width = 62, FontSize = 11 }, new TextBlock { Text = "Right", Width = 62, FontSize = 11 }, new TextBlock { Text = "Down", Width = 62, FontSize = 11 }, new TextBlock { Text = "Spin", FontSize = 11 } } },
            table,
            UiTheme.ToolButton("+ Add motor", () => { AddRow([0, 0, 0], false); MotorsChanged(); Select(rows.Count - 1); return Task.CompletedTask; }),
        ]);

        overrideCard.Content = new StackPanel
        {
            Spacing = 6,
            Children =
            {
                UiTheme.Hint("Override individual motors on a standard frame (e.g. larger rear motor on a tricopter tiltrotor)."),
                OverrideHeader(), overrideTable,
                UiTheme.ToolButton("+ Override motor", () => { AddOverrideRow(); Changed(); return Task.CompletedTask; }),
            },
        };

        var inspector = new StackPanel
        {
            Margin = new Thickness(16, 4, 16, 20),
            Children =
            {
                UiTheme.SectionLabel("Frame & Mass"),
                BuildForm("frame"),
                custom,
                Divider(),
                UiTheme.SectionLabel("Propulsion & Battery"),
                BuildForm("prop"),
                UiTheme.Hint("Stator dimensions from datasheet (e.g. 2212 = 22×12 mm)."),
                new StackPanel
                {
                    Spacing = 6, Margin = new Thickness(0, 10, 0, 0),
                    Children =
                    {
                        overrideCard,
                        FlatSection("Wing & VTOL (ArduPlane 4.7)", new StackPanel
                        {
                            Spacing = 6,
                            Children =
                            {
                                hasWing, BuildForm("wing"),
                                UiTheme.Hint("First wing sets the fixed-wing reference frame."),
                                WingHeader(), wingTable,
                                UiTheme.ToolButton("+ Add wing", () => { AddWing(); Changed(); return Task.CompletedTask; }),
                            },
                        }),
                        FlatSection("Controller & Measured Data", new StackPanel
                        {
                            Spacing = 6,
                            Children =
                            {
                                BuildForm("more"), fastRate, telemetry,
                                UiTheme.Hint("Blank fields use first-principles estimates."),
                            },
                        }),
                    },
                },
            },
        };
        if (Desktop)
        {
            inspector.Children.Add(FlatSection("Surrogate Model (Advanced)", new StackPanel
            {
                Spacing = 6,
                Children =
                {
                    new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Children = {
                        new TextBlock { Text = "Vehicles", FontSize = 12, VerticalAlignment = VerticalAlignment.Center }, vehicles,
                        new TextBlock { Text = "Seed", FontSize = 12, VerticalAlignment = VerticalAlignment.Center }, seed } },
                    new StackPanel { Orientation = Orientation.Horizontal, Spacing = 6, Children = {
                        UiTheme.ToolButton("Train…", () => Safe(Train)), UiTheme.ToolButton("Load model…", () => Safe(UseModel)) } },
                    trained,
                },
            }));
        }
        sidebarBorder.Child = new ScrollViewer { Content = inspector };

        // Center viewport + HUD + output drawer
        factsBanner.Child = facts;
        viewBorder.Child = view;
        var canvasHost = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 16,
            HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center,
            Children = { drawing, viewBorder },
        };

        var hudGrid = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        hudGrid.Children.Add(hudText);
        Grid.SetColumn(about, 1);
        hudGrid.Children.Add(about);
        hudBar.Child = hudGrid;

        var drawerTop = new WrapPanel { Orientation = Orientation.Horizontal, VerticalAlignment = VerticalAlignment.Center };
        marginLine.VerticalAlignment = VerticalAlignment.Center;
        marginLine.Margin = new Thickness(0, 0, 16, 4);
        drawerTop.Children.Add(marginLine);
        drawerTop.Children.Add(files);
        outputDrawer.Child = new StackPanel
        {
            Spacing = 6,
            Children = { bar, drawerTop, new ScrollViewer { MaxHeight = 165, Content = result } },
        };

        Grid.SetRow(factsBanner, 0);
        Grid.SetRow(canvasHost, 1);
        Grid.SetRow(hudBar, 2);
        Grid.SetRow(outputDrawer, 3);
        viewportArea.Children.AddRange([factsBanner, canvasHost, hudBar, outputDrawer]);

        // Root shell: top toolbar + split body
        var body = new Grid { ColumnDefinitions = new ColumnDefinitions("Auto,*") };
        body.Children.Add(sidebarBorder);
        Grid.SetColumn(viewportArea, 1);
        body.Children.Add(viewportArea);

        var shell = new Grid { RowDefinitions = new RowDefinitions("Auto,*") };
        shell.Children.Add(toolbarBorder);
        Grid.SetRow(body, 1);
        shell.Children.Add(body);
        Content = shell;
    }

    void ApplyTheme()
    {
        if (Application.Current != null)
            Application.Current.RequestedThemeVariant = darkMode ? ThemeVariant.Dark : ThemeVariant.Light;
        themeBtn.Content = darkMode ? "Light" : "Dark";
        var hair = UiTheme.Hairline(darkMode);
        var panel = UiTheme.PanelBg(darkMode);
        var canvas = UiTheme.CanvasBg(darkMode);
        var muted = UiTheme.Muted(darkMode);
        toolbarBorder.Background = panel; toolbarBorder.BorderBrush = hair;
        sidebarBorder.Background = panel; sidebarBorder.BorderBrush = hair;
        viewportArea.Background = canvas;
        viewBorder.BorderBrush = hair;
        hudBar.Background = panel; hudBar.BorderBrush = hair;
        outputDrawer.Background = panel; outputDrawer.BorderBrush = hair;
        tune.Background = UiTheme.PrimaryBg(darkMode);
        tune.Foreground = UiTheme.PrimaryFg(darkMode);
        bar.Foreground = UiTheme.Ink(darkMode);
        marginLine.Foreground = UiTheme.OkFg(darkMode);

        void Walk(Control c)
        {
            if (c is Border b && b.Classes.Contains("hairline")) b.Background = hair;
            else if (c is TextBlock t && t.Classes.Contains("muted")) t.Foreground = muted;
            if (c is Panel p) foreach (var ch in p.Children) Walk(ch);
            else if (c is ContentControl cc && cc.Content is Control inner) Walk(inner);
            else if (c is Decorator dec && dec.Child is Control child) Walk(child);
        }
        if (Content is Control root) Walk(root);
        Redraw();
    }

    void WireEvents()
    {
        themeBtn.Click += (_, _) => { darkMode = !darkMode; ApplyTheme(); };
        preset.SelectionChanged += (_, _) =>
        {
            if (loading || preset.SelectedIndex < 0) return;
            Load(JsonNode.Parse(Presets[preset.SelectedIndex].Json)!.AsObject());
        };
        frame.SelectionChanged += (_, _) =>
        {
            var isCustom = Frames[frame.SelectedIndex].Class == 0;
            boxes[0][0].IsEnabled = !isCustom;
            custom.IsVisible = isCustom;
            overrideCard.IsVisible = !isCustom;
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
        fastRate.IsCheckedChanged += (_, _) => Changed();
        telemetry.IsCheckedChanged += (_, _) => Changed();
        hasWing.IsCheckedChanged += (_, _) =>
        {
            if (hasWing.IsChecked == true && wingRows.Count == 0 && !loading) AddWing();
            Changed();
        };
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

    async Task Safe(Func<Task> click)
    {
        try { await click(); }
        catch (OperationCanceledException) { outputDrawer.IsVisible = true; result.Text = "Stopped."; }
        catch (Exception error) { outputDrawer.IsVisible = true; result.Text = error.Message; }
    }
}
