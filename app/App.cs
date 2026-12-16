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
    static readonly (string Group, string Label, string Unit, string Path, double Scale, int Size, NumericKind Kind, string Tip)[] Fields =
    [
        ("frame", "Size (motor-to-motor)", "mm", "frame.size_m", 1000, 1, NumericKind.UnsignedFloat, "Diagonal distance between opposite motor shafts (mm). Measure shaft-to-shaft across the center."),
        ("frame", "Takeoff weight (no payload)", "kg", "mass.min_kg", 1, 1, NumericKind.UnsignedFloat, "Ready-to-fly weight with battery installed and zero payload (kg). Weigh on a scale."),
        ("frame", "Max payload", "kg", "payload", 1, 1, NumericKind.UnsignedFloat, "Heaviest payload carried in flight (kg). Set 0 if constant mass; the Lua script schedules gains across payload."),
        ("prop", "Stator diameter", "mm", "motor.stator_diameter_mm", 1, 1, NumericKind.UnsignedFloat, "Motor stator width from the datasheet (mm). E.g. '2212' is 22 mm; verify exceptions like MAD 1005 (100×5 mm)."),
        ("prop", "Stator height", "mm", "motor.stator_height_mm", 1, 1, NumericKind.UnsignedFloat, "Motor stator height from the datasheet (mm). Used to estimate resistance, no-load current, and motor mass."),
        ("prop", "Motor KV", "KV", "motor.kv", 1, 1, NumericKind.UnsignedFloat, "Unloaded RPM per volt from the motor datasheet (e.g. 920 KV)."),
        ("prop", "Propeller diameter", "in", "prop.diameter_in", 1, 1, NumericKind.UnsignedFloat, "Tip-to-tip propeller diameter in inches (e.g. '1045' = 10 in diameter)."),
        ("prop", "Propeller pitch", "in", "prop.pitch_in", 1, 1, NumericKind.UnsignedFloat, "Geometric pitch per revolution in inches (e.g. '1045' = 4.5 in pitch)."),
        ("prop", "Propeller blades", "", "prop.blades", 1, 1, NumericKind.UnsignedInt, "Number of blades per propeller (typically 2 or 3)."),
        ("prop", "Battery series cells", "S", "battery.cells", 1, 1, NumericKind.UnsignedInt, "Number of LiPo/Li-Ion cells in series (S). Full voltage = cells × 4.2 V."),
        ("more", "Control loop rate", "Hz", "controller.loop_hz", 1, 1, NumericKind.UnsignedFloat, "ArduPilot rate controller frequency (50–4000 Hz, default 400 Hz). Match SCHED_LOOP_RATE or fast-rate target."),
        ("more", "One propeller mass", "g", "prop.mass_kg", 1000, 1, NumericKind.UnsignedFloat, "Mass of one propeller (g). Weigh on a scale or leave blank to estimate from diameter and blades."),
        ("more", "One motor mass", "g", "motor.mass_kg", 1000, 1, NumericKind.UnsignedFloat, "Mass of one motor without propeller (g). From datasheet or scale; blank uses stator estimate."),
        ("more", "Battery mass", "g", "battery.mass_kg", 1000, 1, NumericKind.UnsignedFloat, "Mass of the flight battery (g). Weigh on a scale or leave blank to estimate."),
        ("more", "Max thrust per motor", "g", "prop.thrust_max_n", 101.97162, 1, NumericKind.UnsignedFloat, "Static thrust of one motor+prop at 100% throttle and full battery (g). From thrust-stand data or flight log calibration."),
        ("more", "Payload CG (fwd, right, down)", "mm", "mass.payload_position_m", 1000, 3, NumericKind.SignedFloat, "Payload center of mass from empty-vehicle CG (mm): +X forward, +Y right, +Z down."),
        ("more", "CAD inertia (Ixx, Iyy, Izz)", "kg·m²", "mass.inertia_kgm2", 1, 3, NumericKind.UnsignedFloat, "Principal moments of inertia about CG with battery and no payload (kg·m²; 1 kg·m² = 10⁶ kg·mm²)."),
        ("wing", "Cruise airspeed", "m/s", "aero.cruise_ms", 1, 1, NumericKind.UnsignedFloat, "Target fixed-wing level cruise airspeed (m/s). Sets AIRSPEED_CRUISE and airspeed gain schedule."),
        ("tri", "Yaw servo max angle", "°", "yaw_servo.max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum tail motor tilt angle of the yaw servo (deg, default 30°). Exports MOT_YAW_SV_ANGLE."),
        ("tri", "Yaw servo lag", "ms", "yaw_servo.tau_s", 1000, 1, NumericKind.UnsignedFloat, "Yaw servo response time constant (ms, typically 30–60 ms)."),
        ("bi", "Tilt servo max angle", "°", "tilt.max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum rotor tilt angle of the bicopter tilt servos (deg, default 35°)."),
        ("bi", "Tilt servo lag", "ms", "tilt.tau_s", 1000, 1, NumericKind.UnsignedFloat, "Bicopter tilt servo time constant (ms, typically 30–60 ms)."),
        ("vane", "Vane area (each)", "cm²", "vanes.area_m2", 10000, 1, NumericKind.UnsignedFloat, "Area of one control vane in the rotor slipstream (cm²)."),
        ("vane", "Vane moment arm", "mm", "vanes.arm_m", 1000, 1, NumericKind.UnsignedFloat, "Distance from CG to the vane center of pressure (mm)."),
        ("vane", "Vane max deflection", "°", "vanes.max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum vane deflection angle (deg, default 30°)."),
        ("vane", "Vane servo lag", "ms", "vanes.tau_s", 1000, 1, NumericKind.UnsignedFloat, "Control vane servo time constant (ms, typically 30–60 ms)."),
        ("vtol", "Tilt motor mask", "", "vtol.tilt_mask", 1, 1, NumericKind.UnsignedInt, "Bitmask of motors that tilt forward (e.g. 3 = motors 1 & 2, 15 = motors 1–4). Exports Q_TILT_MASK."),
        ("vtol", "Max tilt in hover", "°", "vtol.tilt_max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum tilt angle during forward transition wait (deg, default 45°). Exports Q_TILT_MAX."),
        ("vtol", "VTOL assist speed", "m/s", "vtol.assist_speed_ms", 1, 1, NumericKind.UnsignedFloat, "Airspeed below which hover motors assist fixed-wing flight (m/s). Leave blank for automatic."),
    ];
    static readonly (string Key, double Scale)[] WingColumns =
        [("span_m", 1000), ("area_m2", 100), ("incidence_deg", 1), ("mass_kg", 1000), ("position_m", 1000), ("position_m", 1000), ("position_m", 1000)];
    static readonly (string Name, int Class, int Type)[] Frames =
        [("Quad X", 1, 1), ("Quad X (Betaflight)", 1, 12), ("Quad X (BF Rev)", 1, 18), ("Quad +", 1, 0), ("Quad + Reversed", 1, 6),
         ("Quad H", 1, 3), ("Quad V", 1, 2), ("Quad V-Tail", 1, 4), ("Quad A-Tail", 1, 5), ("Quad DJI X", 1, 13), ("Quad CW X", 1, 14), ("Quad Y4", 1, 19),
         ("Hexa X", 2, 1), ("Hexa +", 2, 0), ("Hexa H", 2, 3), ("Hexa DJI X", 2, 13), ("Hexa CW X", 2, 14),
         ("Octa X", 3, 1), ("Octa +", 3, 0), ("Octa H", 3, 3), ("Octa V", 3, 2), ("Octa I", 3, 15), ("Octa DJI X", 3, 13), ("Octa CW X", 3, 14),
         ("X8 Coaxial", 4, 1), ("OctaQuad +", 4, 0), ("OctaQuad V", 4, 2), ("OctaQuad H", 4, 3), ("OctaQuad BF X", 4, 12),
         ("OctaQuad CW X", 4, 14), ("OctaQuad BF X Rev", 4, 18), ("OctaQuad X Co-Rot", 4, 20), ("OctaQuad CW-X Co-Rot", 4, 21),
         ("Y6A", 5, 0), ("Y6B", 5, 10), ("Y6F", 5, 11),
         ("DodecaHexa +", 12, 0), ("DodecaHexa X", 12, 1), ("Deca +", 14, 0), ("Deca X", 14, 1),
         ("Tricopter", 7, 0), ("SingleCopter", 8, 0), ("CoaxCopter", 9, 0), ("Bicopter", 10, 0),
         ("Custom layout", 0, 0)];
    static readonly (string Label, string? Kind)[] VtolModes =
        [("Motors-only tailsitter", null), ("QuadPlane (lift + cruise)", "quadplane"), ("Tiltrotor", "tiltrotor"), ("Surface tailsitter", "tailsitter")];
    static readonly string[] Measured = ["motor.tau_s", "mass.inertia_kgm2", "prop.thrust_max_n"];
    static readonly int Prop = Array.FindIndex(Fields, f => f.Path == "prop.diameter_in");
    static readonly bool Desktop = !OperatingSystem.IsBrowser();

    record MotorRow(Border Row, TextBlock Number, TextBox[] Position, ComboBox Spin, JsonObject Extra);
    record OverrideRow(Panel Row, TextBox Index, TextBox PropIn, TextBox PitchIn, TextBox Kv, TextBox StatorD, TextBox StatorH, TextBox CantDeg, JsonObject Extra);

    JsonObject spec = new();
    string? model;
    bool loading, darkMode;
    int round, edits, selected = -1;
    CancellationTokenSource stopping = new();

    readonly ComboBox preset = new() { ItemsSource = PresetNames, SelectedIndex = 0, Width = 190, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    readonly ComboBox frame = new() { ItemsSource = Frames.Select(f => f.Name).ToList(), SelectedIndex = 0, HorizontalAlignment = HorizontalAlignment.Stretch, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    readonly ComboBox vtolMode = new() { ItemsSource = VtolModes.Select(v => v.Label).ToList(), SelectedIndex = 0, HorizontalAlignment = HorizontalAlignment.Stretch, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    readonly StackPanel triPanel = new() { IsVisible = false }, biPanel = new() { IsVisible = false }, vanePanel = new() { IsVisible = false }, vtolPanel = new() { IsVisible = false };
    readonly TextBox[][] boxes = [.. Fields.Select(f => Enumerable.Range(0, f.Size).Select(_ => UiTheme.NumericBox(f.Kind, width: f.Size == 1 ? 86 : double.NaN)).ToArray())];
    readonly CheckBox fastRate = new() { Content = "Fast rate loop (FSTRATE_ENABLE)", FontSize = 12 };
    readonly CheckBox telemetry = new() { Content = "ESC RPM telemetry / DShot", FontSize = 12 };
    readonly CheckBox hasWing = new() { Content = "Enable wings (ArduPlane 4.7)", FontSize = 12 };
    readonly List<MotorRow> rows = [];
    readonly List<OverrideRow> overrideRows = [];
    readonly List<TextBox[]> wingRows = [];
    readonly StackPanel wingTable = new() { Spacing = UiTheme.SpaceSm }, table = new() { Spacing = UiTheme.SpaceXs }, overrideTable = new() { Spacing = UiTheme.SpaceSm };
    readonly StackPanel custom = new() { Spacing = UiTheme.SpaceSm, IsVisible = false };
    readonly Expander overrideCard = new() { Header = "Per-motor overrides", HorizontalAlignment = HorizontalAlignment.Stretch, Padding = UiTheme.PadSection, CornerRadius = UiTheme.Radius };
    readonly Expander wingCard = new() { Header = "Wing & VTOL (ArduPlane 4.7)", HorizontalAlignment = HorizontalAlignment.Stretch, Padding = UiTheme.PadSection, CornerRadius = UiTheme.Radius };
    readonly Canvas drawing = new() { Width = 420, Height = 360, Background = Brushes.Transparent };
    readonly Canvas view = new() { Width = 360, Height = 300, Background = Brushes.Transparent };
    readonly Border viewBorder = new() { BorderThickness = new Thickness(1, 0, 0, 0), Padding = new Thickness(16, 0, 0, 0), IsVisible = false, VerticalAlignment = VerticalAlignment.Center };
    readonly TextBlock hudText = new() { FontFamily = UiTheme.Mono, FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
    readonly TextBlock about = new() { Classes = { "muted" }, FontSize = 11.5, VerticalAlignment = VerticalAlignment.Center };
    readonly TextBlock facts = new() { TextWrapping = TextWrapping.Wrap, FontSize = 12 };
    readonly Border factsBanner = new() { Padding = UiTheme.PadBar, IsVisible = false };
    readonly TextBlock marginLine = new() { FontFamily = UiTheme.Mono, FontSize = 12, FontWeight = FontWeight.SemiBold, IsVisible = false };
    readonly SelectableTextBlock result = new() { TextWrapping = TextWrapping.Wrap, FontSize = 12, LineHeight = 18 };
    readonly Button tune, stop = new() { Content = "Stop", IsVisible = false, FontSize = 12, CornerRadius = UiTheme.Radius, Padding = UiTheme.PadBtn, MinHeight = 28 };
    readonly Button themeBtn = new() { Content = "Dark", FontSize = 12, CornerRadius = UiTheme.Radius, Padding = UiTheme.PadBtn, MinHeight = 28 };
    readonly ProgressBar bar = new() { Maximum = 1, Height = 3, IsVisible = false };
    readonly WrapPanel files = new() { Orientation = Orientation.Horizontal };
    readonly Border outputDrawer = new() { BorderThickness = new Thickness(0, 1, 0, 0), Padding = new Thickness(UiTheme.SpaceLg, UiTheme.SpaceMd), IsVisible = false };
    readonly TextBox vehicles = UiTheme.NumericBox(NumericKind.UnsignedInt, "5000", width: 72);
    readonly TextBox seed = UiTheme.NumericBox(NumericKind.UnsignedInt, "0", width: 56);
    readonly TextBlock trained = new() { Classes = { "muted" }, FontSize = 11, TextWrapping = TextWrapping.Wrap, Text = "Using bundled surrogate model." };
    readonly DispatcherTimer timer = new() { Interval = TimeSpan.FromMilliseconds(350) };

    readonly Border toolbarBorder = new() { BorderThickness = new Thickness(0, 0, 0, 1), Padding = UiTheme.PadBar };
    readonly Border sidebarBorder = new() { BorderThickness = new Thickness(0) };
    readonly GridSplitter splitter = new() { Width = 4, ResizeDirection = GridResizeDirection.Columns };
    readonly Border hudBar = new() { BorderThickness = new Thickness(0, 1, 0, 0), Padding = UiTheme.PadBar };
    readonly Grid viewportArea = new() { RowDefinitions = new RowDefinitions("Auto,*,Auto,Auto") };

    readonly record struct ShownMotor(double X, double Y, double Z, double Ax, double Ay, double Az, bool Cw, double PropM);
    ShownMotor[] shown = [];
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

    static Border Divider() => new() { Classes = { "hairline" }, Height = 1, Margin = new Thickness(0, UiTheme.SpaceMd, 0, UiTheme.SpaceXs) };

    static Expander FlatSection(string header, Control content) => new()
    {
        Header = header,
        HorizontalAlignment = HorizontalAlignment.Stretch,
        Padding = UiTheme.PadSection,
        CornerRadius = UiTheme.Radius,
        Content = content,
    };

    Grid BuildForm(string group)
    {
        var form = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto,38") };
        if (group == "frame")
        {
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var lbl = new TextBlock { Text = "Frame", VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 6) };
            const string frameTip = "ArduCopter FRAME_CLASS / FRAME_TYPE layout. Select 'Custom layout' for asymmetric or canted motor positions (uses Lua mixer).";
            ToolTip.SetTip(lbl, frameTip); ToolTip.SetTip(frame, frameTip);
            frame.Margin = new Thickness(0, 0, 0, 6);
            Grid.SetRow(lbl, 0); Grid.SetRow(frame, 0); Grid.SetColumn(frame, 1); Grid.SetColumnSpan(frame, 2);
            form.Children.Add(lbl); form.Children.Add(frame);
        }
        for (var i = 0; i < Fields.Length; i++)
        {
            if (Fields[i].Group != group) continue;
            var r = form.RowDefinitions.Count;
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            if (Fields[i].Size == 1)
            {
                var lbl = new TextBlock { Text = Fields[i].Label, VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 5) };
                ToolTip.SetTip(lbl, Fields[i].Tip); ToolTip.SetTip(boxes[i][0], Fields[i].Tip);
                boxes[i][0].Margin = new Thickness(0, 0, 0, 5);
                var unit = new TextBlock { Classes = { "muted" }, Text = Fields[i].Unit, FontSize = 11, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(6, 0, 0, 5) };
                Grid.SetRow(lbl, r); Grid.SetRow(boxes[i][0], r); Grid.SetColumn(boxes[i][0], 1); Grid.SetRow(unit, r); Grid.SetColumn(unit, 2);
                form.Children.Add(lbl); form.Children.Add(boxes[i][0]); form.Children.Add(unit);
            }
            else
            {
                var ph = Fields[i].Path.Contains("inertia") ? new[] { "Ixx", "Iyy", "Izz" } : new[] { "Fwd", "Right", "Down" };
                var vec = new Grid { ColumnDefinitions = new ColumnDefinitions("*,4,*,4,*"), Margin = new Thickness(0, 2, 0, 6) };
                for (var j = 0; j < 3; j++)
                {
                    boxes[i][j].PlaceholderText = ph[j];
                    ToolTip.SetTip(boxes[i][j], Fields[i].Tip);
                    Grid.SetColumn(boxes[i][j], j * 2);
                    vec.Children.Add(boxes[i][j]);
                }
                var lbl = new TextBlock { Text = $"{Fields[i].Label} ({Fields[i].Unit})", FontSize = 12, Margin = new Thickness(0, 2, 0, 2) };
                ToolTip.SetTip(lbl, Fields[i].Tip);
                var block = new StackPanel { Children = { lbl, vec } };
                Grid.SetRow(block, r);
                Grid.SetColumnSpan(block, 3);
                form.Children.Add(block);
            }
        }
        return form;
    }

    void BuildLayout()
    {
        ToolTip.SetTip(fastRate, "Enables ArduPilot 4.7 high-rate PID loop (FSTRATE_ENABLE = 1) with FSTRATE_DIV matched to the loop rate.");
        ToolTip.SetTip(telemetry, "Enable if ESCs report live RPM via bidirectional DShot or ESC telemetry (uses INS_HNTCH_MODE = 3).");
        ToolTip.SetTip(hasWing, "Include lifting surfaces for ArduPlane 4.7 QuadPlanes, tiltrotors, or tailsitters.");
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
        var customHdr = new Grid { ColumnDefinitions = new ColumnDefinitions("22,*,4,*,4,*,4,68,4,28") };
        void AddHdr(string txt, int col) { var t = new TextBlock { Classes = { "muted" }, Text = txt, FontSize = 10.5 }; Grid.SetColumn(t, col); customHdr.Children.Add(t); }
        AddHdr("Fwd", 1); AddHdr("Right", 3); AddHdr("Down", 5); AddHdr("Spin", 7);
        custom.Children.AddRange([
            UiTheme.Hint("Click the canvas to place a motor, or edit coordinates from CG (mm)."),
            customHdr,
            table,
            UiTheme.ToolButton("+ Add motor", () => { AddRow([0, 0, 0], false); MotorsChanged(); Select(rows.Count - 1); return Task.CompletedTask; }),
        ]);

        overrideCard.Content = new StackPanel
        {
            Spacing = UiTheme.SpaceSm,
            Children =
            {
                UiTheme.Hint("Override individual motors on a standard frame (e.g. larger rear motor on a tricopter tiltrotor)."),
                overrideTable,
                UiTheme.ToolButton("+ Override motor", () => { AddOverrideRow(); Changed(); return Task.CompletedTask; }),
            },
        };

        triPanel.Children.AddRange([UiTheme.SectionLabel("Yaw Servo (Tricopter)"), BuildForm("tri")]);
        biPanel.Children.AddRange([UiTheme.SectionLabel("Tilt Servos (Bicopter)"), BuildForm("bi")]);
        vanePanel.Children.AddRange([UiTheme.SectionLabel("Control Vanes"), BuildForm("vane")]);
        vtolPanel.Children.Add(BuildForm("vtol"));

        var vtolRow = new Grid { ColumnDefinitions = new ColumnDefinitions("*,185") };
        var vtolLbl = new TextBlock { Text = "VTOL type", FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
        const string vtolTip = "ArduPlane 4.7 VTOL architecture: motors-only tailsitter (coupled hover+wing), lift+cruise QuadPlane, tiltrotor, or control-surface tailsitter.";
        ToolTip.SetTip(vtolLbl, vtolTip); ToolTip.SetTip(vtolMode, vtolTip);
        vtolRow.Children.Add(vtolLbl); Grid.SetColumn(vtolMode, 1); vtolRow.Children.Add(vtolMode);

        wingCard.Content = new StackPanel
        {
            Spacing = UiTheme.SpaceSm,
            Children =
            {
                hasWing, vtolRow, vtolPanel, BuildForm("wing"),
                UiTheme.Hint("First wing sets the fixed-wing reference frame."),
                wingTable,
                UiTheme.ToolButton("+ Add wing", () => { AddWing(); Changed(); return Task.CompletedTask; }),
            },
        };

        var inspector = new StackPanel
        {
            Margin = UiTheme.PadPage,
            Children =
            {
                UiTheme.SectionLabel("Frame & Mass"),
                BuildForm("frame"),
                triPanel, biPanel, vanePanel,
                custom,
                Divider(),
                UiTheme.SectionLabel("Propulsion & Battery"),
                BuildForm("prop"),
                UiTheme.Hint("Stator dimensions from datasheet (e.g. 2212 = 22×12 mm)."),
                new StackPanel
                {
                    Spacing = UiTheme.SpaceSm, Margin = new Thickness(0, UiTheme.SpaceMd, 0, 0),
                    Children =
                    {
                        overrideCard,
                        wingCard,
                        FlatSection("Controller & Measured Data", new StackPanel
                        {
                            Spacing = UiTheme.SpaceSm,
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
            var adv = FlatSection("Surrogate Model (Advanced)", new StackPanel
            {
                Spacing = UiTheme.SpaceSm,
                Children =
                {
                    new StackPanel { Orientation = Orientation.Horizontal, Spacing = UiTheme.SpaceSm, Children = {
                        new TextBlock { Text = "Vehicles", FontSize = 12, VerticalAlignment = VerticalAlignment.Center }, vehicles,
                        new TextBlock { Text = "Seed", FontSize = 12, VerticalAlignment = VerticalAlignment.Center }, seed } },
                    new StackPanel { Orientation = Orientation.Horizontal, Spacing = UiTheme.SpaceSm, Children = {
                        UiTheme.ToolButton("Train…", () => Safe(Train)), UiTheme.ToolButton("Load model…", () => Safe(UseModel)) } },
                    trained,
                },
            });
            adv.Margin = new Thickness(0, UiTheme.SpaceSm, 0, 0);
            inspector.Children.Add(adv);
        }
        sidebarBorder.Child = new ScrollViewer { Content = inspector };

        // Center viewport + HUD + output drawer
        factsBanner.Child = facts;
        viewBorder.Child = view;
        var canvasHost = new WrapPanel
        {
            Orientation = Orientation.Horizontal,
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

        // Root shell: top toolbar + resizable split body
        var body = new Grid
        {
            ColumnDefinitions =
            {
                new ColumnDefinition(400, GridUnitType.Pixel) { MinWidth = 310, MaxWidth = 680 },
                new ColumnDefinition(4, GridUnitType.Pixel),
                new ColumnDefinition(1, GridUnitType.Star) { MinWidth = 420 },
            },
        };
        body.Children.Add(sidebarBorder);
        Grid.SetColumn(splitter, 1);
        body.Children.Add(splitter);
        Grid.SetColumn(viewportArea, 2);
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
        sidebarBorder.Background = panel;
        splitter.Background = hair;
        viewportArea.Background = canvas;
        viewBorder.BorderBrush = hair;
        hudBar.Background = panel; hudBar.BorderBrush = hair;
        outputDrawer.Background = panel; outputDrawer.BorderBrush = hair;
        tune.Background = UiTheme.PrimaryBg(darkMode);
        tune.Foreground = UiTheme.PrimaryFg(darkMode);
        bar.Foreground = UiTheme.Ink(darkMode);
        marginLine.Foreground = UiTheme.OkFg(darkMode);

        var subBg = UiTheme.SubPanelBg(darkMode);
        void Walk(Control c)
        {
            if (c is Border b && b.Classes.Contains("hairline")) b.Background = hair;
            else if (c is Border sub && sub.Classes.Contains("subpanel")) { sub.Background = subBg; sub.BorderBrush = hair; }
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
            var cls = Frames[frame.SelectedIndex].Class;
            var isCustom = cls == 0;
            boxes[0][0].IsEnabled = !isCustom;
            custom.IsVisible = isCustom;
            overrideCard.IsVisible = !isCustom;
            triPanel.IsVisible = cls == 7;
            biPanel.IsVisible = cls == 10;
            vanePanel.IsVisible = cls is 8 or 9;
            if (isCustom && !loading)
            {
                table.Children.Clear();
                rows.Clear();
                foreach (var m in shown) AddRow([m.X * 1000, m.Y * 1000, m.Z * 1000], m.Cw);
                spec.Remove("frame");
            }
            Changed();
        };
        vtolMode.SelectionChanged += (_, _) =>
        {
            vtolPanel.IsVisible = VtolModes[Math.Max(0, vtolMode.SelectedIndex)].Kind == "tiltrotor";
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
