// ArduMorph native split-pane workbench: top toolbar, left property inspector, center blueprint viewport, bottom output drawer.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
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
            desktop.MainWindow = new Window { Title = "ArduMorph", Width = 1220, Height = 820, MinWidth = 960, MinHeight = 600, Content = new MainView() };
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
        ("prop", "Stator diameter", "mm", "motor.stator_diameter_mm", 1, 1, NumericKind.UnsignedFloat, "Stator diameter from the datasheet (mm): the first two of the four digits in the motor name. For example, 2212 is 22 mm by 12 mm. Some names differ, for example MAD 1005 is 100 mm by 5 mm."),
        ("prop", "Stator height", "mm", "motor.stator_height_mm", 1, 1, NumericKind.UnsignedFloat, "Motor stator height from the datasheet (mm). Used to estimate resistance, no-load current, and motor mass."),
        ("prop", "Motor KV", "rpm/V", "motor.kv", 1, 1, NumericKind.UnsignedFloat, "Unloaded RPM per volt from the motor datasheet (e.g. 920 KV)."),
        ("prop", "Propeller diameter", "in", "prop.diameter_in", 1, 1, NumericKind.UnsignedFloat, "Tip-to-tip propeller diameter in inches (e.g. '1045' = 10 in diameter)."),
        ("prop", "Propeller pitch", "in", "prop.pitch_in", 1, 1, NumericKind.UnsignedFloat, "Geometric pitch per revolution in inches (e.g. '1045' = 4.5 in pitch)."),
        ("prop", "Propeller blades", "", "prop.blades", 1, 1, NumericKind.UnsignedInt, "Number of blades per propeller (typically 2 or 3)."),
        ("prop", "Battery series cells", "S", "battery.cells", 1, 1, NumericKind.UnsignedInt, "Number of LiPo/Li-Ion cells in series (S). Full voltage = cells × 4.2 V."),
        ("more", "Control loop rate", "Hz", "controller.loop_hz", 1, 1, NumericKind.UnsignedFloat, "ArduPilot rate controller frequency (50–400 Hz standard; up to 4000 Hz with fast_rate on Copter)."),
        ("fstrate", "Gyro rate (INS_GYRO_RATE)", "Hz", "controller.gyro_rate_hz", 1, 1, NumericKind.UnsignedFloat, "IMU gyro sampling rate matching INS_GYRO_RATE (Hz, e.g. 2000 or 4000 Hz) when fast rate is enabled."),
        ("power", "One propeller mass", "g", "prop.mass_kg", 1000, 1, NumericKind.UnsignedFloat, "Mass of one propeller (g). Weigh on a scale or leave blank to estimate from diameter and blades."),
        ("power", "One motor mass", "g", "motor.mass_kg", 1000, 1, NumericKind.UnsignedFloat, "Mass of one motor without propeller (g). From datasheet or scale; blank uses stator estimate."),
        ("power", "Battery mass", "g", "battery.mass_kg", 1000, 1, NumericKind.UnsignedFloat, "Mass of the flight battery (g). Weigh on a scale or leave blank to estimate."),
        ("power", "Battery capacity", "mAh", "battery.capacity_mah", 1, 1, NumericKind.UnsignedFloat, "Pack capacity from the label (mAh). Blank estimates it from the battery mass and chemistry."),
        ("power", "Battery continuous rating", "C", "battery.c_rating", 1, 1, NumericKind.UnsignedFloat, "Continuous discharge rate from the data sheet (C). The check warns when the hover current is above rating × capacity."),
        ("power", "Avionics and payload power", "W", "battery.avionics_w", 1, 1, NumericKind.UnsignedFloat, "Power that the flight battery gives to the flight controller, radios, computer and payload (W). It shortens the hover time. Blank is 0."),
        ("power", "Separate avionics battery", "Wh", "battery.avionics_wh", 1, 1, NumericKind.UnsignedFloat, "Energy of a second battery that gives the avionics power (Wh: volts × mAh / 1000). The avionics then do not shorten the hover time. Its weight is a part of the takeoff weight. Blank: no second battery."),
        ("power", "ESC continuous rating", "A", "esc.current_a", 1, 1, NumericKind.UnsignedFloat, "Continuous current of one ESC from its data sheet (A). The check warns when a motor takes more at full throttle."),
        ("power", "Max thrust per motor", "g", "prop.thrust_max_n", 101.97162, 1, NumericKind.UnsignedFloat, "Static thrust of one motor+prop at 100% throttle and full battery (g). From thrust-stand data or flight log calibration."),
        ("power", "Propeller torque scale", "×", "prop.torque_scale", 1, 1, NumericKind.UnsignedFloat, "Measured over modelled propeller torque, from flight log calibration; blank is 1."),
        ("more", "Payload CG (fwd, right, down)", "mm", "mass.payload_position_m", 1000, 3, NumericKind.SignedFloat, "Payload center of mass from empty-vehicle CG (mm): +X forward, +Y right, +Z down."),
        ("more", "CAD inertia (Ixx, Iyy, Izz)", "kg·m²", "mass.inertia_kgm2", 1, 3, NumericKind.UnsignedFloat, "Principal moments of inertia about CG with battery and no payload (kg·m²; 1 kg·m² = 10⁶ kg·mm²)."),
        ("site", "Site altitude", "m", "site.altitude_m", 1, 1, NumericKind.SignedFloat, "Altitude of the flying site above sea level (m). Thin air gives less thrust and a shorter hover time. Blank is sea level."),
        ("site", "Air temperature", "°C", "site.temperature_c", 1, 1, NumericKind.SignedFloat, "Air temperature at the site (°C). Blank is the standard atmosphere: 15 °C at sea level, 6.5 °C less for each 1000 m."),
        ("wing", "Cruise airspeed", "m/s", "aero.cruise_ms", 1, 1, NumericKind.UnsignedFloat, "Target fixed-wing level cruise airspeed (m/s). Sets AIRSPEED_CRUISE and airspeed gain schedule."),
        ("wing", "Min airspeed", "m/s", "aero.airspeed_min_ms", 1, 1, NumericKind.UnsignedFloat, "Minimum safe fixed-wing airspeed (m/s). Sets AIRSPEED_MIN; must exceed VTOL assist speed."),
        ("wing", "Max airspeed", "m/s", "aero.airspeed_max_ms", 1, 1, NumericKind.UnsignedFloat, "Maximum fixed-wing airspeed for envelope tuning (m/s). Sets AIRSPEED_MAX."),
        ("tri", "Yaw servo max angle", "°", "yaw_servo.max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum tail motor tilt angle of the yaw servo (deg, default 30°). Exports MOT_YAW_SV_ANGLE."),
        ("tri", "Yaw servo lag", "ms", "yaw_servo.tau_s", 1000, 1, NumericKind.UnsignedFloat, "Yaw servo response time constant (ms, typically 30–60 ms)."),
        ("bi", "Tilt servo max angle", "°", "tilt.max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum rotor tilt angle of the bicopter tilt servos in hover (deg, default 35°). A bicopter tiltrotor exports it as Q_TILT_YAW_ANGLE (at most 30°, default 30°)."),
        ("bi", "Tilt servo lag", "ms", "tilt.tau_s", 1000, 1, NumericKind.UnsignedFloat, "Bicopter tilt servo time constant (ms, typically 30–60 ms)."),
        ("bi", "CG below rotors", "mm", "tilt.cg_below_rotors_m", 1000, 1, NumericKind.UnsignedFloat, "Vertical distance from bicopter tilt axis down to CG (mm). Directly sets pitch authority."),
        ("vane", "Vane area (each)", "cm²", "vanes.area_m2", 10000, 1, NumericKind.UnsignedFloat, "Area of one control vane in the rotor slipstream (cm²)."),
        ("vane", "Vane moment arm", "mm", "vanes.arm_m", 1000, 1, NumericKind.UnsignedFloat, "Distance from CG to the vane center of pressure (mm)."),
        ("vane", "Vane max deflection", "°", "vanes.max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum vane deflection angle (deg, default 30°)."),
        ("vane", "Vane servo lag", "ms", "vanes.tau_s", 1000, 1, NumericKind.UnsignedFloat, "Control vane servo time constant (ms, typically 30–60 ms)."),
        ("vtol_common", "VTOL assist speed", "m/s", "vtol.assist_speed_ms", 1, 1, NumericKind.UnsignedFloat, "Airspeed below which hover motors assist fixed-wing flight (m/s). Must be below AIRSPEED_MIN."),
        ("vtol", "Tilt motor mask", "", "vtol.tilt_mask", 1, 1, NumericKind.UnsignedInt, "Bitmask of motors that tilt forward (Quad X front = 5 [M1 & M3]; Tricopter front = 3 [M1 & M2]). Exports Q_TILT_MASK."),
        ("vtol", "Tilt type (0–3)", "", "vtol.tilt_type", 1, 1, NumericKind.UnsignedInt, "Q_TILT_TYPE: 0 = continuous, 1 = binary, 2 = vectored yaw, 3 = bicopter (Bicopter frame only, its default)."),
        ("vtol", "Max tilt in hover", "°", "vtol.tilt_max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum tilt angle during forward transition wait (deg, default 45°). Exports Q_TILT_MAX."),
        ("vtol", "Max tilt rate", "°/s", "vtol.tilt_rate_dps", 1, 1, NumericKind.UnsignedFloat, "Maximum servo tilt rate cap for Q_TILT_RATE_DN / Q_TILT_RATE_UP (deg/s)."),
        ("vtol", "Vectored yaw angle", "°", "vtol.tilt_yaw_angle_deg", 1, 1, NumericKind.UnsignedFloat, "Max differential tilt yaw angle (deg, tilt_type = 2). Exports Q_TILT_YAW_ANGLE."),
        ("heli", "Main rotor diameter", "mm", "heli.rotor_diameter_m", 1000, 1, NumericKind.UnsignedFloat, "Tip-to-tip main rotor diameter (mm)."),
        ("heli", "Main rotor blades", "", "heli.blades", 1, 1, NumericKind.UnsignedInt, "Number of main rotor blades (typically 2–4)."),
        ("heli", "Head speed", "RPM", "heli.head_rpm", 1, 1, NumericKind.UnsignedFloat, "Governed main rotor head speed (RPM)."),
        ("heli", "Blade chord", "mm", "heli.blade_chord_m", 1000, 1, NumericKind.UnsignedFloat, "Main rotor blade chord (mm)."),
        ("heli", "One blade mass", "g", "heli.blade_mass_kg", 1000, 1, NumericKind.UnsignedFloat, "Mass of one main rotor blade (g)."),
        ("heli", "Cyclic max", "°", "heli.cyclic_max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum cyclic pitch deflection (deg)."),
        ("heli", "Collective max", "°", "heli.collective_max_deg", 1, 1, NumericKind.UnsignedFloat, "Maximum collective pitch deflection (deg)."),
        ("heli", "Swash servo lag", "ms", "heli.servo_tau_s", 1000, 1, NumericKind.UnsignedFloat, "Swashplate and tail servo time constant (ms)."),
        ("heli", "Rotor mast height", "mm", "heli.rotor_height_m", 1000, 1, NumericKind.UnsignedFloat, "Height of main rotor hub above CG (mm)."),
        ("heli", "Tail rotor arm", "mm", "heli.tail_arm_m", 1000, 1, NumericKind.UnsignedFloat, "Distance from main mast to tail rotor (mm)."),
        ("heli", "Hub stiffness", "N·m/rad", "heli.hub_stiffness_nm_rad", 1, 1, NumericKind.UnsignedFloat, "Optional measured main-hub flapping stiffness (N·m/rad). Blank estimates from head type."),
        ("heli_dual", "Dual rotor separation", "mm", "heli.dual_separation_m", 1000, 1, NumericKind.UnsignedFloat, "Center-to-center distance between the two main rotor masts on a dual-rotor helicopter (mm)."),
        ("heli_dual", "H_DCP_SCALER", "", "heli.h_dcp_scaler", 1, 1, NumericKind.UnsignedFloat, "The H_DCP_SCALER parameter of the flight controller. It sets the pitch authority. Blank is the firmware default, 0.25."),
        ("heli_dual", "Collective per 1000 µs", "°", "heli.collective_travel_deg", 1, 1, NumericKind.UnsignedFloat, "Blade pitch change when a collective servo output moves by 1000 µs: (H_COL_ANG_MAX - H_COL_ANG_MIN) x 1000 / (H_COL_MAX - H_COL_MIN)."),
    ];
    static readonly (string Key, double Scale)[] WingColumns =
        [("span_m", 1000), ("area_m2", 1), ("mass_kg", 1000), ("incidence_deg", 1), ("dihedral_deg", 1), ("sweep_deg", 1), ("position_m", 1000), ("position_m", 1000), ("position_m", 1000)];
    static readonly (string Name, int Class, int Type)[] Frames =
        [("Quad X", 1, 1), ("Quad X (Betaflight)", 1, 12), ("Quad X (BF Rev)", 1, 18), ("Quad +", 1, 0), ("Quad + Reversed", 1, 6),
         ("Quad H", 1, 3), ("Quad V", 1, 2), ("Quad V-Tail", 1, 4), ("Quad A-Tail", 1, 5), ("Quad DJI X", 1, 13), ("Quad CW X", 1, 14), ("Quad Y4", 1, 19),
         ("Hexa X", 2, 1), ("Hexa +", 2, 0), ("Hexa H", 2, 3), ("Hexa DJI X", 2, 13), ("Hexa CW X", 2, 14),
         ("Octa X", 3, 1), ("Octa +", 3, 0), ("Octa H", 3, 3), ("Octa V", 3, 2), ("Octa I", 3, 15), ("Octa DJI X", 3, 13), ("Octa CW X", 3, 14),
         ("X8 Coaxial", 4, 1), ("OctaQuad +", 4, 0), ("OctaQuad V", 4, 2), ("OctaQuad H", 4, 3), ("OctaQuad BF X", 4, 12),
         ("OctaQuad CW X", 4, 14), ("OctaQuad BF X Rev", 4, 18), ("OctaQuad X Co-Rot", 4, 20), ("OctaQuad CW-X Co-Rot", 4, 21),
         ("Y6A", 5, 0), ("Y6B", 5, 10), ("Y6F", 5, 11),
         ("DodecaHexa +", 12, 0), ("DodecaHexa X", 12, 1), ("Deca +", 14, 0), ("Deca X", 14, 1),
         ("Tricopter", 7, 0), ("Tricopter (+ Rev)", 7, 6), ("SingleCopter", 8, 0), ("CoaxCopter", 9, 0), ("Bicopter", 10, 0),
         ("Helicopter (Single)", 6, 0), ("Helicopter (Dual)", 11, 0),
         ("Fixed-Wing Plane", -2, 0),
         ("Custom layout", 0, 0)];
    static readonly (string Label, string? Kind)[] VtolModes =
        [("Motors-only tailsitter", null), ("QuadPlane (lift + cruise)", "quadplane"), ("Tiltrotor", "tiltrotor"), ("Surface tailsitter", "tailsitter")];
    static readonly string[] SurfaceTypes = ["aileron", "elevator", "rudder", "elevon", "ruddervator"];
    static readonly string[] HeliHeads = ["fbl", "teetering"];
    static readonly (string Key, string Label)[] Chemistries = [("lipo", "LiPo"), ("lihv", "LiHV"), ("liion", "Li-ion"), ("semisolid", "Semi-solid"), ("lifepo4", "LiFePO4")];
    static readonly string[] Measured = ["calibrated", "motor.tau_s", "mass.inertia_kgm2", "prop.thrust_max_n", "prop.torque_scale"];
    static readonly string[] MotorGeometryPaths = ["motor.kv", "motor.stator_diameter_mm", "motor.stator_height_mm"];
    static readonly int Prop = Array.FindIndex(Fields, f => f.Path == "prop.diameter_in");
    static readonly bool Desktop = !OperatingSystem.IsBrowser();

    record struct MotorGeom(double X, double Y, double Z, bool Cw, double Ax = 0, double Ay = 0, double Az = -1, int Number = 0, string TestLetter = "");
    record MotorRow(Border Row, TextBlock Number, TextBox[] Position, ComboBox Spin, JsonObject Extra);
    sealed class OverrideRow(PartBox motor, PartBox prop, TextBox index, TextBox propIn, TextBox pitchIn, TextBox blades, TextBox kv, TextBox statorD, TextBox statorH, TextBox cantDeg, JsonObject extra)
    {
        public PartBox Motor { get; } = motor;
        public PartBox Prop { get; } = prop;
        public TextBox Index { get; } = index;
        public TextBox PropIn { get; } = propIn;
        public TextBox PitchIn { get; } = pitchIn;
        public TextBox Blades { get; } = blades;
        public TextBox Kv { get; } = kv;
        public TextBox StatorD { get; } = statorD;
        public TextBox StatorH { get; } = statorH;
        public TextBox CantDeg { get; } = cantDeg;
        public JsonObject Extra { get; } = extra;
        public bool CantEdited { get; set; }
        public double OutSign { get; init; }  // the side of the motor that the axis in Extra was written for
    }
    record WingRow(Border Row, TextBlock Header, TextBox[] Boxes, TextBox Airfoil, Canvas Section, TextBlock Values, JsonObject Extra);
    internal record SurfaceRow(Border Row, ComboBox Type, TextBox WingIdx, TextBox SpanStart, TextBox SpanEnd, TextBox ChordFrac, TextBox MaxDeg, TextBox TauMs, JsonObject Extra);

    JsonObject spec = new();
    string? model, lastReport, lastSummary;
    bool loading, darkMode, explicitMotors, showingReport, calibratedFromLog;
    readonly bool autoCheck;
    int round, edits, optionChanges, selected = -1;  // optionChanges: gentle, sport and the model file, which a tune also depends on
    CancellationTokenSource stopping = new();
    CancellationTokenSource? checkCts;

    // the catalogs (ardumorph/data/motors.json; props.json and batteries.json from FPV-DB and OpenCopterCalc): read from the tuner when a box first gets the focus
    readonly PartBox motorCatalog = new("Motor"), propCatalog = new("Propeller"), batteryCatalog = new("Battery");
    readonly Dictionary<string, JsonArray> parts = [];
    readonly ComboBox preset = new() { ItemsSource = PresetNames, SelectedIndex = 0, PlaceholderText = "Custom (edited)", Width = 196, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    readonly ComboBox frame = new() { ItemsSource = Frames.Select(f => f.Name).ToList(), SelectedIndex = 0, Width = UiTheme.DropDownWidth, HorizontalAlignment = HorizontalAlignment.Right, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    internal readonly ComboBox vtolMode = new() { ItemsSource = VtolModes.Select(v => v.Label).ToList(), SelectedIndex = 0, Width = UiTheme.DropDownWidth, HorizontalAlignment = HorizontalAlignment.Right, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    internal readonly ComboBox chemistry = new() { ItemsSource = Chemistries.Select(c => c.Label).ToList(), SelectedIndex = 0, Width = UiTheme.DropDownWidth, HorizontalAlignment = HorizontalAlignment.Right, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    readonly ComboBox heliHead = new() { ItemsSource = HeliHeads, SelectedIndex = 0, Width = UiTheme.DropDownWidth, HorizontalAlignment = HorizontalAlignment.Right, FontSize = 12, MinHeight = 28, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs) };
    readonly StackPanel propSection = new() { Spacing = 0 };
    readonly TextBlock planePropHint = UiTheme.Hint("A plane can have blank fields here. The range, the climb and the top speed then do not show.");
    readonly StackPanel triPanel = new() { IsVisible = false }, biPanel = new() { IsVisible = false }, vanePanel = new() { IsVisible = false }, heliPanel = new() { IsVisible = false }, heliDualPanel = new() { IsVisible = false };
    readonly StackPanel vtolCommonPanel = new() { IsVisible = false }, vtolPanel = new() { IsVisible = false }, fastRatePanel = new() { IsVisible = false }, sitePanel = new(), powerPanel = new();
    Grid vtolRow = new();  // VTOL type: hidden on a fixed-wing plane
    readonly StackPanel surfaceSection = new() { Spacing = UiTheme.SpaceSm };  // hidden on a motor-only tailsitter
    readonly TextBox[][] boxes = [.. Fields.Select(f => Enumerable.Range(0, f.Size).Select(_ => UiTheme.NumericBox(f.Kind, width: f.Size == 1 ? 86 : double.NaN)).ToArray())];
    readonly CheckBox fastRate = new() { Content = "Fast rate loop (FSTRATE__ENABLE)", FontSize = 12 };
    readonly CheckBox telemetry = new() { Content = "ESC RPM telemetry / DShot", FontSize = 12 };
    readonly CheckBox hasWing = new() { Content = "Enable wings", FontSize = 12 };
    readonly CheckBox sport = new() { Content = "Sport", IsChecked = false, IsVisible = false, FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
    readonly CheckBox firstFlight = new() { Content = "Gentle first flight", [ToolTip.TipProperty] = "On: the tune lowers the bandwidth (how fast the loops respond) to 70% for calmer gains on the first flight. Off: full bandwidth.", IsChecked = true, FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
    readonly List<MotorRow> rows = [];
    string[] calibrationWarnings = [];  // of the last calibration from a log
    TextBox[] marked = [];  // the boxes with a red line
    readonly List<OverrideRow> overrideRows = [];
    readonly List<WingRow> wingRows = [];
    internal readonly List<SurfaceRow> surfaceRows = [];
    readonly StackPanel wingTable = new() { Spacing = UiTheme.SpaceSm }, surfaceTable = new() { Spacing = UiTheme.SpaceSm }, table = new() { Spacing = UiTheme.SpaceXs }, overrideTable = new() { Spacing = UiTheme.SpaceSm };
    readonly StackPanel custom = new() { Spacing = UiTheme.SpaceSm, IsVisible = false };
    readonly Expander overrideCard = new() { Header = UiTheme.SectionHeader("Per-motor overrides"), HorizontalAlignment = HorizontalAlignment.Stretch, Padding = UiTheme.PadSectionBody, CornerRadius = new CornerRadius(0) };
    readonly Expander wingCard = new() { Header = UiTheme.SectionHeader("Wing and VTOL (ArduPlane 4.7)"), HorizontalAlignment = HorizontalAlignment.Stretch, Padding = UiTheme.PadSectionBody, CornerRadius = new CornerRadius(0) };
    readonly Canvas drawing = new() { Width = 420, Height = 360, Background = Brushes.Transparent };
    readonly Canvas view = new() { Width = 360, Height = 300, Background = Brushes.Transparent };
    readonly Border viewBorder = new() { BorderThickness = new Thickness(1, 0, 0, 0), Padding = new Thickness(16, 0, 0, 0), IsVisible = false, VerticalAlignment = VerticalAlignment.Top };
    readonly WrapPanel stats = new() { Orientation = Orientation.Horizontal, ItemSpacing = 32, LineSpacing = UiTheme.SpaceSm, Margin = new Thickness(UiTheme.SpaceLg, UiTheme.SpaceLg, UiTheme.SpaceLg, 0) };
    (string Label, string Value, string Note)[] statItems = [];  // the key figures of the airframe, above the drawing
    readonly TextBlock about = new() { Classes = { "muted" }, FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
    readonly TextBlock modelOnlyText = new() { TextWrapping = TextWrapping.Wrap, FontSize = 12, FontWeight = FontWeight.Medium, Text = "This vehicle type has no SITL flight: only the model checked its tune. Check the directions of the motors and the surfaces on the bench, then hover with care." };
    readonly Border modelOnlyBanner = new() { Padding = UiTheme.PadBar, IsVisible = false };
    readonly TextBlock facts = new() { TextWrapping = TextWrapping.Wrap, FontSize = 12 };
    readonly Border factsBanner = new() { Padding = UiTheme.PadBar, IsVisible = false };
    bool marginWarn; // the tune fails the large-disturbance check
    readonly SelectableTextBlock result = new() { TextWrapping = TextWrapping.Wrap, FontSize = 12, LineHeight = 18 };
    readonly Button calibrateBtn, tune, stop = new() { Content = "Stop", IsVisible = false, FontSize = 12, CornerRadius = UiTheme.Radius, Padding = UiTheme.PadBtn, MinHeight = 28 };
    readonly Button themeBtn = new() { FontSize = 12, CornerRadius = UiTheme.Radius, Padding = new Thickness(UiTheme.SpaceSm, UiTheme.SpaceXs), MinHeight = 28, MinWidth = 32 };
    readonly ProgressBar bar = new() { Maximum = 1, Height = 3, IsVisible = false };
    readonly Button uploadButton = new() { IsVisible = false, FontSize = 12, FontWeight = FontWeight.SemiBold, CornerRadius = UiTheme.Radius };
    Func<Task>? uploadNow;
    readonly ScrollViewer resultScroll = new() { MaxHeight = 300 };
    readonly Border outputDrawer = new() { BorderThickness = new Thickness(0, 1, 0, 0), Padding = new Thickness(UiTheme.SpaceLg, UiTheme.SpaceMd), IsVisible = false };
    readonly TextBox vehicles = UiTheme.NumericBox(NumericKind.UnsignedInt, "5000", width: 72);
    readonly TextBox seed = UiTheme.NumericBox(NumericKind.UnsignedInt, "0", width: 56);
    readonly TextBlock trained = new() { Classes = { "muted" }, FontSize = 12, TextWrapping = TextWrapping.Wrap, Text = "Using bundled surrogate model." };
    readonly DispatcherTimer timer = new() { Interval = TimeSpan.FromMilliseconds(350) };

    readonly Border toolbarBorder = new() { BorderThickness = new Thickness(0, 0, 0, 1), Padding = UiTheme.PadBar };
    readonly Border sidebarBorder = new() { BorderThickness = new Thickness(0) };
    readonly GridSplitter splitter = new() { Width = 4, ResizeDirection = GridResizeDirection.Columns };
    readonly Border hudBar = new() { BorderThickness = new Thickness(0, 1, 0, 0), Padding = UiTheme.PadBar };
    readonly Grid viewportArea = new() { RowDefinitions = new RowDefinitions("Auto,Auto,*,Auto") };

    MotorGeom[] shown = [];
    (MotorGeom[] Motors, int Frame, string Size) placed = ([], -1, "");  // the motors of the last check without an error, for a change to the custom layout
    double shownProp = 0.254, k = 1, yaw = 1.0, tilt = 0.5;
    bool shownLetters, shownLua;
    JsonArray? shownWings, wingSections;  // the wings of the form, and their sections from the last check
    Point? dragged;

    int frameBefore;  // the frame before the last selection
    int FrameIdx => Math.Max(0, frame.SelectedIndex);

    public MainView() : this(true) { }

    internal MainView(bool autoCheck)
    {
        this.autoCheck = autoCheck;
        calibrateBtn = UiTheme.ToolButton("Calibrate from log…", () => Safe(Log));
        tune = UiTheme.ToolButton("First-flight tune", () => Safe(Tune), primary: true);
        BuildLayout();
        ApplyTheme();
        WireEvents();
        LoadPreset(0);
    }

    internal void StopTimers()
    {
        timer.Stop();
        var prev = Interlocked.Exchange(ref checkCts, null);
        if (prev != null)
            try { prev.Cancel(); } catch (ObjectDisposedException) { }
    }

    static Border Divider() => new() { Classes = { "hairline" }, Height = 1, Margin = new Thickness(0, UiTheme.SpaceMd, 0, UiTheme.SpaceXs) };

    static Expander FlatSection(string header, Control content) => new()
    {
        Header = UiTheme.SectionHeader(header),
        HorizontalAlignment = HorizontalAlignment.Stretch,
        Padding = UiTheme.PadSectionBody,
        CornerRadius = new CornerRadius(0),
        Content = content,
    };

    Grid BuildForm(string group)
    {
        var form = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto,56") };  // 56: room for "N·m/rad"
        if (group == "frame")
        {
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var lbl = new TextBlock { Text = "Frame", VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 8) };
            const string frameTip = "ArduPilot FRAME_CLASS / FRAME_TYPE layout, Helicopter, Fixed-Wing Plane, or Custom layout (uses Lua mixer).";
            ToolTip.SetTip(lbl, frameTip); ToolTip.SetTip(frame, frameTip);
            Avalonia.Automation.AutomationProperties.SetName(frame, "Frame");
            frame.Margin = new Thickness(0, 0, 0, 8);
            var row = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto"), Children = { lbl, frame } };  // the dropdown does not widen the field column
            Grid.SetColumn(frame, 1); Grid.SetColumnSpan(row, 3);
            form.Children.Add(row);
        }
        if (group == "power")
        {
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var lbl = new TextBlock { Text = "Battery chemistry", VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 8) };
            const string chemTip = "Sets the default cell voltages and the estimates of internal resistance and capacity. A Li-ion pack sags more than a LiPo of the same mass.";
            ToolTip.SetTip(lbl, chemTip); ToolTip.SetTip(chemistry, chemTip);
            Avalonia.Automation.AutomationProperties.SetName(chemistry, "Battery chemistry");
            chemistry.Margin = new Thickness(0, 0, 0, 8);
            var row = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto"), Children = { lbl, chemistry } };
            Grid.SetColumn(chemistry, 1); Grid.SetColumnSpan(row, 3);
            form.Children.Add(row);
        }
        if (group == "heli")
        {
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            var lbl = new TextBlock { Text = "Head type", VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 8) };
            const string headTip = "Main rotor head type used when hub stiffness is blank: 'fbl' (semi-rigid flybarless) or 'teetering'.";
            ToolTip.SetTip(lbl, headTip); ToolTip.SetTip(heliHead, headTip);
            Avalonia.Automation.AutomationProperties.SetName(heliHead, "Head type");
            heliHead.Margin = new Thickness(0, 0, 0, 8);
            var row = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto"), Children = { lbl, heliHead } };  // the dropdown does not widen the field column
            Grid.SetColumn(heliHead, 1); Grid.SetColumnSpan(row, 3);
            form.Children.Add(row);
        }
        for (var i = 0; i < Fields.Length; i++)
        {
            if (Fields[i].Group != group) continue;
            var r = form.RowDefinitions.Count;
            form.RowDefinitions.Add(new RowDefinition(GridLength.Auto));
            if (Fields[i].Size == 1)
            {
                var lbl = new TextBlock { Text = Fields[i].Label, VerticalAlignment = VerticalAlignment.Center, FontSize = 12, Margin = new Thickness(0, 0, 8, 8) };
                ToolTip.SetTip(lbl, Fields[i].Tip); ToolTip.SetTip(boxes[i][0], Fields[i].Tip);
                Avalonia.Automation.AutomationProperties.SetName(boxes[i][0], $"{Fields[i].Label} ({Fields[i].Unit})".Replace(" ()", ""));
                boxes[i][0].Margin = new Thickness(0, 0, 0, 8);
                boxes[i][0].HorizontalAlignment = HorizontalAlignment.Right;  // every form: the fields end on one line, next to the units
                var unit = new TextBlock { Classes = { "muted" }, Text = Fields[i].Unit, FontSize = 12, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(8, 0, 0, 8) };
                Grid.SetRow(lbl, r); Grid.SetRow(boxes[i][0], r); Grid.SetColumn(boxes[i][0], 1); Grid.SetRow(unit, r); Grid.SetColumn(unit, 2);
                form.Children.Add(lbl); form.Children.Add(boxes[i][0]); form.Children.Add(unit);
            }
            else
            {
                var ph = Fields[i].Path.Contains("inertia") ? new[] { "Ixx", "Iyy", "Izz" } : new[] { "Fwd", "Right", "Down" };
                var vec = new Grid { ColumnDefinitions = new ColumnDefinitions("*,4,*,4,*"), Margin = new Thickness(0, 4, 0, 8) };
                for (var j = 0; j < 3; j++)
                {
                    boxes[i][j].PlaceholderText = ph[j];
                    Avalonia.Automation.AutomationProperties.SetName(boxes[i][j], $"{Fields[i].Label} {ph[j]} ({Fields[i].Unit})");
                    ToolTip.SetTip(boxes[i][j], Fields[i].Tip);
                    Grid.SetColumn(boxes[i][j], j * 2);
                    vec.Children.Add(boxes[i][j]);
                }
                var lbl = new TextBlock { Text = $"{Fields[i].Label} ({Fields[i].Unit})", FontSize = 12, Margin = new Thickness(0, 4, 0, 4) };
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
        ToolTip.SetTip(fastRate, "Enables ArduCopter 4.7 high-rate PID loop (FSTRATE_ENABLE = 1). Not supported on ArduPlane/VTOL or ArduCopter-Heli.");
        ToolTip.SetTip(telemetry, "Enable if ESCs report live RPM via bidirectional DShot or ESC telemetry (uses INS_HNTCH_MODE = 3).");
        ToolTip.SetTip(hasWing, "Include lifting surfaces for ArduPlane 4.7 planes, QuadPlanes, tiltrotors, or tailsitters.");
        ToolTip.SetTip(sport, "Calibrated multirotors: 35 deg and 4.5 dB of margin (standard 45 deg, 6 dB) and less motor-noise weight. Faster disturbance rejection; the motors run hotter.");
        ToolTip.SetTip(firstFlight, "Conservative lower bandwidth (0.70×) for maiden flights. Uncheck for a full-bandwidth tune after verifying the model or log calibration.");
        // Top toolbar
        var leftTools = new StackPanel
        {
            Orientation = Orientation.Horizontal, Spacing = 8, VerticalAlignment = VerticalAlignment.Center,
            Children =
            {
                new TextBlock { Text = "ArduMorph", FontSize = 15, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center, Margin = new Thickness(0, 0, 8, 0) },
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
                calibrateBtn,
                firstFlight,
                sport,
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
        var customHdr = new Grid { ColumnDefinitions = new ColumnDefinitions("20,*,4,*,4,*,4,70,4,28") };
        void AddHdr(string txt, int col) { var t = new TextBlock { Classes = { "muted" }, Text = txt, FontSize = 12 }; Grid.SetColumn(t, col); customHdr.Children.Add(t); }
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

        triPanel.Children.AddRange([UiTheme.SectionLabel("Yaw servo (tricopter)"), BuildForm("tri")]);
        biPanel.Children.AddRange([UiTheme.SectionLabel("Tilt servos (bicopter)"), BuildForm("bi")]);
        vanePanel.Children.AddRange([UiTheme.SectionLabel("Control vanes"), BuildForm("vane")]);
        heliPanel.Children.AddRange([UiTheme.SectionLabel("Helicopter rotor (arducopter-heli)"), BuildForm("heli")]);
        heliDualPanel.Children.Add(BuildForm("heli_dual"));
        vtolCommonPanel.Children.Add(BuildForm("vtol_common"));
        vtolPanel.Children.Add(BuildForm("vtol"));
        fastRatePanel.Children.Add(BuildForm("fstrate"));
        sitePanel.Children.Add(BuildForm("site"));
        powerPanel.Children.Add(BuildForm("power"));

        vtolRow = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        var vtolLbl = new TextBlock { Text = "VTOL type", FontSize = 12, VerticalAlignment = VerticalAlignment.Center };
        const string vtolTip = "ArduPlane 4.7 VTOL architecture: motors-only tailsitter (coupled hover+wing), lift+cruise QuadPlane, tiltrotor, or control-surface tailsitter.";
        ToolTip.SetTip(vtolLbl, vtolTip); ToolTip.SetTip(vtolMode, vtolTip);
        vtolRow.Children.Add(vtolLbl); Grid.SetColumn(vtolMode, 1); vtolRow.Children.Add(vtolMode);

        surfaceSection.Children.AddRange([
            Divider(),
            UiTheme.SectionLabel("Control surfaces"),
            UiTheme.Hint("Required for fixed-wing planes, QuadPlanes, tiltrotors, and control-surface tailsitters."),
            surfaceTable,
            UiTheme.ToolButton("+ Add surface", () => { AddSurface(); Changed(); return Task.CompletedTask; }),
        ]);
        wingCard.Content = new StackPanel
        {
            Spacing = UiTheme.SpaceSm,
            Children =
            {
                hasWing, vtolRow, vtolCommonPanel, vtolPanel, BuildForm("wing"),
                UiTheme.Hint("First wing sets the fixed-wing reference frame."),
                wingTable,
                UiTheme.ToolButton("+ Add wing", () => { AddWing(); Changed(); return Task.CompletedTask; }),
                surfaceSection,
            },
        };

        propSection.Children.AddRange([
            Divider(),
            UiTheme.SectionLabel("Propulsion and battery"),
            motorCatalog,
            propCatalog,
            batteryCatalog,
            BuildForm("prop"),
            UiTheme.Hint("Stator size: the four digits in the motor name. For example, 2212 is 22 mm by 12 mm."),
            planePropHint,
        ]);

        var inspector = new StackPanel
        {
            Margin = UiTheme.PadPage,
            Children =
            {
                UiTheme.SectionLabel("Frame and mass"),
                BuildForm("frame"),
                triPanel, biPanel, vanePanel, heliPanel, heliDualPanel,
                custom,
                propSection,
                new StackPanel
                {
                    Spacing = UiTheme.SpaceSm, Margin = new Thickness(0, UiTheme.SpaceMd, 0, 0),
                    Children =
                    {
                        overrideCard,
                        wingCard,
                        FlatSection("Controller and measured data", new StackPanel
                        {
                            Spacing = UiTheme.SpaceSm,
                            Children =
                            {
                                BuildForm("more"), powerPanel, sitePanel, fastRate, fastRatePanel, telemetry,
                                UiTheme.Hint("Blank fields use first-principles estimates."),
                            },
                        }),
                    },
                },
            },
        };
        if (Desktop)
        {
            var adv = FlatSection("Surrogate model (advanced)", new StackPanel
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
        modelOnlyBanner.Child = modelOnlyText;
        factsBanner.Child = facts;
        viewBorder.Child = view;
        // the 2D drawing and the 3D view side by side, scaled down together in a small window
        var canvasHost = new Viewbox
        {
            Stretch = Stretch.Uniform, StretchDirection = StretchDirection.DownOnly,
            HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Top, Margin = new Thickness(0, UiTheme.SpaceLg, 0, 0),
            Child = new StackPanel { Orientation = Orientation.Horizontal, Children = { drawing, viewBorder } },
        };
        canvasHost.LayoutUpdated += (_, _) => FitLabels(canvasHost);
        var canvasCell = new Border { ClipToBounds = true, Child = canvasHost };

        hudBar.Child = about;

        // status strip: progress, errors and calibration results
        resultScroll.Content = result;
        outputDrawer.Child = new StackPanel
        {
            Spacing = 8,
            Children = { bar, resultScroll, uploadButton },
        };
        uploadButton.Click += async (_, _) => await Safe(() => uploadNow!());
        result.PropertyChanged += (_, e) => { if (e.Property == TextBlock.TextProperty) (uploadButton.IsVisible, resultScroll.Offset) = (false, default); };  // the button belongs to the comparison text

        var airframe = new Grid { RowDefinitions = new RowDefinitions("*,Auto,Auto") };
        // In a small window the figures take most of the height: the drawing keeps a readable size and the tab scrolls.
        var figures = new ScrollViewer { Content = new StackPanel { Children = { stats, canvasCell } } };
        void FitDrawing() => canvasCell.Height = Math.Max(DrawingMin, figures.Bounds.Height - stats.DesiredSize.Height);
        figures.SizeChanged += (_, _) => FitDrawing();
        stats.SizeChanged += (_, _) => FitDrawing();
        airframe.Children.Add(figures);
        airframe.Children.Add(hudBar);
        Grid.SetRow(hudBar, 1);
        var files = BuildStep();
        Grid.SetRow(files, 2);
        airframe.Children.Add(files);
        airframeTab.Content = airframe;
        var tuneScroll = new ScrollViewer { Content = tunePanel };
        WatchTuneWidth(tuneScroll);
        tuneTab.Content = tuneScroll;
        logTab.Content = new ScrollViewer { Content = logPanel };
        RenderLog();
        compareTab.Content = new ScrollViewer { Content = comparePanel, HorizontalScrollBarVisibility = Avalonia.Controls.Primitives.ScrollBarVisibility.Auto };
        RenderCompare();
        BuildDesign();
        tabs.ItemsSource = new[] { designTab, airframeTab, compareTab, tuneTab, logTab };
        tabs.SelectedItem = airframeTab;
        Grid.SetRow(modelOnlyBanner, 0);
        Grid.SetRow(factsBanner, 1);
        Grid.SetRow(tabs, 2);
        Grid.SetRow(outputDrawer, 3);
        viewportArea.Children.AddRange([modelOnlyBanner, factsBanner, tabs, outputDrawer]);

        // Root shell: top toolbar + resizable split body
        var body = new Grid
        {
            ColumnDefinitions =
            {
                new ColumnDefinition(31, GridUnitType.Star) { MinWidth = 360, MaxWidth = 680 },  // 400 px at a 1280 px window; 360 px fits the longest label and its field
                new ColumnDefinition(4, GridUnitType.Pixel),
                new ColumnDefinition(69, GridUnitType.Star) { MinWidth = 580 },  // the Tune tab tables fit: the splitter stops here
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

    const double DrawingMin = 220;  // smallest height of the drawing: its text stays readable

    // One cell for each figure: a muted label over the value.
    const string HoverNote = "Firmware range 13–69%", LiftNote = "Warning below 1.6×";  // the range that tells if the figure is good

    void ShowStats((string Label, string Value, string Note)[] items)
    {
        statItems = items;
        stats.Children.Clear();
        foreach (var (label, value, note) in items)
            stats.Children.Add(new StackPanel
            {
                Spacing = 2,
                Children =
                {
                    new TextBlock { Text = label, FontSize = 12, Foreground = UiTheme.Muted(darkMode) },
                    new TextBlock { Text = value, FontSize = 20, FontFeatures = UiTheme.Tabular, FontWeight = FontWeight.SemiBold, Foreground = UiTheme.Ink(darkMode) },
                    new TextBlock { Text = note, FontSize = 11, Foreground = UiTheme.Muted(darkMode) },
                },
            });
    }

    void ApplyTheme()
    {
        if (Application.Current != null)
            Application.Current.RequestedThemeVariant = darkMode ? ThemeVariant.Dark : ThemeVariant.Light;
        themeBtn.Content = new PathIcon { Width = 14, Height = 14, Data = darkMode ? UiTheme.SunIcon : UiTheme.MoonIcon };
        ToolTip.SetTip(themeBtn, darkMode ? "Light theme" : "Dark theme");
        AutomationProperties.SetName(themeBtn, darkMode ? "Light theme" : "Dark theme");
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
        UiTheme.Primary(uploadButton, darkMode);
        UiTheme.Primary(tune, darkMode, renderTune == null);
        ShowStats(statItems);
        DrawSections();
        bar.Foreground = UiTheme.Ink(darkMode);
        modelOnlyBanner.Background = UiTheme.WarnBg(darkMode);
        modelOnlyText.Foreground = UiTheme.WarnFg(darkMode);
        ColourStep();
        factsBanner.Background = factsIsError ? UiTheme.ErrBg(darkMode) : UiTheme.WarnBg(darkMode);
        facts.Foreground = factsIsError ? UiTheme.ErrFg(darkMode) : UiTheme.WarnFg(darkMode);

        var subBg = UiTheme.SubPanelBg(darkMode);
        void Walk(Control c)
        {
            if (c is Border b && b.Classes.Contains("hairline")) b.Background = hair;
            else if (c is Border sub && sub.Classes.Contains("subpanel")) { sub.Background = subBg; sub.BorderBrush = hair; }
            else if (c is TextBlock t && t.Classes.Contains("muted")) t.Foreground = muted;
            if (c is Avalonia.Controls.Primitives.HeaderedContentControl h && h.Header is Control header) Walk(header);
            if (c is TabControl tc) foreach (var item in tc.Items) if (item is Control tab) Walk(tab);  // the tabs
            if (c is Panel p) foreach (var ch in p.Children) Walk(ch);
            else if (c is ContentControl cc && cc.Content is Control inner) Walk(inner);
            else if (c is Decorator dec && dec.Child is Control child) Walk(child);
        }
        if (Content is Control root) Walk(root);
        Redraw();
        if (renderTune != null) renderTune(); else ClearTune();
        RenderLog();
        RenderDesign();
        RenderCompare();
    }

    // The [vtol] type: "" for a plane (no VTOL), null without a wing or for a motor-only tailsitter (no control surfaces).
    string? VtolKind() => Frames[FrameIdx].Class == -2 ? ""
        : hasWing.IsChecked == true ? VtolModes[Math.Max(0, vtolMode.SelectedIndex)].Kind : null;

    // A group of Fields is on screen. UpdateFrameVisibility shows the panel of each group, and Read() reads only these groups.
    bool GroupShown(string group)
    {
        var cls = Frames[FrameIdx].Class;
        var vk = VtolKind();
        return group switch
        {
            "prop" => cls is not (6 or 11),
            "power" => cls is not (6 or 11),  // Read() removes these for a helicopter
            "site" => cls is not (6 or 11 or -2),
            "wing" => cls == -2 || hasWing.IsChecked == true,
            "tri" => cls == 7,
            "bi" => cls == 10,
            "vane" => cls is 8 or 9,
            "heli" => cls is 6 or 11,
            "heli_dual" => cls == 11,
            "fstrate" => fastRate.IsEnabled && fastRate.IsChecked == true,
            "vtol_common" => vk is "quadplane" or "tiltrotor",
            "vtol" => vk == "tiltrotor",
            _ => true,  // frame, more
        };
    }

    static int StarterIndex(int cls) => Array.FindIndex(Presets, p => p.Name == cls switch
    {
        6 => "Helicopter 500 (Example)", 11 => "Tandem helicopter", 8 => "SingleCopter", 9 => "CoaxCopter", 10 => "Bicopter", -2 => "Fixed-wing plane", _ => "",
    });

    static bool CanCalibrate(int cls) => cls != -2;  // planes have no hover

    void UpdateModelOnlyBanner() =>  // the other classes fly in SITL (docs/results.md, section 2)
        modelOnlyBanner.IsVisible = Frames[FrameIdx].Class is 10 && !string.IsNullOrEmpty(VtolKind()) || fastRate.IsChecked == true;

    bool HasField(string path)
    {
        var i = Array.FindIndex(Fields, f => f.Path == path);
        return i >= 0 && boxes[i].All(b => Number(b.Text, Fields[i].Scale) is > 0);
    }

    // With a current tune on the Tune tab the button is a plain "Tune again": Export is the next step, and a grey bold button looked disabled.
    void UpdateTuneButtonLabel()
    {
        var cls = Frames[FrameIdx].Class;
        // the calibration of a matrix multirotor or a Tricopter gives these three: predict refuses sport without them
        sport.IsVisible = Get(spec, "motor.tau_s") != null && HasField("prop.thrust_max_n") && HasField("mass.inertia_kgm2")
            && hasWing.IsChecked != true && cls is not (6 or 8 or 9 or 10 or 11 or -2);
        if (!sport.IsVisible || firstFlight.IsChecked == true) sport.IsChecked = false;
        tune.Content = renderTune != null ? "Tune again" : firstFlight.IsChecked == true ? "First-flight tune" : sport.IsChecked == true ? "Sport tune" : "Final tune";
        tune.FontWeight = renderTune != null ? FontWeight.Normal : FontWeight.SemiBold;
    }

    void UpdateFrameVisibility()
    {
        var cls = Frames[FrameIdx].Class;
        var isCustom = cls == 0;
        var isHeli = cls is 6 or 11;
        var isPlane = cls == -2;
        var showMotors = isCustom || explicitMotors;
        boxes[0][0].IsEnabled = !showMotors && !isHeli && !isPlane;
        custom.IsVisible = showMotors;
        overrideCard.IsVisible = !showMotors && !isHeli && !isPlane;
        propSection.IsVisible = GroupShown("prop");
        planePropHint.IsVisible = isPlane;
        triPanel.IsVisible = GroupShown("tri");
        biPanel.IsVisible = GroupShown("bi");
        vanePanel.IsVisible = GroupShown("vane");
        heliPanel.IsVisible = GroupShown("heli");
        sitePanel.IsVisible = GroupShown("site");
        powerPanel.IsVisible = GroupShown("power");
        heliDualPanel.IsVisible = GroupShown("heli_dual");
        hasWing.IsEnabled = !isPlane && !isHeli && cls is not (8 or 9);  // spec.py rejects [heli] and QuadPlane 8/9 with wings
        if (isPlane && hasWing.IsChecked != true) hasWing.IsChecked = true;
        if ((isHeli || cls is 8 or 9) && hasWing.IsChecked == true) hasWing.IsChecked = false;
        wingCard.IsVisible = !isHeli;
        drawing.IsVisible = !isPlane;  // the 2D view shows rotors; a plane has the 3D wing view only
        viewBorder.BorderThickness = new Thickness(isPlane ? 0 : 1, 0, 0, 0);
        viewBorder.Padding = new Thickness(isPlane ? 0 : 16, 0, 0, 0);
        vtolRow.IsVisible = !isPlane;
        UpdateVtolVisibility();
        var wingsActive = isPlane || hasWing.IsChecked == true;
        fastRate.IsEnabled = !wingsActive && !isHeli;
        if (!fastRate.IsEnabled && fastRate.IsChecked == true) fastRate.IsChecked = false;
        fastRatePanel.IsVisible = GroupShown("fstrate");
        var canCalibrate = CanCalibrate(cls);
        calibrateBtn.IsEnabled = canCalibrate;
        ToolTip.SetTip(calibrateBtn, canCalibrate
            ? "Calibrate hover thrust, inertia, and motor lag from an ArduPilot DataFlash (.bin) hover log."
            : "Flight-log calibration (.bin) is not supported for fixed-wing planes.");
        UpdateModelOnlyBanner();
        UpdateTuneButtonLabel();
        if (isHeli) Redraw();  // the rotor discs follow the frame, not the check
    }

    void UpdateVtolVisibility()
    {
        vtolCommonPanel.IsVisible = GroupShown("vtol_common");
        vtolPanel.IsVisible = GroupShown("vtol");
        surfaceSection.IsVisible = VtolKind() != null;  // a motor-only tailsitter has no control surfaces; a plane has
        UpdateModelOnlyBanner();
    }

    void LoadPreset(int index)
    {
        Load(JsonNode.Parse(Presets[index].Json)!.AsObject());
        loading = true;
        preset.SelectedIndex = index;
        loading = false;
    }

    // The example of another class with what the user already entered: the class needs values that the old vehicle does not have.
    static JsonObject StartFrom(JsonObject example, JsonObject old, int cls)
    {
        foreach (var path in Measured) Set(old, path, null);  // measured on the other frame
        var winged = cls is 10 or -2 && old["wings"] != null;
        string[] same = ["name", "mass", "motor", "prop", "battery", "esc", "controller"];
        foreach (var key in same.Concat(cls switch { 6 or 11 => ["heli"], 8 or 9 => ["vanes", "site"], 10 => ["site"], _ => [] }).Concat(winged ? ["aero", "wings", "surfaces"] : []))
            if (old[key] is JsonObject from) foreach (var (name, value) in from) Set(example, $"{key}.{name}", value?.DeepClone());
            else if (old[key] is { } whole) example[key] = whole.DeepClone();
        if (winged && old["surfaces"] == null) example.Remove("surfaces");
        if (winged && cls == 10 && Text(Get(old, "vtol.type")) is "tiltrotor" or "tailsitter") Set(example, "vtol.type", Text(Get(old, "vtol.type")));
        if (cls == 10 && Get(old, "frame.size_m") is { } size) Set(example, "frame.size_m", size.DeepClone());
        return example;
    }

    // The frame that was selected before stays, with all its values.
    // the fields that place the motors of a standard frame: a blank size comes from the propeller
    string SizeText() => string.Join("|", Fields.Zip(boxes).Where(f => f.First.Path is "frame.size_m" or "prop.diameter_in").Select(f => f.Second[0].Text));

    void KeepFrame(int before, string why)
    {
        loading = true;
        frame.SelectedIndex = before;
        loading = false;
        ShowBanner($"The frame did not change, because the values of this one would be lost. {why}", isError: true);
    }

    void WireEvents()
    {
        foreach (var (control, name) in new (Control, string)[] { (preset, "Example"), (vtolMode, "VTOL type"), (vehicles, "Vehicles"), (seed, "Seed") })
            AutomationProperties.SetName(control, name);
        themeBtn.Click += (_, _) => { darkMode = !darkMode; ApplyTheme(); };
        preset.SelectionChanged += (_, _) =>
        {
            if (loading || preset.SelectedIndex < 0) return;
            LoadPreset(preset.SelectedIndex);
            ForgetStep();
        };
        frame.SelectionChanged += (_, _) =>
        {
            var (before, index, cls) = (frameBefore, FrameIdx, Frames[FrameIdx].Class);
            frameBefore = index;
            // a helicopter, a vane or tilt frame and a plane need values a quad has not: start from the example of the class
            if (!loading && StarterIndex(cls) is var starter && starter >= 0)
            {
                if (preset.SelectedIndex >= 0) LoadPreset(starter);  // an example that nobody changed
                else
                {
                    loading = true;
                    frame.SelectedIndex = before;
                    var (old, why) = Read();
                    if (old != null) frame.SelectedIndex = index;
                    loading = false;
                    if (old == null) { KeepFrame(before, why!); return; }
                    Load(StartFrom(JsonNode.Parse(Presets[starter].Json)!.AsObject(), old, cls));
                    if (cls == -2 && surfaceRows.Count == 0) EnsureDefaultSurfaces();
                }
                ForgetStep();
                return;
            }
            var hadRows = explicitMotors;  // a frame with its own motor table: the rows already have the positions and the parts of each motor
            var motors = placed.Frame == before && placed.Size == SizeText() ? placed.Motors : [];
            if (cls == 0 && !loading && !hadRows && motors.Length == 0 && Frames[before].Class is not (0 or 6 or 11 or -2))
            {
                KeepFrame(before, "Wait for the check of the last change, or correct the marked fields.");  // the custom layout starts from the motors of the last check
                return;
            }
            if (!loading) { explicitMotors = false; ForgetStep(); }
            if (cls == 0 && !loading && hadRows) spec.Remove("frame");
            else if (cls == 0 && !loading)
            {
                var (ovs, _) = ReadOverrides();
                var byIndex = new Dictionary<int, JsonObject>();
                if (ovs != null)
                    foreach (var ov in ovs.OfType<JsonObject>())
                        if (AsDouble(ov["index"]) is double idx)
                            byIndex[(int)idx] = ov;
                table.Children.Clear();
                rows.Clear();
                for (var i = 0; i < motors.Length; i++)
                {
                    var m = motors[i];
                    JsonObject? extra = null;
                    if (byIndex.TryGetValue(i + 1, out var ov))
                    {
                        extra = ov.DeepClone().AsObject();
                        extra.Remove("index");
                    }
                    if (extra?["axis"] == null && (Math.Abs(m.Ax) > 1e-4 || Math.Abs(m.Ay) > 1e-4 || Math.Abs(m.Az + 1.0) > 1e-4))
                    {
                        extra ??= new JsonObject();
                        extra["axis"] = new JsonArray(Math.Round(m.Ax, 5), Math.Round(m.Ay, 5), Math.Round(m.Az, 5));
                    }
                    AddRow([m.X * 1000, m.Y * 1000, m.Z * 1000], m.Cw, extra);
                }
                overrideTable.Children.Clear();
                overrideRows.Clear();
                spec.Remove("frame");
            }
            UpdateFrameVisibility();
            Changed();
        };
        vtolMode.SelectionChanged += (_, _) =>
        {
            UpdateVtolVisibility();
            var vk = VtolModes[Math.Max(0, vtolMode.SelectedIndex)].Kind;
            if (!loading && vk != null && surfaceRows.Count == 0) EnsureDefaultSurfaces();
            Changed();
        };
        heliHead.SelectionChanged += (_, _) => Changed();
        chemistry.SelectionChanged += (_, _) =>
        {
            if (loading) return;
            if (spec["battery"] is JsonObject b && new[] { "cell_v_max", "cell_v_min", "resistance_mohm" }.Count(b.Remove) > 0)
                ShowNotice("Battery chemistry changed; hidden cell voltages and resistance were cleared so the chemistry defaults apply.");
            batteryCatalog.Index = -1;  // no longer the catalog pack
            Changed();
        };
        ToolTip.SetTip(motorCatalog, "Fills KV, stator size, resistance, no-load current and mass from the maker's data sheet. The source is shown after you pick.");
        motorCatalog.Fill = () => Safe(() => LoadPart(motorCatalog, "motors"));
        motorCatalog.Picked += i => ApplyMotor(parts["motors"][i]!.AsObject());
        WirePart(propCatalog, "props", "prop", ["diameter_in", "pitch_in", "blades", "mass_kg"], ["thrust_max_n", "torque_scale"],
            "Fills diameter, pitch, blades and mass. Data from FPV-DB (fpv-db.com, CC BY 4.0) and OpenCopterCalc (MIT).");
        WirePart(batteryCatalog, "batteries", "battery", ["chemistry", "cells", "capacity_mah", "c_rating", "mass_kg", "size_m"], ["cell_v_max", "cell_v_min", "resistance_mohm"],
            "Fills chemistry, cells, capacity, rating, mass and size. Data from FPV-DB (fpv-db.com, CC BY 4.0) and OpenCopterCalc (MIT). A LiPo C rating from a shop is often a burst rate.");
        foreach (var (box, part) in new[] { (motorCatalog, "motor"), (propCatalog, "propeller"), (batteryCatalog, "battery") })
            TellMisses(box, part);
        firstFlight.IsCheckedChanged += (_, _) => TuneOptionChanged();
        sport.IsCheckedChanged += (_, _) =>
        {
            if (sport.IsChecked == true) firstFlight.IsChecked = false;
            TuneOptionChanged();
        };
        for (var i = 0; i < Fields.Length; i++)
        {
            var path = Fields[i].Path;
            foreach (var box in boxes[i])
                box.TextChanging += (_, _) => OnFieldChanged(path, box);
        }
        fastRate.IsCheckedChanged += (_, _) =>
        {
            fastRatePanel.IsVisible = GroupShown("fstrate");
            UpdateModelOnlyBanner();
            Changed(clearsCalibration: false);
        };
        telemetry.IsCheckedChanged += (_, _) => Changed(clearsCalibration: false);
        hasWing.IsCheckedChanged += (_, _) =>
        {
            if (hasWing.IsChecked == true && wingRows.Count == 0 && !loading) AddWing();
            UpdateFrameVisibility();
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
