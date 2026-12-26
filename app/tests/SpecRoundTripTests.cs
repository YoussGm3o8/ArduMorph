using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using Avalonia.Controls;
using Avalonia.Interactivity;
using Avalonia.Media;
using Avalonia;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Xunit;

[assembly: AvaloniaTestApplication(typeof(ArduMorph.Tests.TestApp))]

namespace ArduMorph.Tests;

/// <summary>The headless app of the tests. [AvaloniaFact] runs each test on its UI thread: a view built on another thread throws.</summary>
public static class TestApp
{
    public static AppBuilder BuildAvaloniaApp()
    {
        App.Tuner = (_, _, _, _, _) => Task.FromResult("""{"result":null,"error":"stub"}""");
        return AppBuilder.Configure<App>().UseSkia().WithInterFont()  // real text sizes and images, the same font on every machine
            .UseHeadless(new AvaloniaHeadlessPlatformOptions { UseHeadlessDrawing = false });
    }
}

public class SpecRoundTripTests
{
    static double AsDouble(JsonNode? node) => node is JsonValue v
        ? (v.TryGetValue(out double d) ? d : v.TryGetValue(out long l) ? l : v.TryGetValue(out int i) ? i : throw new InvalidOperationException($"Not numeric: {node}"))
        : throw new InvalidOperationException($"Not a JsonValue: {node}");

    sealed class Restore(MainView view, Tuner? tuner) : IDisposable
    {
        public void Dispose() { if (tuner != null) App.Tuner = tuner; view.StopTimers(); }
    }

    static IDisposable Stopping(MainView view, Tuner? tuner = null) => new Restore(view, tuner);

    static string RepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "examples")))
            dir = dir.Parent;
        return dir?.FullName ?? throw new DirectoryNotFoundException("Could not find repository root containing examples/.");
    }

    static string? FindPython(string root) => DesktopTuner.ResolvePython(cwd: root);  // the Python of the app: also in a git worktree

    static JsonObject LoadTomlAsJson(string root, string tomlPath)
    {
        var py = FindPython(root)!;
        var psi = new ProcessStartInfo(py)
        {
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            UseShellExecute = false,
            WorkingDirectory = root,
        };
        psi.ArgumentList.Add("-c");
        psi.ArgumentList.Add("import json, sys, tomllib; print(json.dumps(tomllib.load(open(sys.argv[1], 'rb'))))");
        psi.ArgumentList.Add(tomlPath);
        using var proc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start python.");
        var stdout = proc.StandardOutput.ReadToEnd();
        var stderr = proc.StandardError.ReadToEnd();
        proc.WaitForExit();
        Assert.True(proc.ExitCode == 0, $"Failed reading {tomlPath}: {stderr}");
        return JsonNode.Parse(stdout)!.AsObject();
    }

    static void ValidateWithPython(string root, JsonObject spec)
    {
        var py = FindPython(root)!;
        var psi = new ProcessStartInfo(py)
        {
            RedirectStandardInput = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            UseShellExecute = false,
            WorkingDirectory = root,
        };
        psi.ArgumentList.Add("-c");
        psi.ArgumentList.Add("import json, sys; from ardumorph import physics, spec; physics.analyze(spec.parse_spec(json.load(sys.stdin)))");
        using var proc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start python.");
        proc.StandardInput.Write(spec.ToJsonString());
        proc.StandardInput.Close();
        var stderr = proc.StandardError.ReadToEnd();
        proc.WaitForExit();
        Assert.True(proc.ExitCode == 0, $"ardumorph.spec.parse_spec/physics.analyze rejected round-tripped spec:\n{stderr}\n{spec.ToJsonString()}");
    }

    public static IEnumerable<object[]> ExampleFiles()
    {
        var root = RepoRoot();
        foreach (var file in Directory.GetFiles(Path.Combine(root, "examples"), "*.toml").OrderBy(f => f))
            yield return [Path.GetFileName(file)];
    }

    [AvaloniaTheory]
    [MemberData(nameof(ExampleFiles))]
    public void AllExamplesRoundTripWithoutLoss(string filename)
    {
        var root = RepoRoot();
        var path = Path.Combine(root, "examples", filename);
        var original = LoadTomlAsJson(root, path);

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(original.DeepClone().AsObject()), $"MainView.Load rejected {filename}");

        var (roundTripped, error) = view.Read();
        Assert.Null(error);
        Assert.NotNull(roundTripped);

        // Verify ArduMorph Python spec validator + Layer 1 analyzer accepts the round-tripped object.
        ValidateWithPython(root, roundTripped!);

        // Frame table must be preserved whenever original had [frame].
        if (original["frame"] is JsonObject origFrame)
        {
            var rtFrame = Assert.IsType<JsonObject>(roundTripped!["frame"]);
            Assert.Equal((int)AsDouble(origFrame["class"]), (int)AsDouble(rtFrame["class"]));
            Assert.Equal((int)AsDouble(origFrame["type"]), (int)AsDouble(rtFrame["type"]));
        }
        else
        {
            Assert.Null(roundTripped!["frame"]);
        }

        // Wing dihedral_deg (e.g. 90 deg vertical fins) and area_m2 (m^2, not dm^2) must round-trip.
        if (original["wings"] is JsonArray origWings)
        {
            var rtWings = Assert.IsType<JsonArray>(roundTripped!["wings"]);
            Assert.Equal(origWings.Count, rtWings.Count);
            for (var i = 0; i < origWings.Count; i++)
            {
                var ow = origWings[i]!.AsObject();
                var rw = rtWings[i]!.AsObject();
                Assert.Equal(AsDouble(ow["span_m"]), AsDouble(rw["span_m"]), 6);
                Assert.Equal(AsDouble(ow["area_m2"]), AsDouble(rw["area_m2"]), 6);
                Assert.Equal(AsDouble(ow["incidence_deg"]), AsDouble(rw["incidence_deg"]), 6);
                var origDih = ow["dihedral_deg"] != null ? AsDouble(ow["dihedral_deg"]) : 0.0;
                var rtDih = rw["dihedral_deg"] != null ? AsDouble(rw["dihedral_deg"]) : 0.0;
                Assert.Equal(origDih, rtDih, 6);
            }
        }

        // Control surfaces must round-trip cleanly.
        if (original["surfaces"] is JsonArray origSurfaces)
        {
            var rtSurfaces = Assert.IsType<JsonArray>(roundTripped!["surfaces"]);
            Assert.Equal(origSurfaces.Count, rtSurfaces.Count);
            for (var i = 0; i < origSurfaces.Count; i++)
                Assert.Equal((string?)origSurfaces[i]!["type"], (string?)rtSurfaces[i]!["type"]);
        }
    }

    [AvaloniaFact]
    public void ATextInATabTakesTheNewThemeColor()
    {
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        view.ToggleThemeForTest();  // dark: the muted text of the Airframe tab status bar follows
        Assert.Equal(((ISolidColorBrush)UiTheme.Muted(true)).Color, view.AboutColorForTest);
        view.ToggleThemeForTest();
        Assert.Equal(((ISolidColorBrush)UiTheme.Muted(false)).Color, view.AboutColorForTest);
    }

    [AvaloniaFact]
    public void ThrustStandDataIsNotACalibrationAndVaneFramesDropWings()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        // quad5 gives prop.thrust_max_n from a thrust stand: it still gets the first-flight tune.
        var quad = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad5.toml"));
        Assert.NotNull(quad["prop"]!["thrust_max_n"]);
        Assert.True(view.Load(quad));
        Assert.True(view.FirstFlightCheckedForTest);

        // An inertia from CAD too: the vehicle has not flown, and an edit of its weight keeps the inertia. Only a log gives motor.tau_s.
        var calibrated = quad.DeepClone().AsObject();
        calibrated["mass"]!["inertia_kgm2"] = new JsonArray(0.004, 0.004, 0.007);
        Assert.True(view.Load(calibrated.DeepClone().AsObject()));
        Assert.True(view.FirstFlightCheckedForTest);
        view.SetFieldForTest("mass.min_kg", "0.65");
        Assert.NotNull(view.Read().Spec!["mass"]!["inertia_kgm2"]);
        calibrated["motor"]!["tau_s"] = 0.03;
        Assert.True(view.Load(calibrated));
        Assert.False(view.FirstFlightCheckedForTest);

        // A calibrated helicopter, vane or tilt frame has no motor.tau_s: the mark of `calibrate` tells it, also when the file opens again.
        var bicopter = LoadTomlAsJson(root, Path.Combine(root, "examples", "bicopter.toml"));
        bicopter["calibrated"] = true;
        bicopter["prop"]!["thrust_max_n"] = 15.0;
        bicopter["mass"]!["inertia_kgm2"] = new JsonArray(0.02, 0.02, 0.03);
        Assert.True(view.Load(bicopter));
        Assert.False(view.FirstFlightCheckedForTest);
        Assert.True((bool)view.Read().Spec!["calibrated"]!);
        view.SetFieldForTest("motor.kv", "700");
        var edited = view.Read().Spec!;
        Assert.Null(edited["prop"]!["thrust_max_n"]);  // measured with the old motor
        Assert.Null(edited["mass"]!["inertia_kgm2"]);
        Assert.Null(edited["calibrated"]);
        Assert.True(view.FirstFlightCheckedForTest);

        // A winged spec switched to SingleCopter or CoaxCopter loses its wings (no QuadPlane 8/9).
        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "quadplane.toml"))));
        view.SetFrameByClassForTest(8);
        Assert.False(view.HasWingEnabledForTest);
        var (d, error) = view.Read();
        Assert.Null(d?["wings"]);
    }

    [AvaloniaFact]
    public void BatteryChemistryAndRatingSurviveRead()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        var quad = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad5.toml"));
        quad["battery"]!["chemistry"] = "liion";
        quad["battery"]!["c_rating"] = 10;
        Assert.True(view.Load(quad));
        var (d, error) = view.Read();
        Assert.Null(error);
        Assert.Equal("liion", (string?)d!["battery"]!["chemistry"]);
        Assert.Equal(10, AsDouble(d["battery"]!["c_rating"]), 6);
        quad["battery"]!.AsObject().Remove("chemistry");  // LiPo, the default, is not written
        Assert.True(view.Load(quad));
        Assert.Equal(0, view.chemistry.SelectedIndex);
        (d, _) = view.Read();
        Assert.Null(d!["battery"]!["chemistry"]);
        view.chemistry.SelectedIndex = 4;  // the dropdown writes the key
        (d, _) = view.Read();
        Assert.Equal("lifepo4", (string?)d!["battery"]!["chemistry"]);

        // Hidden cell voltages and resistance of the old pack go when the chemistry changes: they would win over its defaults.
        quad["battery"]!["cell_v_min"] = 3.7;
        quad["battery"]!["resistance_mohm"] = 9.0;
        Assert.True(view.Load(quad));
        view.chemistry.SelectedIndex = 4;
        (d, error) = view.Read();
        Assert.Null(error);
        Assert.Null(d!["battery"]!["cell_v_min"]);
        Assert.Null(d["battery"]!["resistance_mohm"]);

        // An unknown chemistry is refused, not read as LiPo.
        foreach (var bad in new JsonNode[] { "nimh", 1 })
        {
            quad["battery"]!["chemistry"] = bad.DeepClone();
            Assert.False(view.Load(quad));
        }
    }

    [AvaloniaFact]
    public void PlanePropulsionAndMultirotorBodyDragSurviveRead()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        // A powered plane keeps [motor], [prop] and [battery]: the top speed and AIRSPEED_MAX use them.
        var plane = LoadTomlAsJson(root, Path.Combine(root, "examples", "plane.toml"));
        var quad = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad5.toml"));
        foreach (var k in new[] { "motor", "prop", "battery" })
            plane[k] = quad[k]!.DeepClone();
        Assert.True(view.Load(plane));
        var (d, error) = view.Read();
        Assert.Null(error);
        foreach (var k in new[] { "motor", "prop", "battery" })
            Assert.NotNull(d![k]);

        // A multirotor without wings keeps aero.body_drag_area_m2 (level speed and wind hold).
        quad["aero"] = new JsonObject { ["body_drag_area_m2"] = 0.04 };
        Assert.True(view.Load(quad));
        (d, error) = view.Read();
        Assert.Null(error);
        Assert.Equal(0.04, AsDouble(d!["aero"]!["body_drag_area_m2"]), 6);
    }

    [AvaloniaFact]
    public void MotorOnlyTailsitterDropsSurfacesAddedByAnotherVtolType()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "wing45.toml"))));
        view.vtolMode.SelectedIndex = 1;  // QuadPlane: adds a default control surface
        view.surfaceRows[0].SpanEnd.Text = "";  // an incomplete surface, hidden after the switch back
        view.vtolMode.SelectedIndex = 0;  // back to motor-only tailsitter
        var (d, error) = view.Read();
        Assert.Null(error);
        Assert.Null(d!["surfaces"]);
        Assert.Null(d["vtol"]);
        Assert.False(view.ModelOnlyBannerVisibleForTest);  // a motor-only tailsitter is flown in SITL
    }

    [AvaloniaTheory]
    [InlineData("plane.toml")]
    [InlineData("flying_wing.toml")]
    public void APlaneDoesNotShowTheModelOnlyBanner(string example)
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", example))));
        Assert.False(view.ModelOnlyBannerVisibleForTest);  // planes fly the SITL test flight
    }

    [AvaloniaFact]
    public void HiddenVtolFieldsDoNotStayAfterAVtolTypeChange()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "tiltrotor.toml"))));
        view.vtolMode.SelectedIndex = 1;  // QuadPlane: no tilt fields
        var (d, error) = view.Read();
        Assert.Null(error);
        Assert.Equal("quadplane", (string?)d!["vtol"]!["type"]);
        Assert.Null(d["vtol"]!["tilt_mask"]);
        Assert.Null(d["vtol"]!["tilt_max_deg"]);

        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "quadplane.toml"))));
        view.vtolMode.SelectedIndex = 3;  // surface tailsitter: no assist speed field
        (d, error) = view.Read();
        Assert.Null(error);
        Assert.Null(d!["vtol"]!["assist_speed_ms"]);
    }

    [AvaloniaFact]
    public void HelicopterWithoutFrameLoadsAsHelicopter()
    {
        var root = RepoRoot();
        var original = LoadTomlAsJson(root, Path.Combine(root, "examples", "heli500.toml"));
        original.Remove("frame");  // spec.py infers FRAME_CLASS 6 from [heli]
        var view = new MainView(autoCheck: false);
        Assert.True(view.Load(original));
        var (roundTripped, error) = view.Read();
        Assert.Null(error);
        Assert.NotNull(roundTripped!["heli"]);
        Assert.Equal(6, (int)AsDouble(roundTripped["frame"]!["class"]));
        Assert.True(view.DrawingVisibleForTest);  // a helicopter has a drawing too: the main rotor disc and the tail rotor
        Assert.Contains("Main rotor", view.DrawingTextsForTest);
        Assert.Contains("Tail rotor", view.DrawingTextsForTest);
    }

    [AvaloniaFact]
    public async Task ASelectedMotorDoesNotCrashTheDrawingWhenTheFrameBecomesAHelicopter()
    {
        var prevTuner = App.Tuner;
        App.Tuner = (name, _, _, _, _) => Task.FromResult(name != "check" ? """{"result":null,"error":"stub"}""" : """
            {"result":{"hover":[0.4,0.4],"thrust_to_weight":[2.5,2.5],"warnings":[],"estimated":{},"prop_m":0.254,"lua_mixer":false,"motors":[
                {"x":0.2,"y":0.2,"z":0.0,"spin":"ccw","axis":[0.0,0.0,-1.0],"number":1,"test_letter":"A"},
                {"x":-0.2,"y":-0.2,"z":0.0,"spin":"ccw","axis":[0.0,0.0,-1.0],"number":2,"test_letter":"C"}]}}
            """);
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        await view.InvokeCheckForTest();
        view.SelectMotorForTest(0);
        view.SetFrameByClassForTest(6);  // the rotor discs draw at once, before a new check
        Assert.Contains("Main rotor", view.DrawingTextsForTest);
    }

    [AvaloniaFact]
    public void MotorOverridePreserves3DAxisUntilEdited()
    {
        var input = JsonNode.Parse("""
        {
            "name": "cant3d",
            "frame": {"class": 1, "type": 1, "size_m": 0.5},
            "mass": {"min_kg": 1.2, "max_kg": 1.8},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4},
            "motors": [{"index": 1, "axis": [0.15, 0.25, -0.9565]}]
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(input));
        var (rt, err) = view.Read();
        Assert.Null(err);
        var ax = rt!["motors"]![0]!["axis"]!.AsArray();
        Assert.Equal(0.15, (double)ax[0]!, 4);
        Assert.Equal(0.25, (double)ax[1]!, 4);
        Assert.Equal(-0.9565, (double)ax[2]!, 4);
    }

    [AvaloniaFact]
    public void WingUnknownKeysArePreserved()
    {
        var input = JsonNode.Parse("""
        {
            "name": "wing_extra",
            "mass": {"min_kg": 1.5},
            "aero": {"cruise_ms": 18, "airspeed_min_ms": 11},
            "wings": [{
                "span_m": 1.4, "area_m2": 0.28, "incidence_deg": 2, "dihedral_deg": 5,
                "mass_kg": 0.35, "position_m": [0.02, 0, -0.01],
                "cl_alpha": 5.2, "sweep_deg": 18.0, "cm_delta": -0.35
            }],
            "surfaces": [{"type": "elevon", "wing": 0, "span_fraction": [0.2, 0.9], "chord_fraction": 0.25, "max_deg": 20, "tau_s": 0.04}]
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(input));
        var (rt, err) = view.Read();
        Assert.Null(err);
        var w = rt!["wings"]![0]!.AsObject();
        Assert.Equal(5.2, (double)w["cl_alpha"]!, 6);
        Assert.Equal(18.0, (double)w["sweep_deg"]!, 6);
        Assert.Equal(-0.35, (double)w["cm_delta"]!, 6);
        Assert.Equal(5.0, (double)w["dihedral_deg"]!, 6);
        Assert.Equal(11.0, (double)rt["aero"]!["airspeed_min_ms"]!, 6);
    }

    [AvaloniaFact]
    public void NumericFilterRespectsSelectedText()
    {
        // Replacing entire "-30" with "-" is allowed.
        Assert.True(UiTheme.AcceptNumericInput("-30", 0, 3, "-", NumericKind.SignedFloat));
        // Replacing "4.5" with "." is allowed.
        Assert.True(UiTheme.AcceptNumericInput("4.5", 0, 3, ".", NumericKind.UnsignedFloat));
        // Replacing just "." in "4.5" with "." is allowed.
        Assert.True(UiTheme.AcceptNumericInput("4.5", 1, 2, ".", NumericKind.UnsignedFloat));
        // Typing a second "." when none is selected is rejected.
        Assert.False(UiTheme.AcceptNumericInput("4.5", 3, 3, ".", NumericKind.UnsignedFloat));
        // Typing "-" in the middle is rejected.
        Assert.False(UiTheme.AcceptNumericInput("30", 1, 1, "-", NumericKind.SignedFloat));
        // Typing "-" when unsigned is rejected.
        Assert.False(UiTheme.AcceptNumericInput("30", 0, 2, "-", NumericKind.UnsignedFloat));
        // Typing "." when unsigned int is rejected.
        Assert.False(UiTheme.AcceptNumericInput("3", 1, 1, ".", NumericKind.UnsignedInt));
    }

    [AvaloniaFact]
    public void EditingMotorKvClearsHiddenMeasuredResistanceAndNoLoadCurrent()
    {
        var input = JsonNode.Parse("""
        {
            "name": "quad_hidden",
            "frame": {"class": 1, "type": 1, "size_m": 0.5},
            "mass": {"min_kg": 1.2, "max_kg": 1.8},
            "motor": {"kv": 920, "resistance_ohm": 0.117, "no_load_current_a": 0.5, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4}
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(input));
        view.SetFieldForTest("motor.kv", "700");
        var (rt, err) = view.Read();
        Assert.Null(err);
        var mot = rt!["motor"]!.AsObject();
        Assert.Equal(700.0, AsDouble(mot["kv"]), 6);
        Assert.Null(mot["resistance_ohm"]);
        Assert.Null(mot["no_load_current_a"]);
    }

    [AvaloniaFact]
    public void SwitchingToQuadPlaneAutoPopulatesValidSurfaces()
    {
        var root = RepoRoot();
        var input = JsonNode.Parse("""
        {
            "name": "quad_to_vtol",
            "frame": {"class": 1, "type": 1, "size_m": 0.6},
            "mass": {"min_kg": 1.6, "max_kg": 2.1},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4},
            "aero": {"cruise_ms": 18},
            "wings": [{"span_m": 1.4, "area_m2": 0.28, "incidence_deg": 2, "mass_kg": 0.3, "position_m": [-0.02, 0, 0]}]
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(input));
        view.SetVtolModeForTest("quadplane");
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.Equal("quadplane", (string?)rt!["vtol"]!["type"]);
        var surfs = Assert.IsType<JsonArray>(rt["surfaces"]);
        Assert.NotEmpty(surfs);
        ValidateWithPython(root, rt);
    }

    [AvaloniaFact]
    public void ClearingPayloadRemovesStaleMaxMass()
    {
        var input = JsonNode.Parse("""
        {
            "name": "payload_clear",
            "frame": {"class": 1, "type": 1, "size_m": 0.5},
            "mass": {"min_kg": 1.2, "max_kg": 2.0},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4}
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(input));
        view.SetFieldForTest("payload", "");
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.Null(rt!["mass"]!["max_kg"]);
        Assert.Equal(1.2, AsDouble(rt["mass"]!["min_kg"]), 6);
    }

    [AvaloniaFact]
    public void DualHeliAndNewSchemaFieldsRoundTripThroughUi()
    {
        var root = RepoRoot();
        var dualHeli = JsonNode.Parse("""
        {
            "name": "chinook_test",
            "frame": {"class": 11, "type": 0},
            "mass": {"min_kg": 4.5, "max_kg": 6.0},
            "heli": {
                "rotor_diameter_m": 1.1, "blades": 2, "head_rpm": 1400, "blade_chord_m": 0.048,
                "blade_mass_kg": 0.09, "cyclic_max_deg": 10, "collective_max_deg": 12,
                "servo_tau_s": 0.04, "rotor_height_m": 0.16, "tail_arm_m": 0.7,
                "dual_separation_m": 1.25, "head_type": "fbl"
            }
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(dualHeli));
        Assert.False(view.ModelOnlyBannerVisibleForTest);  // it has SITL flights
        view.SetFieldForTest("heli.dual_separation_m", "1350");
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.Equal(1.35, AsDouble(rt!["heli"]!["dual_separation_m"]), 6);
        ValidateWithPython(root, rt);

        var tilt = JsonNode.Parse("""
        {
            "name": "tilt_fields",
            "frame": {"class": 1, "type": 1, "size_m": 0.72},
            "mass": {"min_kg": 2.4, "max_kg": 2.9},
            "motor": {"kv": 620, "stator_diameter_mm": 28, "stator_height_mm": 10},
            "prop": {"diameter_in": 10, "pitch_in": 5.0, "blades": 2},
            "battery": {"cells": 6},
            "aero": {"cruise_ms": 18, "airspeed_min_ms": 12, "airspeed_max_ms": 28},
            "vtol": {"type": "tiltrotor", "tilt_mask": 5, "tilt_type": 2, "tilt_max_deg": 45, "tilt_rate_dps": 55, "tilt_yaw_angle_deg": 20},
            "wings": [
                {"span_m": 1.8, "area_m2": 0.42, "incidence_deg": 2, "sweep_deg": 12, "mass_kg": 0.45, "position_m": [0.02, 0, -0.02]},
                {"span_m": 0.55, "area_m2": 0.08, "incidence_deg": 0, "dihedral_deg": 35, "mass_kg": 0.08, "position_m": [-0.65, 0, -0.04]}
            ],
            "surfaces": [
                {"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.9], "chord_fraction": 0.25, "max_deg": 20, "tau_s": 0.04},
                {"type": "ruddervator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22, "tau_s": 0.04}
            ]
        }
        """)!.AsObject();
        Assert.True(view.Load(tilt));
        Assert.False(view.ModelOnlyBannerVisibleForTest);
        Assert.False(view.FastRateEnabledForTest);
        view.SetFieldForTest("aero.airspeed_max_ms", "30");
        view.SetFieldForTest("vtol.tilt_rate_dps", "65");
        var (rt2, err2) = view.Read();
        Assert.Null(err2);
        Assert.Equal(30.0, AsDouble(rt2!["aero"]!["airspeed_max_ms"]), 6);
        Assert.Equal(65.0, AsDouble(rt2["vtol"]!["tilt_rate_dps"]), 6);
        Assert.Equal(12.0, AsDouble(rt2["wings"]![0]!["sweep_deg"]), 6);
        ValidateWithPython(root, rt2);

        var fastQuad = JsonNode.Parse("""
        {
            "name": "fast_quad",
            "frame": {"class": 1, "type": 1, "size_m": 0.25},
            "mass": {"min_kg": 0.65, "max_kg": 0.75},
            "motor": {"kv": 2400, "stator_diameter_mm": 22, "stator_height_mm": 7},
            "prop": {"diameter_in": 5, "pitch_in": 4.3, "blades": 3},
            "battery": {"cells": 4},
            "controller": {"loop_hz": 1000, "fast_rate": true, "gyro_rate_hz": 2000}
        }
        """)!.AsObject();
        Assert.True(view.Load(fastQuad));
        Assert.True(view.FastRateEnabledForTest);
        Assert.True(view.FastRateCheckedForTest);
        view.SetFieldForTest("controller.gyro_rate_hz", "4000");
        var (rt3, err3) = view.Read();
        Assert.Null(err3);
        Assert.Equal(4000.0, AsDouble(rt3!["controller"]!["gyro_rate_hz"]), 6);
        ValidateWithPython(root, rt3);

        // Enabling wings on a fast-rate multirotor must disable/clear fast_rate.
        view.SetHasWingForTest(true);
        Assert.False(view.FastRateEnabledForTest);
        Assert.False(view.FastRateCheckedForTest);
        view.SetHasWingForTest(false);
        Assert.True(view.FastRateEnabledForTest);
        Assert.False(view.FastRateCheckedForTest);
        var (rt4, err4) = view.Read();
        Assert.Null(err4);
        Assert.Null(rt4!["controller"]?["fast_rate"]);
    }

    [AvaloniaFact]
    public void NegativeFrameIndexDoesNotThrowAndQuadIsNotModelOnly()
    {
        var quad = JsonNode.Parse("""
        {
            "name": "quad_safe",
            "frame": {"class": 1, "type": 1, "size_m": 0.5},
            "mass": {"min_kg": 1.1, "max_kg": 2.1},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4}
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(quad));
        Assert.False(view.ModelOnlyBannerVisibleForTest);
        view.SetFrameSelectedIndexForTest(-1);
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.NotNull(rt);
    }

    [AvaloniaFact]
    public void TheLogTabShowsTheMarginsTheGuardCutsAndTheProblems()
    {
        var view = new MainView(autoCheck: false);
        Assert.Contains(view.LogTextsForTest, t => t.StartsWith("Open a DataFlash log"));
        view.ShowLogForTest(JsonNode.Parse("""
            {"guard":[{"axis":"pitch","factor":0.65,"t":21.5,"why":"fast"}],"dmod":{"roll":0.42,"pitch":1.0},"surfaces":[],
             "axes":[{"axis":"roll","tracking":{"rate_error_rms_deg_s":2.5,"rate_target_rms_deg_s":30.1},"pm":41.2,"gm":null},
                     {"axis":"pitch","tracking":{"rate_error_rms_deg_s":3.0,"rate_target_rms_deg_s":28.0}},
                     {"axis":"yaw","problem":"the log has 2 chirps on yaw: use one chirp for each axis in a log"}]}
            """)!, "flight7.bin");
        var texts = view.LogTextsForTest;
        Assert.Contains("flight7.bin", texts);
        Assert.Contains("Pitch: gains cut to 65% at 21.5 s, a severe oscillation", texts);
        Assert.Contains("41.2°", texts);
        Assert.Contains("No crossing", texts);
        Assert.Contains("0.42", texts);
        Assert.Contains("Yaw: the log has 2 chirps on yaw: use one chirp for each axis in a log", texts);
        view.ToggleThemeForTest();  // the tab draws again in the other theme and keeps the log
        Assert.Contains("41.2°", view.LogTextsForTest);
        view.ShowLogForTest(JsonNode.Parse("""{"guard":[],"dmod":{"roll":0.31},"surfaces":[{"axis":"roll","pm":50,"gm":9}],"axes":[],"noise_text":["Motor lines: 80.1 Hz","Check first: the motors turn at 4800 RPM","Change: INS_HNTCH_FREQ 60 -> 80"]}""")!, "plane.bin");
        Assert.Equal(["Motor lines: 80.1 Hz", "Check first: the motors turn at 4800 RPM", "Change: INS_HNTCH_FREQ 60 -> 80"], view.LogTextsForTest[^3..]);  // the condition before the change
        Assert.Contains("0.31", view.LogTextsForTest);  // a Plane log with chirps on the surfaces only: no tracking rows
        Assert.DoesNotContain("Failed transitions", view.LogTextsForTest);
        view.ShowLogForTest(JsonNode.Parse("""{"guard":[],"dmod":{},"transitions":[{"t":20,"seconds":10,"airspeed":13.2,"ground_speed":15.8,"why":"The airspeed reached 13.2 m/s."}],"surfaces":[],"axes":[]}""")!, "vtol.bin");
        Assert.Contains("At 20.0 s, after 10.0 s: The airspeed reached 13.2 m/s.", view.LogTextsForTest);
        view.ShowLogForTest(JsonNode.Parse("""{"guard":[],"dmod":{},"surfaces":[],"axes":[{"axis":"roll"},{"axis":"pitch"}],"calibration":{"flown":[{"axis":"roll","pm":[3.4,27.2],"gm":[0.4,4.3],"verdict":"high"},{"axis":"yaw","pm":[1,2],"gm":[1,2],"verdict":"unknown"},{"axis":"pitch","pm":[47.0,56.0],"gm":[9.0,12.0],"verdict":"good"}]}}""")!, "hover.bin");
        foreach (var text in new[] { "3 to 27°", "0.4 to 4.3 dB", "Too high", "47 to 56°", "Good", "These gains do not fit the vehicle. Make a new tune." }) Assert.Contains(text, view.LogTextsForTest);
        view.ShowLogForTest(JsonNode.Parse("""{"guard":[],"dmod":{},"surfaces":[],"axes":[{"axis":"roll"}],"calibration":{"flown":[{"axis":"roll","pm":[1,2],"gm":[1,2],"verdict":"unknown","source":"parameters"}]}}""")!, "wind.bin");
        foreach (var text in new[] { "Cannot tell", "–" }) Assert.Contains(text, view.LogTextsForTest);
        Assert.Contains(view.LogTextsForTest, t => t.Contains("Fly again in calm air.") && t.Contains("those of its parameters"));
        view.ShowLogForTest(JsonNode.Parse("""{"guard":[],"dmod":{},"surfaces":[],"axes":[{"axis":"roll"}],"calibration_problem":"the hover throttle in the log does not agree with the specification"}""")!, "other.bin");
        Assert.Contains("Not measured: the hover throttle in the log does not agree with the specification.", view.LogTextsForTest);
        view.ShowLogForTest(null, "bad.bin", "The log has no RATE messages");
        Assert.Contains("The log has no RATE messages", view.LogTextsForTest);
        Assert.DoesNotContain("41.2°", view.LogTextsForTest);
    }

    [AvaloniaFact]
    public async Task PlaneHudHasNoHoverAndAFailedDisturbanceCheckWarns()
    {
        var root = RepoRoot();
        var prevTuner = App.Tuner;
        var disturbance = "";
        var phase = "[52,51,50]";
        var factor = "1.0";
        App.Tuner = (name, _, _, _, _) => Task.FromResult(name switch
        {
            // a rotorless plane: physics.py returns placeholder hover values that the HUD must not show
            "check" => """{"result":{"hover":[0.35,0.35],"thrust_to_weight":[2.0,2.0],"warnings":[],"estimated":{},"prop_m":0.0,"lua_mixer":false,"motors":[],"figures":[{"label":"Stall speed","value":"9.5 m/s","note":"Full payload"}]}}""",
            "tune" => "{\"result\":{\"phase_margin\":" + phase + ",\"gain_margin\":[8.5,8.2,7.9],\"factor\":" + factor + ",\"maiden\":false,\"lua_mixer\":true,\"prop_m\":0.254,\"motors\":[],"
                      + "\"files\":{\"ardumorph.param\":\"Q_ENABLE,1\\n\",\"ardumorph.lua\":\"--\",\"report.md\":\"# Report\"},"
                      + "\"cross_phase_margin\":[30,31,32],\"cross_gain_margin\":[6,6,7],\"stall_phase_margin\":[35,40,45],\"stall_gain_margin\":[9,9,9],"
                      + "\"gains\":[{\"label\":\"Hover\",\"axes\":[{\"axis\":\"Roll\",\"P\":0.1,\"I\":0.1,\"D\":0.004,\"FF\":0,\"angle_P\":6}]},{\"label\":\"14 m/s\",\"axes\":[]}],"
                      + "\"response\":{\"t\":[0,0.6,1.2],\"axes\":{\"Roll\":{\"target\":[0,1,1],\"angle\":[0,0.9,1]}}}" + disturbance + "}}",
            _ => """{"result":null,"error":"stub"}""",
        });
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "plane.toml"))));
        await view.InvokeCheckForTest();
        Assert.StartsWith("Vehicle Fixed-wing plane", view.HudTextForTest);
        Assert.Contains("Stall speed 9.5 m/s", view.HudTextForTest);
        Assert.DoesNotContain("Hover", view.HudTextForTest);
        Assert.False(view.DrawingVisibleForTest);

        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "wing45.toml"))));
        Assert.True(view.DrawingVisibleForTest);
        await view.InvokeTuneForTest();
        Assert.False(view.MarginWarnForTest);
        Assert.True(view.ExportIsPrimaryForTest);
        Assert.Contains("All safety checks pass", view.TuneTextsForTest);
        Assert.True(view.TuneTabSelectedForTest);
        Assert.Equal("Tune again", view.TuneButtonTextForTest);  // Export is the primary step now
        Assert.Equal(2, view.ChartLinesForTest);
        Assert.Contains("Phase margin: 50° (min 45°)", view.SafetyTextForTest);
        Assert.Contains("Phase margin, any mass 1.6–2.1 kg: 30° (min 25°)", view.SafetyTextForTest);
        Assert.Contains("Phase margin through the stall: 35° (min 25°)", view.SafetyTextForTest);
        Assert.Contains("0.1000", view.TuneTextsForTest);  // roll P at the hover point
        Assert.Contains(view.TuneTextsForTest, t => t.StartsWith("Remove propellers.", StringComparison.Ordinal));
        view.SelectGainPointForTest(1);  // the 14 m/s point has no rows in the stub
        Assert.DoesNotContain("0.1000", view.TuneTextsForTest);
        view.ToggleReportForTest();
        Assert.Contains("# Report", view.TuneTextsForTest);
        view.ToggleReportForTest();
        Assert.DoesNotContain("disturbance", view.ResultTextForTest);

        disturbance = ",\"disturbance\":{\"ok\":true,\"error\":2.1,\"limit\":2.2,\"dash\":3.0,\"dash_limit\":6.0,\"ground\":false}";
        await view.InvokeTuneForTest();
        Assert.Contains("All safety checks pass", view.TuneTextsForTest);
        Assert.Contains("1 check within 10% of its limit", view.TuneTextsForTest);  // 2.1 of 2.2: within Near
        Assert.True(view.ExportIsPrimaryForTest);

        disturbance = ",\"disturbance\":{\"error\":4.0,\"limit\":2.2,\"dash\":3.0,\"dash_limit\":6.0,\"ground\":false}";
        await view.InvokeTuneForTest();
        Assert.True(view.MarginWarnForTest);
        Assert.False(view.ExportIsPrimaryForTest);  // the export stays, without the primary look
        Assert.Contains("Attitude error, large disturbance: 4.0° (max 2.2°)", view.SafetyTextForTest);
        Assert.Contains("fails the large-disturbance check (attitude error 4.0° of 2.2°", view.ResultTextForTest);

        disturbance = ",\"disturbance\":{\"ok\":false,\"error\":4.0,\"limit\":2.2,\"dash\":3.0,\"dash_limit\":6.0,\"ground\":true}";
        await view.InvokeTuneForTest();
        Assert.Contains("Large disturbance: ground (touches the ground)", view.SafetyTextForTest);
        Assert.Contains("touches the ground. Do not fly it", view.ResultTextForTest);
        Assert.DoesNotContain("ready", view.ResultTextForTest);
        Assert.Contains("ArduPlane 4.7 tune fails the large-disturbance check", view.TuneTextsForTest);

        // an own margin under its limit: the badge, the headline and the export agree
        (disturbance, phase) = ("", "[40,51,50]");
        await view.InvokeTuneForTest();
        Assert.Contains("1 safety check fails", view.TuneTextsForTest);
        Assert.Contains("Tune fails a safety check", view.TuneTextsForTest);
        Assert.DoesNotContain(view.TuneTextsForTest, t => t.Contains("ready", StringComparison.Ordinal));
        Assert.False(view.ExportIsPrimaryForTest);

        // a failing value just under the limit rounds down, never up to the limit
        phase = "[44.7,51,50]";
        await view.InvokeTuneForTest();
        Assert.Contains("Phase margin: 44° (min 45°)", view.SafetyTextForTest);
        Assert.Contains("1 safety check fails", view.TuneTextsForTest);

        // a factor below 1 without Gentle first flight: the airframe is outside the training range, not a first-flight tune
        (phase, factor) = ("[52,51,50]", "0.85");
        view.SetFirstFlightForTest(false);
        await view.InvokeTuneForTest();
        Assert.Contains("ArduPlane 4.7 reduced tune at 85% hover bandwidth", view.TuneTextsForTest);
        view.SetFirstFlightForTest(true);
        await view.InvokeTuneForTest();
        Assert.Contains("ArduPlane 4.7 first-flight tune at 85% hover bandwidth", view.TuneTextsForTest);
    }

    [AvaloniaFact]
    public async Task ATuneOfTheOldOptionsOrTheOldAirframeCannotBeUploaded()
    {
        var root = RepoRoot();
        var prevTuner = App.Tuner;
        MainView? view = null;
        Action during = () => { };
        App.Tuner = (name, _, _, _, _) =>
        {
            during();
            return Task.FromResult(name == "upload" ? """{"result":{"set":0,"script":null,"warnings":[],"vehicle":"a1","changes":[]}}""" : """{"result":null,"error":"stub"}""");
        };
        view = new MainView(autoCheck: false);
        try
        {
            Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"))));
            var files = JsonNode.Parse("""{"ardumorph.param":"ATC_RAT_RLL_P,0.1\n"}""")!.AsObject();
            during = () => view.SetFieldForTest("mass.min_kg", "1.7");  // the parameter list of the vehicle takes some seconds
            await view.InvokeCompareForTest("COM3", files);
            Assert.Null(view.UploadButtonForTest);
            Assert.Contains("changed during the comparison", view.ResultTextForTest);
            during = () => view.SetFirstFlightForTest(!view.FirstFlightCheckedForTest);
            await view.InvokeTuneForTest();
            Assert.Contains("Tune options changed during tuning", view.ResultTextForTest);
            during = () => { };
            await view.InvokeCompareForTest("COM3", files);
            Assert.Equal("Upload to COM3", view.UploadButtonForTest);
        }
        finally
        {
            App.Tuner = prevTuner;
            view.StopTimers();
        }
    }

    [AvaloniaFact]
    public async Task AnEditDuringATuneLeavesTheMessageInView()
    {
        var root = RepoRoot();
        var prevTuner = App.Tuner;
        MainView? view = null;
        App.Tuner = (name, _, _, _, _) =>
        {
            if (name == "tune") view!.SetFieldForTest("mass.min_kg", "1.7");  // the user edits while the tune runs
            return Task.FromResult("""{"result":null,"error":"stub"}""");
        };
        view = new MainView(autoCheck: false);
        try
        {
            Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"))));
            await view.InvokeTuneForTest();
            Assert.True(view.OutputDrawerVisibleForTest);
            Assert.Contains("Airframe changed during tuning", view.ResultTextForTest);
        }
        finally
        {
            App.Tuner = prevTuner;
            view.StopTimers();
        }
    }

    [AvaloniaFact]
    public async Task AStepImportKeepsAnEditAndTheFileOfTheVehicle()
    {
        var root = RepoRoot();
        var prevTuner = App.Tuner;
        MainView? view = null;
        var spec = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"));
        var (edit, files) = (false, new List<string>());
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name is not ("step" or "gazebo")) return Task.FromResult("""{"result":null,"error":"stub"}""");
            files.Add($"{name} {(string?)JsonNode.Parse(args)![name == "step" ? 1 : 2]}");
            if (edit) view!.SetFieldForTest("mass.min_kg", "1.7");  // the user edits while the file is read
            if (args.Contains("bad.step")) return Task.FromResult("""{"result":null,"error":"no part has a propeller in its name"}""");
            return Task.FromResult($$"""{"result":{{(name == "gazebo" ? "\"written\"" : $$"""{"spec":{{spec.ToJsonString()}},"front_deg":90,"text":"read"}""")}},"error":null}""");
        };
        view = new MainView(autoCheck: false);
        using var _ = Stopping(view, prevTuner);
        Assert.True(view.Load(spec.DeepClone().AsObject()));
        await view.ReadStep("good.step", null);
        await view.ReadStep("bad.step", null);  // the vehicle on the screen is still that of good.step
        await view.WriteGazebo("folder");
        Assert.Equal(["step good.step", "step bad.step", "gazebo good.step"], files);

        edit = true;
        await view.ReadStep("good.step", null);
        Assert.Equal(1.7, AsDouble(view.Read().Spec!["mass"]!["min_kg"]), 6);
    }

    [AvaloniaFact]
    public async Task TheNoseTurnsAfterAStepImportThatFailed()
    {
        var root = RepoRoot();
        var prevTuner = App.Tuner;
        var spec = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"));
        var asked = new List<string>();
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name is not ("step" or "gazebo")) return Task.FromResult("""{"result":null,"error":"stub"}""");
            var a = JsonNode.Parse(args)!;
            asked.Add(name == "gazebo" ? $"gazebo {(string?)a[2]} {(double)a[3]!}" : $"{(string?)a[1]} {(double?)a[2]}");
            if (name == "gazebo") return Task.FromResult("""{"result":"written","error":null}""");
            if (args.Contains("plane.step") && (double?)a[2] is not 270) return Task.FromResult("""{"result":null,"error":"no wing was found"}""");
            return Task.FromResult($$"""{"result":{"spec":{{spec.ToJsonString()}},"front_deg":{{(double?)a[2] ?? 90}},"text":"read"},"error":null}""");
        };
        var view = new MainView(autoCheck: false);
        using var _ = Stopping(view, prevTuner);
        Assert.True(view.Load(spec.DeepClone().AsObject()));
        Assert.False(view.TurnNoseForTest.IsVisible);
        await view.ReadStep("good.step", null);
        await view.ReadStep("plane.step", null);
        for (var press = 0; press < 2; press++)
        {
            Assert.True(view.TurnNoseForTest.IsVisible);
            view.TurnNoseForTest.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        }
        await view.WriteGazebo("folder");  // the vehicle on the screen is still that of good.step
        view.TurnNoseForTest.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
        await view.WriteGazebo("folder");
        Assert.Equal(["good.step ", "plane.step ", "plane.step 90", "plane.step 180", "gazebo good.step 90", "plane.step 270", "gazebo plane.step 270"], asked);
    }

    [AvaloniaFact]
    public void AHelicopterCalibrationGivesTheFinalTuneAndAnEditClearsIt()
    {
        // calibrate.py writes the inertia only for a helicopter (no motor.tau_s). Before, the app kept "First-flight tune".
        var view = new MainView(autoCheck: false);
        view.SetFrameByClassForTest(6);
        var spec = JsonNode.Parse("""
            {"name": "heli500", "frame": {"class": 6, "type": 0}, "mass": {"min_kg": 2.2, "max_kg": 2.8, "inertia_kgm2": [0.05, 0.12, 0.1]},
             "heli": {"rotor_diameter_m": 0.97, "blades": 2, "blade_chord_m": 0.042, "blade_mass_kg": 0.065, "head_rpm": 2200,
                      "cyclic_max_deg": 9, "collective_max_deg": 12, "servo_tau_s": 0.03, "rotor_height_m": 0.14, "tail_arm_m": 0.62}}
            """)!;
        view.ApplyCalibrationForTest(JsonNode.Parse($$"""{"spec": {{spec.ToJsonString()}}, "hover": [0.4, 0.41], "response": [1.1, 0.9, 1.0], "motor_lag": 1.0, "warnings": []}""")!);
        Assert.False(view.FirstFlightCheckedForTest);
        Assert.Equal("Final tune", view.TuneButtonTextForTest);
        view.SetFieldForTest("mass.min_kg", "2.3");
        Assert.True(view.FirstFlightCheckedForTest);  // the measured inertia is for the old airframe
    }

    [AvaloniaFact]
    public async Task AMotorFromTheCatalogFillsTheMotorAndShowsItsSource()
    {
        var prevTuner = App.Tuner;
        JsonObject? checkedSpec = null;
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name == "motors")
                return Task.FromResult("""{"result":[{"name":"Maker M2212 920KV","kv":920,"stator_diameter_mm":22,"stator_height_mm":12,"resistance_ohm":0.1,"no_load_current_a":0.4,"mass_kg":0.056,"cells_min":3,"cells_max":3,"source":"https://example.com/m2212","notes":"mass with wires"},{"name":"Maker M50 34KV","kv":34,"stator_diameter_mm":169,"stator_height_mm":35,"cells_min":24,"cells_max":24,"source":"https://example.com/m50"}]}""");
            if (name == "check") checkedSpec = JsonNode.Parse(args)!.AsArray()[0]!.AsObject();
            return Task.FromResult("""{"result":null,"error":"stub"}""");
        };
        var view = new MainView(autoCheck: false);
        try
        {
            await view.PickMotorForTest(0);
            Assert.Equal(["Maker M2212 920KV", "Maker M50 34KV"], view.CatalogNamesForTest);
            Assert.Contains("Values from https://example.com/m2212", view.ResultTextForTest);
            Assert.Contains("the maker gives 3 to 3 cells for this motor; the battery has 4", view.ResultTextForTest);  // the quad10 preset has 4S
            await view.InvokeCheckForTest();
            Assert.Equal(920, (double)checkedSpec!["motor"]!["kv"]!);
            Assert.Equal(0.1, (double)checkedSpec["motor"]!["resistance_ohm"]!);
            Assert.Equal(12, (double)checkedSpec["motor"]!["stator_height_mm"]!);
            await view.PickMotorForTest(1);
            Assert.Contains("This motor needs 24 cells. ArduMorph tunes a vehicle with 14 cells at most.", view.ResultTextForTest);
        }
        finally
        {
            App.Tuner = prevTuner;
        }
    }

    [AvaloniaFact]
    public async Task APropellerAndABatteryFromTheCatalogFillTheirTables()
    {
        var prevTuner = App.Tuner;
        JsonObject? checkedSpec = null;
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name == "parts")
                return Task.FromResult((string)JsonNode.Parse(args)!.AsArray()[0]! == "props"
                    ? """{"result":[{"name":"Maker 5x4.3x3","diameter_in":5,"pitch_in":4.3,"blades":3,"mass_kg":0.004,"source":"https://example.com/p"}]}"""
                    : """{"result":[{"name":"Maker 6S 1300","chemistry":"lihv","cells":6,"capacity_mah":1300,"c_rating":100,"mass_kg":0.21,"size_m":[0.08,0.035,0.04],"source":"https://example.com/b"}]}""");
            if (name == "check") checkedSpec = JsonNode.Parse(args)!.AsArray()[0]!.AsObject();
            return Task.FromResult("""{"result":null,"error":"stub"}""");
        };
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        var root = RepoRoot();
        var quad = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"));
        quad["battery"]!["cell_v_min"] = 3.5;  // a LiPo landing voltage: the LiHV pack takes the voltages of its chemistry
        quad["prop"]!["thrust_max_n"] = 9.0;  // measured with the old propeller
        quad["motor"]!["tau_s"] = 0.04;  // the flight-log calibration of the old parts
        quad["mass"]!["inertia_kgm2"] = new JsonArray(0.02, 0.02, 0.04);
        Assert.True(view.Load(quad));
        await view.PickPartForTest(false, 0);
        Assert.Contains("Values from https://example.com/p", view.ResultTextForTest);
        await view.PickPartForTest(true, 0);
        await view.InvokeCheckForTest();
        var p = checkedSpec!["prop"]!;
        Assert.Equal(4.3, AsDouble(p["pitch_in"]), 6);
        Assert.Equal(3, AsDouble(p["blades"]), 6);
        Assert.Null(p["thrust_max_n"]);
        var b = checkedSpec["battery"]!;
        Assert.Equal("lihv", (string?)b["chemistry"]);
        Assert.Equal(6, AsDouble(b["cells"]), 6);
        Assert.Equal(1300, AsDouble(b["capacity_mah"]), 6);
        Assert.Null(b["cell_v_min"]);
        Assert.NotNull(b["position_m"]);  // the rest of the table stays
        Assert.Null(checkedSpec["motor"]!["tau_s"]);
        Assert.Null(checkedSpec["mass"]!["inertia_kgm2"]);
        Assert.Contains("creativecommons.org/licenses/by/4.0", view.ResultTextForTest);

        // the catalog pack size goes when the pack changes by hand
        await view.PickPartForTest(true, 0);
        view.SetFieldForTest("battery.mass_kg", "500");
        var (d, _) = view.Read();
        Assert.Null(d!["battery"]!["size_m"]);

        // also after another catalog pick or a capacity edit has cleared the battery selection
        await view.PickPartForTest(true, 0);
        await view.PickPartForTest(false, 0);
        view.SetFieldForTest("battery.cells", "3");
        (d, _) = view.Read();
        Assert.Null(d!["battery"]!["size_m"]);
    }

    [AvaloniaFact]
    public async Task UploadSendsTheFilesAndTheDeviceAndShowsTheResult()
    {
        var prevTuner = App.Tuner;
        JsonArray? sent = null;
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name != "upload") return Task.FromResult("""{"result":null,"error":"stub"}""");
            sent = JsonNode.Parse(args)!.AsArray();
            return Task.FromResult((string)sent[1]! == "COM9"
                ? """{"error":"No heartbeat from COM9"}"""
                : """{"result":{"set":46,"script":"/APM/scripts/ardumorph.lua"}}""");
        };
        var view = new MainView(autoCheck: false);
        try
        {
            var files = JsonNode.Parse("""{"ardumorph.param":"ATC_RAT_RLL_P,0.1\n","ardumorph.lua":"-- x"}""")!.AsObject();
            await view.InvokeUploadForTest("COM3", files);
            Assert.Equal("COM3", (string)sent![1]!);
            Assert.Equal("-- x", (string)sent[0]!["ardumorph.lua"]!);
            Assert.Contains("Uploaded 46 parameters and /APM/scripts/ardumorph.lua to COM3", view.ResultTextForTest);
            await view.InvokeUploadForTest("COM9", files);
            Assert.Contains("Upload to COM9 failed: No heartbeat from COM9", view.ResultTextForTest);
        }
        finally
        {
            App.Tuner = prevTuner;
        }
    }

    [AvaloniaFact]
    public async Task TheUploadShowsTheChangesFirstAndSetsNothingBeforeTheConfirmation()
    {
        var prevTuner = App.Tuner;
        var dry = new List<bool>();
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name != "upload") return Task.FromResult("""{"error":"stub"}""");
            var sent = JsonNode.Parse(args)!.AsArray();
            dry.Add(sent.Count > 2 && (bool)sent[2]!);
            if (!dry[^1]) Assert.Equal("a1", (string)sent[3]!);  // the board of the comparison
            if ((string)sent[1]! == "COM9") return Task.FromResult("""{"error":"the vehicle did not send its full parameter list"}""");
            return Task.FromResult(dry[^1]
                ? """{"result":{"set":0,"script":"ardumorph.lua","backup":"C:/b.param","warnings":["BATT_MONITOR is 0"],"vehicle":"a1","changes":[["ATC_RAT_RLL_P",0.13500000536441803,0.1],["AMRF_ENABLE",null,1]]}}"""
                : """{"result":{"set":46,"script":"/APM/scripts/ardumorph.lua"}}""");
        };
        var view = new MainView(autoCheck: false);
        try
        {
            var files = JsonNode.Parse("""{"ardumorph.param":"ATC_RAT_RLL_P,0.1\n"}""")!.AsObject();
            await view.InvokeCompareForTest("COM3", files);
            Assert.Equal([true], dry);
            Assert.Contains("ATC_RAT_RLL_P: 0.135 → 0.1", view.ResultTextForTest);
            Assert.Contains("AMRF_ENABLE: 1 (new)", view.ResultTextForTest);
            Assert.Contains("It also writes ardumorph.lua", view.ResultTextForTest);
            Assert.Contains("Warning: BATT_MONITOR is 0", view.ResultTextForTest);
            Assert.Equal("Upload to COM3", view.UploadButtonForTest);
            await view.ConfirmUploadForTest();
            Assert.Equal([true, false], dry);
            Assert.Contains("Uploaded 46 parameters", view.ResultTextForTest);
            Assert.Null(view.UploadButtonForTest);
            await view.InvokeCompareForTest("COM9", files);  // a weak radio link: an upload would stop at the same place
            Assert.Contains("No comparison with COM9", view.ResultTextForTest);
            Assert.Null(view.UploadButtonForTest);
        }
        finally
        {
            App.Tuner = prevTuner;
        }
    }

    [AvaloniaFact]
    public async Task TheUndoTellsWhenThereIsNoneAndAStoppedUploadTellsWhatTheVehicleHas()
    {
        var prevTuner = App.Tuner;
        var calls = new List<string>();
        var undo = """{"result":null}""";
        App.Tuner = (name, args, _, _, _) =>
        {
            calls.Add(name);
            if (name == "undo") return Task.FromResult(undo);
            return Task.FromResult(args.EndsWith("true]", StringComparison.Ordinal)
                ? """{"result":{"set":0,"script":"ardumorph.lua","removed":null,"backup":"b","undo":null,"warnings":[],"changes":[]}}"""
                : """{"error":"Stopped."}""");
        };
        var view = new MainView(autoCheck: false);
        try
        {
            await view.InvokeUndoForTest("COM3");
            Assert.Equal(["undo"], calls);  // no comparison
            Assert.Contains("There is no upload to undo", view.ResultTextForTest);
            Assert.Null(view.UploadButtonForTest);
            undo = """{"result":{"when":"2026-12-22 08:38","folder":"C:/undo_1"}}""";
            await view.InvokeUndoForTest("COM3");
            Assert.Contains("COM3 already has all the parameters from before the upload of 2026-12-22 08:38.", view.ResultTextForTest);
            Assert.Contains("It also writes the old ardumorph.lua.", view.ResultTextForTest);
            await view.ConfirmUploadForTest();
            Assert.Contains("The undo on COM3 failed: Stopped.", view.ResultTextForTest);
            Assert.Contains("can have new parameters with the old ardumorph.lua: do not fly it", view.ResultTextForTest);  // the process is gone: only the app can tell it
            await view.InvokeUploadForTest("COM3", new JsonObject());
            Assert.Contains("Nothing was set.", view.ResultTextForTest);  // the newest undo folder is of an upload before this one: it is good
            Assert.DoesNotContain("Undo the last upload", view.ResultTextForTest);
            Assert.DoesNotContain("do not fly", view.ResultTextForTest);
            undo = """{"result":{"when":"2999-12-22 08:38:01","folder":"C:/undo_2"}}""";
            await view.InvokeUploadForTest("COM3", new JsonObject());
            Assert.Contains("do not fly it", view.ResultTextForTest);
            Assert.Contains("Upload again, or open the arrow menu of Export tune… and click Undo the last upload.", view.ResultTextForTest);
        }
        finally
        {
            App.Tuner = prevTuner;
        }
    }

    [AvaloniaFact]
    public async Task AFrameSwitchToAHeliVaneTiltOrPlaneFrameLoadsAStarterThatChecks()
    {
        // Before, the quad values stayed and the helicopter fields were empty: "KeyError: 'rotor_diameter_m'".
        var prevTuner = App.Tuner;
        JsonObject? sent = null;
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name == "check") sent = JsonNode.Parse(args)!.AsArray()[0]!.AsObject();
            return Task.FromResult("""{"result":null,"error":"stub"}""");
        };
        var view = new MainView(autoCheck: false);
        try
        {
            foreach (var (cls, key) in new[] { (6, "heli"), (11, "heli"), (8, "vanes"), (9, "vanes"), (10, "tilt"), (-2, "surfaces") })
            {
                view.SetFrameByClassForTest(1, 1);
                view.SetFrameByClassForTest(cls);
                sent = null;
                await view.InvokeCheckForTest();
                Assert.NotNull(sent);
                Assert.NotNull(sent![key]);
                Assert.Null(sent["prop"]?["diameter_in"] is JsonValue v && cls == 6 ? v : null);  // no quad propeller on the helicopter
                if (cls == 11) Assert.NotNull(sent["heli"]!["dual_separation_m"]);  // before, the tandem fields stayed empty
            }
        }
        finally
        {
            App.Tuner = prevTuner;
        }
    }

    [AvaloniaFact]
    public async Task SportShowsForACalibratedMultirotorAndSendsTheProfile()
    {
        var prevTuner = App.Tuner;
        string? profile = null;
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name != "tune") return Task.FromResult("""{"result":null,"error":"stub"}""");
            profile = (string?)JsonNode.Parse(args)!.AsArray()[3];
            return Task.FromResult("""
                {"result":{"phase_margin":[40,41,42],"gain_margin":[5.0,5.2,5.4],"limits":[35,4.5],"factor":1.0,"maiden":false,"lua_mixer":false,"prop_m":0.254,"motors":[],"files":{"ardumorph.param":"FRAME_CLASS,1\n","report.md":"# Report"}}}
                """);
        };
        var view = new MainView(autoCheck: false);
        try
        {
            var quad = JsonNode.Parse("""
            {"name": "sport_ui", "frame": {"class": 1, "type": 1}, "mass": {"min_kg": 1.1, "max_kg": 2.1},
             "battery": {"cells": 4, "mass_kg": 0.47}, "prop": {"diameter_in": 10, "pitch_in": 4.5}, "motor": {"kv": 920}}
            """)!.AsObject();
            Assert.True(view.Load(quad));
            Assert.False(view.SportVisibleForTest);  // not calibrated
            quad["motor"]!["tau_s"] = 0.04;  // the three values of a calibration: predict refuses sport without one of them
            quad["prop"]!["thrust_max_n"] = 11.0;
            quad["mass"]!["inertia_kgm2"] = new JsonArray(0.02, 0.02, 0.04);
            Assert.True(view.Load(quad));
            Assert.True(view.SportVisibleForTest);
            view.SetSportForTest(true);
            Assert.False(view.FirstFlightCheckedForTest);
            Assert.Equal("Sport tune", view.TuneButtonTextForTest);
            await view.InvokeTuneForTest();
            Assert.Equal("sport", profile);
            Assert.Contains("Phase margin: 40° (min 35°)", view.SafetyTextForTest);  // the sport floor, not 45 deg
            Assert.Contains("Gain margin: 5.0 dB (min 4.5 dB)", view.SafetyTextForTest);
            view.SetFirstFlightForTest(true);
            Assert.Equal("First-flight tune", view.TuneButtonTextForTest);  // the sport tune is gone: it is not what the options say
            await view.InvokeTuneForTest();
            Assert.Equal("standard", profile);
            view.SetFrameByClassForTest(6);
            Assert.False(view.SportVisibleForTest);  // helicopter
        }
        finally
        {
            App.Tuner = prevTuner;
        }
    }

    [AvaloniaFact]
    public async Task FirstFlightToggleAndCalibrateGatingWorkAcrossVehicleClasses()
    {
        var prevTuner = App.Tuner;
        bool? receivedFirstFlight = null;
        App.Tuner = (name, args, _, _, _) =>
        {
            if (name == "tune")
            {
                var arr = JsonNode.Parse(args)!.AsArray();
                receivedFirstFlight = (bool)arr[1]!;
                return Task.FromResult("""
                {"result":{"phase_margin":[52,51,50],"gain_margin":[8.5,8.2,7.9],"factor":1.0,"maiden":false,"lua_mixer":false,"prop_m":1.0,"motors":[],"files":{"ardumorph.param":"FRAME_CLASS,6\n","report.md":"# Report"}}}
                """);
            }
            return Task.FromResult("""{"result":null,"error":"stub"}""");
        };

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        var heli = JsonNode.Parse("""
        {
            "name": "heli_ui",
            "frame": {"class": 6, "type": 0},
            "mass": {"min_kg": 2.4, "max_kg": 3.0},
            "heli": {
                "rotor_diameter_m": 1.1, "blades": 2, "head_rpm": 1600, "blade_chord_m": 0.045,
                "blade_mass_kg": 0.08, "cyclic_max_deg": 10, "collective_max_deg": 12,
                "servo_tau_s": 0.04, "rotor_height_m": 0.14, "tail_arm_m": 0.65
            }
        }
        """)!.AsObject();
        Assert.True(view.Load(heli));
        Assert.True(view.CalibrateEnabledForTest);  // calibrate.py supports helicopter hover logs
        Assert.False(view.FastRateEnabledForTest);  // arducopter-heli has no FSTRATE_* parameters
        Assert.True(view.FirstFlightCheckedForTest);
        Assert.Equal("First-flight tune", view.TuneButtonTextForTest);

        // Unchecking First-flight margin allows full-bandwidth tune on helicopters & planes.
        view.SetFirstFlightForTest(false);
        Assert.Equal("Final tune", view.TuneButtonTextForTest);
        await view.InvokeTuneForTest();
        Assert.Equal(false, receivedFirstFlight);
        Assert.Contains("Flash ArduCopter-Heli 4.7", view.ResultTextForTest);
        Assert.Contains("swashplate", view.ResultTextForTest);
        Assert.DoesNotContain("Motor Test", view.ResultTextForTest);
        Assert.DoesNotContain("click Calibrate from log", view.ResultTextForTest);

        // Fixed-Wing Plane disables Calibrate from log, disables fast_rate, and locks hasWing checked.
        view.SetFrameByClassForTest(-2);
        Assert.False(view.CalibrateEnabledForTest);
        Assert.False(view.FastRateEnabledForTest);
        Assert.False(view.HasWingEnabledForTest);

        // SingleCopter, CoaxCopter, Bicopter, tandem helicopter, Tricopter and Quad X enable Calibrate from log.
        foreach (var cls in new[] { 8, 9, 10, 11 })
        {
            view.SetFrameByClassForTest(cls);
            Assert.True(view.CalibrateEnabledForTest);
            Assert.Equal(cls == 10, view.HasWingEnabledForTest);
        }
        view.SetFrameByClassForTest(7);
        Assert.True(view.CalibrateEnabledForTest);
        view.SetFrameByClassForTest(1, 1);
        Assert.True(view.CalibrateEnabledForTest);
    }

    [Fact]
    public void TheMenuListsComeFromTheWarmWorker()
    {
        // The upload menu (ports) and the motor list (motors) open on a click. Before, each started a new Python process.
        foreach (var name in new[] { "check", "read", "write", "ports", "motors", "parts" })
            Assert.True(DesktopTuner.UsesWorker(name, null));
        Assert.False(DesktopTuner.UsesWorker("tune", null));
        Assert.False(DesktopTuner.UsesWorker("check", [1]));
    }

    [AvaloniaFact]
    public void ACatalogMotorClearsTheFlightLogCalibration()
    {
        // The calibration (thrust, motor lag, torque scale, inertia) is for the old motor. Before, ApplyMotor kept
        // prop.thrust_max_n and the per-motor values, and the app still gave the "Final tune" for a new motor.
        var calibrated = JsonNode.Parse("""
        {
            "name": "cal_tricopter",
            "frame": {"class": 7, "type": 0, "size_m": 0.78},
            "mass": {"min_kg": 2.2, "max_kg": 2.7, "inertia_kgm2": [0.032, 0.035, 0.058]},
            "motor": {"kv": 620, "stator_diameter_mm": 28, "stator_height_mm": 10, "tau_s": 0.042},
            "prop": {"diameter_in": 10, "pitch_in": 5.0, "blades": 2, "thrust_max_n": 18.5, "torque_scale": 1.2},
            "battery": {"cells": 6},
            "yaw_servo": {"max_deg": 30, "tau_s": 0.04},
            "motors": [{"index": 3, "diameter_in": 14, "pitch_in": 6.0, "kv": 420, "stator_diameter_mm": 35, "stator_height_mm": 12, "thrust_max_n": 31.2, "tau_s": 0.055}]
        }
        """)!.AsObject();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(calibrated));
        Assert.False(view.FirstFlightCheckedForTest);
        view.ApplyMotorForTest(JsonNode.Parse("""{"name": "X 2814 700", "kv": 700, "stator_diameter_mm": 28, "stator_height_mm": 14, "source": "test"}""")!.AsObject());
        var (d, error) = view.Read();
        Assert.Null(error);
        Assert.Equal(700, AsDouble(d!["motor"]!["kv"]), 6);
        Assert.Null(d["motor"]!["tau_s"]);
        Assert.Null(d["prop"]!["thrust_max_n"]);
        Assert.Null(d["prop"]!["torque_scale"]);
        Assert.Null(d["mass"]!["inertia_kgm2"]);
        Assert.Null(d["motors"]![0]!["thrust_max_n"]);
        Assert.Null(d["motors"]![0]!["tau_s"]);
        Assert.True(view.FirstFlightCheckedForTest);
    }

    [AvaloniaFact]
    public void CalibrationPreservedOnNonAirframeEditsAndClearedWithOverridesOnAirframeChange()
    {
        var calibrated = JsonNode.Parse("""
        {
            "name": "cal_tricopter",
            "frame": {"class": 7, "type": 0, "size_m": 0.78},
            "mass": {"min_kg": 2.2, "max_kg": 2.7, "inertia_kgm2": [0.032, 0.035, 0.058]},
            "motor": {"kv": 620, "stator_diameter_mm": 28, "stator_height_mm": 10, "tau_s": 0.042},
            "prop": {"diameter_in": 10, "pitch_in": 5.0, "blades": 2, "thrust_max_n": 18.5},
            "battery": {"cells": 6},
            "yaw_servo": {"max_deg": 30, "tau_s": 0.04},
            "motors": [{"index": 3, "diameter_in": 14, "pitch_in": 6.0, "kv": 420, "stator_diameter_mm": 35, "stator_height_mm": 12, "thrust_max_n": 31.2, "tau_s": 0.055}]
        }
        """)!.AsObject();

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(calibrated));
        Assert.False(view.FirstFlightCheckedForTest);
        Assert.Equal("Final tune", view.TuneButtonTextForTest);

        // Payload, controller loop rate, and ESC telemetry changes must preserve calibration.
        view.SetFieldForTest("payload", "0.8");
        view.SetFieldForTest("controller.loop_hz", "400");
        view.SetTelemetryForTest(true);
        var (rt1, err1) = view.Read();
        Assert.Null(err1);
        Assert.Equal(0.042, AsDouble(rt1!["motor"]!["tau_s"]), 6);
        Assert.Equal(18.5, AsDouble(rt1["prop"]!["thrust_max_n"]), 6);
        Assert.Equal(31.2, AsDouble(rt1["motors"]![0]!["thrust_max_n"]), 6);
        Assert.False(view.FirstFlightCheckedForTest);

        // Changing dry airframe mass must clear calibration including per-motor override thrust_max_n / tau_s.
        view.SetFieldForTest("mass.min_kg", "2.6");
        var (rt2, err2) = view.Read();
        Assert.Null(err2);
        Assert.Null(rt2!["motor"]!["tau_s"]);
        Assert.Null(rt2["prop"]!["thrust_max_n"]);
        Assert.Null(rt2["motors"]![0]!["thrust_max_n"]);
        Assert.Null(rt2["motors"]![0]!["tau_s"]);
        Assert.True(view.FirstFlightCheckedForTest);
        Assert.Equal("First-flight tune", view.TuneButtonTextForTest);
    }

    [AvaloniaFact]
    public async Task MotorNumbersTestLettersAndCustomCantAxisArePreserved()
    {
        var prevTuner = App.Tuner;
        App.Tuner = (name, _, _, _, _) =>
        {
            if (name == "check")
            {
                return Task.FromResult("""
                {"result":{
                    "hover":[0.35,0.45],"thrust_to_weight":[3.0,2.4],"warnings":[],"estimated":{},
                    "prop_m":0.254,"lua_mixer":false,
                    "motors":[
                        {"x":0.25,"y":0.25,"z":0.0,"spin":"ccw","axis":[0.0,0.0,-1.0],"number":1,"test_letter":"A"},
                        {"x":0.25,"y":-0.25,"z":0.0,"spin":"cw","axis":[0.0,0.64279,-0.76604],"number":2,"test_letter":"B"},
                        {"x":-0.3,"y":0.0,"z":0.0,"spin":"ccw","axis":[0.0,-0.64279,-0.76604],"number":4,"test_letter":"D"}
                    ]
                }}
                """);
            }
            return Task.FromResult("""{"result":null,"error":"stub"}""");
        };

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        var tri = JsonNode.Parse("""
        {
            "name": "tri_num",
            "frame": {"class": 7, "type": 0, "size_m": 0.58},
            "mass": {"min_kg": 1.1, "max_kg": 1.4},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4},
            "yaw_servo": {"max_deg": 30, "tau_s": 0.04},
            "motors": [{"index": 3, "diameter_in": 14, "kv": 420}]
        }
        """)!.AsObject();
        Assert.True(view.Load(tri.DeepClone().AsObject()));  // Load changes its argument
        await view.InvokeCheckForTest();
        Assert.Equal([(1, "A"), (2, "B"), (4, "D")], view.ShownMotorsForTest);

        // Switching to Custom layout preserves both non-vertical 3D cant axes and per-motor propulsion overrides.
        view.SetFrameByClassForTest(0);
        var (rt, err) = view.Read();
        Assert.Null(err);
        var motors = Assert.IsType<JsonArray>(rt!["motors"]);
        Assert.Null(motors[0]!["axis"]);
        var ax1 = Assert.IsType<JsonArray>(motors[1]!["axis"]);
        Assert.Equal(0.64279, AsDouble(ax1[1]), 4);
        Assert.Equal(-0.76604, AsDouble(ax1[2]), 4);
        Assert.Equal(14.0, AsDouble(motors[2]!["diameter_in"]), 4);
        Assert.Equal(420.0, AsDouble(motors[2]!["kv"]), 4);
        Assert.Null(motors[2]!["index"]);

        // A new size without a check: the positions of the last check are those of the old size.
        Assert.True(view.Load(tri.DeepClone().AsObject()));  // Load changes its argument
        await view.InvokeCheckForTest();
        view.SetFieldForTest("frame.size_m", "900");
        view.SetFrameByClassForTest(0);
        Assert.Equal("Tricopter", view.FrameNameForTest);
        Assert.Contains("did not change", view.FactsForTest);
        await view.InvokeCheckForTest();
        view.SetFrameByClassForTest(0);
        Assert.Equal("Custom layout", view.FrameNameForTest);
    }

    [AvaloniaFact]
    public async Task HybridVtolTuneIncludesSurfaceAndTiltBenchInstructions()
    {
        var prevTuner = App.Tuner;
        App.Tuner = (name, _, _, _, _) =>
        {
            if (name == "tune")
            {
                return Task.FromResult("""
                {"result":{"phase_margin":[52,51,50],"gain_margin":[8.5,8.2,7.9],"factor":0.7,"maiden":false,"lua_mixer":false,"prop_m":0.254,"motors":[],"files":{"ardumorph.param":"Q_ENABLE,1\n","ardumorph.lua":"-- lua","report.md":"# Report"}}}
                """);
            }
            return Task.FromResult("""{"result":null,"error":"stub"}""");
        };

        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        var tilt = JsonNode.Parse("""
        {
            "name": "tilt_bench",
            "frame": {"class": 1, "type": 1, "size_m": 0.72},
            "mass": {"min_kg": 2.4, "max_kg": 2.9},
            "motor": {"kv": 620, "stator_diameter_mm": 28, "stator_height_mm": 10},
            "prop": {"diameter_in": 10, "pitch_in": 5.0, "blades": 2},
            "battery": {"cells": 6},
            "aero": {"cruise_ms": 18, "airspeed_min_ms": 12, "airspeed_max_ms": 28},
            "vtol": {"type": "tiltrotor", "tilt_mask": 5, "tilt_type": 2, "tilt_max_deg": 45},
            "wings": [
                {"span_m": 1.8, "area_m2": 0.42, "incidence_deg": 2, "mass_kg": 0.45, "position_m": [0.02, 0, -0.02]},
                {"span_m": 0.55, "area_m2": 0.08, "incidence_deg": 0, "dihedral_deg": 35, "mass_kg": 0.08, "position_m": [-0.65, 0, -0.04]}
            ],
            "surfaces": [
                {"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.9], "chord_fraction": 0.25, "max_deg": 20, "tau_s": 0.04},
                {"type": "ruddervator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22, "tau_s": 0.04}
            ]
        }
        """)!.AsObject();
        Assert.True(view.Load(tilt));
        await view.InvokeTuneForTest();
        Assert.Contains("Q_TILT_ENABLE = 1", view.ResultTextForTest);
        Assert.Contains("control-surface directions and throws and the tilt-servo directions", view.ResultTextForTest);
        Assert.Contains("tilt-servo directions", view.ResultTextForTest);
    }

    [AvaloniaFact]
    public void ResolvePythonPrefersEnvOverrideAndWalksParentVenv()
    {
        var prevEnv = Environment.GetEnvironmentVariable("ARDUMORPH_PYTHON");
        var tmp = Path.Combine(Path.GetTempPath(), $"ardumorph_py_{Guid.NewGuid():N}");
        try
        {
            Assert.Equal("/custom/python", DesktopTuner.ResolvePython(envOverride: "/custom/python", cwd: tmp, baseDir: tmp));

            Environment.SetEnvironmentVariable("ARDUMORPH_PYTHON", null);
            var nested = Path.Combine(tmp, "a", "b");
            Directory.CreateDirectory(nested);
            var rel = OperatingSystem.IsWindows()
                ? Path.Combine(".venv", "Scripts", "python.exe")
                : Path.Combine(".venv", "bin", "python");
            var fakePy = Path.Combine(tmp, rel);
            Directory.CreateDirectory(Path.GetDirectoryName(fakePy)!);
            File.WriteAllText(fakePy, "");

            Assert.Equal(fakePy, DesktopTuner.ResolvePython(envOverride: null, cwd: nested, baseDir: nested));

            var own = OperatingSystem.IsWindows() ? Path.Combine(nested, "python", "python.exe") : Path.Combine(nested, "python", "bin", "python3");
            Directory.CreateDirectory(Path.GetDirectoryName(own)!);
            File.WriteAllText(own, "");
            Assert.Equal(own, DesktopTuner.ResolvePython(envOverride: null, cwd: nested, baseDir: nested));  // the Python of the download comes first

            var noVenv = Path.Combine(Path.GetTempPath(), $"ardumorph_novenv_{Guid.NewGuid():N}");
            Directory.CreateDirectory(noVenv);
            try
            {
                var fallback = DesktopTuner.ResolvePython(envOverride: null, cwd: noVenv, baseDir: noVenv);
                Assert.Equal(OperatingSystem.IsWindows() ? "python" : "python3", fallback);
            }
            finally
            {
                try { Directory.Delete(noVenv, true); } catch { }
            }
        }
        finally
        {
            Environment.SetEnvironmentVariable("ARDUMORPH_PYTHON", prevEnv);
            try { Directory.Delete(tmp, true); } catch { }
        }
    }

    [AvaloniaFact]
    public async Task WorkerTimeoutKillsHungWorkerAndRecoversOnRestart()
    {
        var root = RepoRoot();
        var py = FindPython(root)!;
        var prevTimeout = DesktopTuner.WorkerTimeout;
        var prevFactory = DesktopTuner.WorkerStartInfoFactory;
        try
        {
            DesktopTuner.ResetWorkerForTest();
            DesktopTuner.WorkerTimeout = TimeSpan.FromMilliseconds(900);
            var starts = 0;
            DesktopTuner.WorkerStartInfoFactory = () =>
            {
                var n = ++starts;
                var code = n == 1
                    ? "import time; time.sleep(10)"
                    : "import sys; sys.stdin.readline(); print('{\"result\":\"recovered\"}', flush=True)";
                return new ProcessStartInfo(py, ["-u", "-c", code])
                {
                    RedirectStandardInput = true,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    CreateNoWindow = true,
                };
            };

            var reply = await DesktopTuner.RunWorker("check", "[]", CancellationToken.None);
            Assert.Equal(2, starts);
            Assert.Contains("\"recovered\"", reply);

            // Two consecutive hangs must return a clear timeout error after restarting once.
            DesktopTuner.ResetWorkerForTest();
            DesktopTuner.WorkerTimeout = TimeSpan.FromMilliseconds(600);
            var hangStarts = 0;
            DesktopTuner.WorkerStartInfoFactory = () =>
            {
                hangStarts++;
                return new ProcessStartInfo(py, ["-u", "-c", "import time; time.sleep(10)"])
                {
                    RedirectStandardInput = true,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    CreateNoWindow = true,
                };
            };

            var errReply = await DesktopTuner.RunWorker("check", "[]", CancellationToken.None);
            Assert.Equal(2, hangStarts);
            Assert.Contains("timed out", errReply);

            // A check cancelled while the worker answers returns "Stopped." and keeps the same warm worker.
            DesktopTuner.ResetWorkerForTest();
            DesktopTuner.WorkerTimeout = TimeSpan.FromSeconds(10);
            var warmStarts = 0;
            DesktopTuner.WorkerStartInfoFactory = () =>
            {
                warmStarts++;
                return new ProcessStartInfo(py, ["-u", "-c", "import sys, time\nfor line in sys.stdin:\n    time.sleep(0.3); print('{\"result\":\"ok\"}', flush=True)"])
                {
                    RedirectStandardInput = true,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    CreateNoWindow = true,
                };
            };
            using (var cts = new CancellationTokenSource(TimeSpan.FromMilliseconds(100)))
                Assert.Contains("Stopped.", await DesktopTuner.RunWorker("check", "[]", cts.Token));
            Assert.Contains("\"ok\"", await DesktopTuner.RunWorker("check", "[]", CancellationToken.None));
            Assert.Equal(1, warmStarts);
        }
        finally
        {
            DesktopTuner.ResetWorkerForTest();
            DesktopTuner.WorkerTimeout = prevTimeout;
            DesktopTuner.WorkerStartInfoFactory = prevFactory;
        }
    }

    [AvaloniaFact]
    public void PropTorqueScaleRoundTripsThroughLoadAndRead()
    {
        var root = RepoRoot();
        var original = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"));
        original["prop"]!.AsObject()["torque_scale"] = 0.82;
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(original.DeepClone().AsObject()));
        var (roundTripped, error) = view.Read();
        Assert.Null(error);
        Assert.NotNull(roundTripped);
        Assert.Equal(0.82, AsDouble(roundTripped!["prop"]!["torque_scale"]), 6);
        ValidateWithPython(root, roundTripped);
    }

    [AvaloniaFact]
    public void APoweredPlaneKeepsItsMotorPropellerAndBattery()
    {
        // The motor of a plane gives its level speed. Before, Read removed it with the helicopter propulsion.
        var root = RepoRoot();
        var plane = LoadTomlAsJson(root, Path.Combine(root, "examples", "plane.toml"));
        plane["motor"] = JsonNode.Parse("""{"kv": 800, "stator_diameter_mm": 28, "stator_height_mm": 12}""");
        plane["prop"] = JsonNode.Parse("""{"diameter_in": 10, "pitch_in": 6, "blades": 2}""");
        plane["battery"] = JsonNode.Parse("""{"cells": 4}""");
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(plane));
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.Equal(800, AsDouble(rt!["motor"]!["kv"]));
        Assert.Equal(10, AsDouble(rt["prop"]!["diameter_in"]));
        Assert.Equal(4, AsDouble(rt["battery"]!["cells"]));
    }

    static JsonObject CalibratedQuad() => JsonNode.Parse("""
        {"name": "cal", "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 2.1, "inertia_kgm2": [0.02, 0.02, 0.04]},
         "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16, "tau_s": 0.04}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2, "thrust_max_n": 11.0, "torque_scale": 1.1},
         "battery": {"cells": 4}}
        """)!.AsObject();

    [AvaloniaFact]
    public void EditingTheCalibratedTorqueScaleKeepsTheOtherCalibrationValues()
    {
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(CalibratedQuad()));
        view.SetFieldForTest("prop.torque_scale", "1.2");
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.Equal(0.04, AsDouble(rt!["motor"]!["tau_s"]), 6);
        Assert.Equal(11.0, AsDouble(rt["prop"]!["thrust_max_n"]), 6);
        Assert.Equal(1.2, AsDouble(rt["prop"]!["torque_scale"]), 6);
    }

    [AvaloniaFact]
    public void TheSiteSurvivesReadKeepsTheCalibrationAndLeavesAHelicopter()
    {
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(CalibratedQuad()));
        view.SetFieldForTest("site.altitude_m", "2500");
        view.SetFieldForTest("site.temperature_c", "-5");
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.Equal(2500, AsDouble(rt!["site"]!["altitude_m"]), 6);
        Assert.Equal(-5, AsDouble(rt["site"]!["temperature_c"]), 6);
        Assert.Equal(0.04, AsDouble(rt["motor"]!["tau_s"]), 6);  // the air of the site does not change the vehicle
        view.SetFrameByClassForTest(6);
        Assert.Null(view.Read().Item1?["site"]);  // spec.py refuses [site] without hover rotors
    }

    [AvaloniaFact]
    public void EditingTheBatteryCapacityOrRatingKeepsTheCalibration()
    {
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(CalibratedQuad()));
        view.SetFieldForTest("battery.capacity_mah", "5000");
        view.SetFieldForTest("battery.c_rating", "30");
        view.SetFieldForTest("battery.avionics_w", "15");
        view.SetFieldForTest("battery.avionics_wh", "12");
        view.SetFieldForTest("esc.current_a", "40");
        var (rt, err) = view.Read();
        Assert.Null(err);
        Assert.Equal(15, AsDouble(rt!["battery"]!["avionics_w"]), 6);
        Assert.Equal(12, AsDouble(rt["battery"]!["avionics_wh"]), 6);
        Assert.Equal(40, AsDouble(rt["esc"]!["current_a"]), 6);
        Assert.Equal(0.04, AsDouble(rt!["motor"]!["tau_s"]), 6);  // the pack size does not change the dynamics
        Assert.Equal(11.0, AsDouble(rt["prop"]!["thrust_max_n"]), 6);
    }

    [AvaloniaFact]
    public void SportShowsOnlyWhenPredictAcceptsIt()
    {
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(CalibratedQuad()));
        Assert.True(view.SportVisibleForTest);
        var partial = CalibratedQuad();
        partial["prop"]!.AsObject().Remove("thrust_max_n");  // motor.tau_s alone: predict refuses sport
        Assert.True(view.Load(partial));
        Assert.False(view.SportVisibleForTest);
        var bicopter = CalibratedQuad();
        bicopter["frame"] = JsonNode.Parse("""{"class": 10, "type": 0, "size_m": 0.5}""");
        bicopter["tilt"] = JsonNode.Parse("""{"max_deg": 35, "tau_s": 0.04, "cg_below_rotors_m": 0.12}""");
        Assert.True(view.Load(bicopter));
        Assert.False(view.SportVisibleForTest);  // predict refuses sport on classes 8, 9 and 10
    }

    [AvaloniaFact]
    public async Task AMotorThatCannotApplyIsNotLeftSelected()
    {
        var prevTuner = App.Tuner;
        App.Tuner = (name, _, _, _, _) => Task.FromResult(name == "motors"
            ? """{"result":[{"name":"Maker M2212 920KV","kv":920,"stator_diameter_mm":22,"stator_height_mm":12,"source":"https://example.com/m2212"}]}"""
            : """{"result":null,"error":"stub"}""");
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        view.SetFieldForTest("mass.min_kg", "-");  // not a number: the form cannot be read
        await view.PickMotorForTest(0);
        Assert.Equal(-1, view.CatalogSelectedForTest);  // not applied: the same motor can be picked again
        view.SetFieldForTest("mass.min_kg", "1.2");
        await view.PickMotorForTest(0);
        Assert.Equal(0, view.CatalogSelectedForTest);
        Assert.Contains("Motor: Maker M2212 920KV", view.ResultTextForTest);
    }

    [AvaloniaFact]
    public async Task TheCatalogMotorNameClearsWhenTheMotorChanges()
    {
        var prevTuner = App.Tuner;
        App.Tuner = (name, _, _, _, _) => Task.FromResult(name == "motors"
            ? """{"result":[{"name":"Maker M2212 920KV","kv":920,"stator_diameter_mm":22,"stator_height_mm":12,"source":"https://example.com/m2212"}]}"""
            : """{"result":null,"error":"stub"}""");
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        await view.PickMotorForTest(0);
        Assert.Equal(0, view.CatalogSelectedForTest);
        view.SetFieldForTest("motor.kv", "700");
        Assert.Equal(-1, view.CatalogSelectedForTest);  // before, the old catalog name stayed
        await view.PickMotorForTest(0);
        Assert.Equal(0, view.CatalogSelectedForTest);
        Assert.True(view.Load(CalibratedQuad()));
        Assert.Equal(-1, view.CatalogSelectedForTest);
    }

    [AvaloniaFact]
    public async Task UploadMenuShowsPortListingErrors()
    {
        var prevTuner = App.Tuner;
        var portsReply = """{"result":null,"error":"pyserial failed to enumerate USB ports"}""";
        App.Tuner = (name, _, _, _, _) => Task.FromResult(name switch
        {
            "tune" => """
                {"result":{"phase_margin":[52,51,50],"gain_margin":[8.5,8.2,7.9],"factor":1.0,"maiden":false,"lua_mixer":false,"prop_m":0.254,"motors":[],"files":{"ardumorph.param":"FRAME_CLASS,1\n","report.md":"# Report"}}}
                """,
            "ports" => portsReply,
            _ => """{"result":null,"error":"stub"}""",
        });
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        await view.InvokeTuneForTest();
        Assert.False(view.OutputDrawerVisibleForTest);
        await view.OpenExportMenuForTest();
        Assert.True(view.OutputDrawerVisibleForTest);
        Assert.Contains("pyserial failed to enumerate USB ports", view.ResultTextForTest);
    }

    [AvaloniaFact]
    public void SportVisibilityFollowsLiveThrustAndInertiaEdits()
    {
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(CalibratedQuad()));
        Assert.True(view.SportVisibleForTest);
        view.SetSportForTest(true);
        Assert.Equal("Sport tune", view.TuneButtonTextForTest);

        // Clearing prop.thrust_max_n hides Sport and drops "Sport tune".
        view.SetFieldForTest("prop.thrust_max_n", "");
        Assert.False(view.SportVisibleForTest);
        Assert.Equal("Final tune", view.TuneButtonTextForTest);

        // Re-entering thrust brings Sport back.
        view.SetFieldForTest("prop.thrust_max_n", "1120");
        Assert.True(view.SportVisibleForTest);

        // Clearing any inertia component hides Sport; restoring it shows Sport again.
        view.SetFieldForTest("mass.inertia_kgm2", "", component: 0);
        Assert.False(view.SportVisibleForTest);
        view.SetFieldForTest("mass.inertia_kgm2", "0.02", component: 0);
        Assert.True(view.SportVisibleForTest);

        // Starting without thrust in the loaded spec and typing it into the form enables Sport.
        var partial = CalibratedQuad();
        partial["prop"]!.AsObject().Remove("thrust_max_n");
        Assert.True(view.Load(partial));
        Assert.False(view.SportVisibleForTest);
        view.SetFieldForTest("prop.thrust_max_n", "1120");
        Assert.True(view.SportVisibleForTest);
    }

    [AvaloniaFact]
    public async Task LeftSideCantSignComesFromLoadedFrameNotPreviousShown()
    {
        var prevTuner = App.Tuner;
        // Populate `shown` with a previous vehicle whose motor #2 is on the RIGHT (y > 0), then clear via a plane.
        App.Tuner = (name, _, _, _, _) => Task.FromResult(name != "check" ? """{"result":null,"error":"stub"}""" : """
            {"result":{"hover":[0.4,0.4],"thrust_to_weight":[2.5,2.5],"warnings":[],"estimated":{},"prop_m":0.254,"lua_mixer":false,"motors":[
                {"x":-0.2,"y":0.2,"z":0.0,"spin":"cw","axis":[0,0,-1],"number":1,"test_letter":"B"},
                {"x":0.2,"y":0.2,"z":0.0,"spin":"ccw","axis":[0,0,-1],"number":2,"test_letter":"A"},
                {"x":-0.2,"y":-0.2,"z":0.0,"spin":"ccw","axis":[0,0,-1],"number":3,"test_letter":"C"},
                {"x":0.2,"y":-0.2,"z":0.0,"spin":"cw","axis":[0,0,-1],"number":4,"test_letter":"D"}]}}
            """);
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view, prevTuner);
        // Seed `shown` from the previous vehicle (BF X: motor #2 has y > 0).
        await view.InvokeCheckForTest();

        // Load a Quad X (class 1, type 1) where motor #2 is on the LEFT (y < 0), canted +20 deg outward (ay = -sin 20 deg < 0).
        var quadXLeftCant = JsonNode.Parse("""
        {
            "name": "quad_left_cant",
            "frame": {"class": 1, "type": 1, "size_m": 0.5},
            "mass": {"min_kg": 1.2, "max_kg": 1.6},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4},
            "motors": [{"index": 2, "axis": [0.0, -0.34202, -0.93969]}]
        }
        """)!.AsObject();

        Assert.True(view.Load(quadXLeftCant));
        // Without calling Check(), the loaded cant angle for left-side motor #2 must show +20 (outward), not -20.
        Assert.Equal("20", view.OverrideCantForTest(0));

        // Editing the cant to +30 deg outward must write negative ay (-sin 30 = -0.5) for left-side motor #2.
        view.SetOverrideCantForTest(0, "30");
        var (rt, err) = view.Read();
        Assert.Null(err);
        var ax = rt!["motors"]![0]!["axis"]!.AsArray();
        Assert.Equal(-0.5, AsDouble(ax[1]), 4);
        Assert.Equal(-0.86603, AsDouble(ax[2]), 4);

        // Also works immediately after a helicopter (where `shown` is empty).
        view.SetFrameByClassForTest(6);
        Assert.True(view.Load(quadXLeftCant.DeepClone().AsObject()));
        Assert.Equal("20", view.OverrideCantForTest(0));
        view.SetOverrideCantForTest(0, "30");
        var (rt2, err2) = view.Read();
        Assert.Null(err2);
        Assert.Equal(-0.5, AsDouble(rt2!["motors"]![0]!["axis"]![1]), 4);
    }

    [AvaloniaFact]
    public void ChangingTheMotorNumberOfACantedOverrideKeepsTheCantOutward()
    {
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        var quadX = JsonNode.Parse("""
        {
            "name": "x", "frame": {"class": 1, "type": 1, "size_m": 0.5},
            "mass": {"min_kg": 1.2, "max_kg": 1.6},
            "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16},
            "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
            "battery": {"cells": 4},
            "motors": [{"index": 1, "axis": [0.1, 0.34202, -0.93969]}]
        }
        """)!.AsObject();
        Assert.True(view.Load(quadX));
        Assert.Equal("20", view.OverrideCantForTest(0));

        // Motor 2 is on the other side: the box still says 20 outward, so the axis tilts to the other side.
        view.SetOverrideIndexForTest(0, "2");
        var (spec, error) = view.Read();
        Assert.Null(error);
        var axis = spec!["motors"]![0]!["axis"]!.AsArray();
        Assert.Equal(0.1, AsDouble(axis[0]), 4);  // an untouched component stays
        Assert.Equal(-0.34202, AsDouble(axis[1]), 4);
        Assert.Equal(-0.93969, AsDouble(axis[2]), 4);
    }

    [AvaloniaFact]
    public void ATomlWithWrongValueTypesLoadsAndTheFormStaysEditable()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        // Python "read" is tomllib: it does not check types. A number where a string belongs must not throw out of Load.
        var d = LoadTomlAsJson(root, Path.Combine(root, "examples", "quadplane.toml"));
        d["vtol"] = new JsonObject { ["type"] = 1 };
        d["controller"] = new JsonObject { ["fast_rate"] = "yes" };
        d["esc"] = new JsonObject { ["telemetry"] = 1 };
        d["heli"] = new JsonObject { ["head_type"] = 2 };
        d["surfaces"]![0]!["type"] = 3;
        d["motor"]!["tau_s"] = 0.04;
        d["mass"]!["inertia_kgm2"] = 0.01;  // a number and a short vector where three numbers belong
        d["mass"]!["payload_position_m"] = new JsonArray(0.0, 0.0);
        d["battery"] = 4;
        d["name"] = 450;
        Assert.True(view.Load(d));
        Assert.False(view.FirstFlightCheckedForTest);
        Assert.Contains("enter the 3 numbers", view.Read().Error);  // not a silent loss of the value
        view.SetFieldForTest("battery.cells", "4");
        for (var i = 0; i < 3; i++) view.SetFieldForTest("mass.payload_position_m", "0", i);
        for (var i = 0; i < 3; i++) view.SetFieldForTest("mass.inertia_kgm2", "0.01", i);

        // The form takes edits again: an airframe edit clears the calibration, which a stuck loading flag would skip.
        view.SetFieldForTest("mass.min_kg", "1.5");
        var (spec, error) = view.Read();
        Assert.Null(error);
        Assert.Null(spec!["motor"]!["tau_s"]);
        Assert.Equal(4, AsDouble(spec["battery"]!["cells"]), 6);
        Assert.True(view.FirstFlightCheckedForTest);
    }

    [AvaloniaFact]
    public void ANewFrameKeepsWhatTheUserEntered()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        JsonObject Read() { var (d, error) = view.Read(); Assert.Null(error); return d!; }
        void Open(string name) => Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", name + ".toml"))));

        // a frame that starts from an example took all the values of the vehicle away
        Open("tiltrotor");
        view.SetFieldForTest("mass.min_kg", "3.8");
        view.SetFieldForTest("payload", "0.5");
        view.SetFieldForTest("battery.cells", "6");
        var wings = Read()["wings"]!.ToJsonString();
        view.SetFrameByClassForTest(10);
        var d = Read();
        Assert.Equal((3.8, 4.3, 6.0), (AsDouble(d["mass"]!["min_kg"]), Math.Round(AsDouble(d["mass"]!["max_kg"]), 6), AsDouble(d["battery"]!["cells"])));
        Assert.Equal(wings, d["wings"]!.ToJsonString());
        Assert.Equal("tiltrotor", (string?)d["vtol"]!["type"]);
        Assert.Null(d["vtol"]!["tilt_mask"]);
        Assert.NotNull(d["tilt"]);  // from the example of the class
        Open("quadplane");
        view.SetFieldForTest("mass.min_kg", "2.9");
        view.SetFrameByClassForTest(-2);
        d = Read();
        Assert.Equal(2.9, AsDouble(d["mass"]!["min_kg"]), 6);
        Assert.Equal(3, d["surfaces"]!.AsArray().Count);
        Open("heli500");
        view.SetFieldForTest("heli.head_rpm", "2345");
        view.SetFrameByClassForTest(11);
        Assert.Equal(2345, AsDouble(Read()["heli"]!["head_rpm"]), 6);
        Assert.NotNull(Read()["heli"]!["dual_separation_m"]);

        // a value that is not a number: the frame stays, and nothing is lost
        Open("quad10");
        view.SetFieldForTest("motor.kv", "x");
        view.SetFrameByClassForTest(10);
        Assert.Equal("Quad X", view.FrameNameForTest);
        Assert.Contains("did not change", view.FactsForTest);

        // the thrust of the hidden cruise motor belongs to a QuadPlane
        Open("quadplane");
        view.SetVtolModeForTest("tailsitter");
        Assert.Null(Read()["vtol"]!["cruise_motor_thrust_n"]);

        // the own parts of a motor stay in a custom layout
        var quad = LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"));
        quad["frame"]!.AsObject().Remove("size_m");
        quad["motors"] = new JsonArray([.. new[] { (0.2, 0.2, "ccw"), (-0.2, -0.2, "ccw"), (0.2, -0.2, "cw"), (-0.2, 0.2, "cw") }.Select(m =>
            (JsonNode)new JsonObject { ["position_m"] = new JsonArray(m.Item1, m.Item2, 0.0), ["spin"] = m.Item3, ["kv"] = 420 })]);
        Assert.True(view.Load(quad));
        view.SetFrameByClassForTest(0);
        Assert.Equal(4, Read()["motors"]!.AsArray().Count(m => AsDouble(m!["kv"]) == 420));
    }

    [AvaloniaFact]
    public void ARemovedWingLeavesTheSurfacesOnTheirWings()
    {
        var root = RepoRoot();
        var view = new MainView(autoCheck: false);
        using var stop = Stopping(view);
        Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "quadplane.toml"))));
        Assert.Equal(["1", "2", "3"], view.SurfaceWingsForTest);  // the numbers in the headings of the wings
        view.RemoveWingForTest(1);  // the tail with the elevator
        Assert.Equal(["1", "", "2"], view.SurfaceWingsForTest);
        Assert.Contains("wing number", view.Read().Error);
    }

    [Fact]
    public async Task ExportRemovesTheScriptOfAnOlderTune()
    {
        // An export of a plane (no script) over a quad left the script of the quad, and an upload of the folder loaded it.
        var dir = Directory.CreateTempSubdirectory("ardumorph").FullName;
        try
        {
            var script = Path.Combine(dir, "ardumorph.lua");
            Assert.DoesNotContain("Removed", await MainView.WriteFiles(dir, new JsonObject { ["ardumorph.param"] = "A,1", ["ardumorph.lua"] = "-- quad" }));
            Assert.Equal("-- quad", File.ReadAllText(script));
            Assert.Contains("Removed ardumorph.lua", await MainView.WriteFiles(dir, new JsonObject { ["ardumorph.param"] = "A,2" }));
            Assert.False(File.Exists(script));
            Assert.Equal("A,2", File.ReadAllText(Path.Combine(dir, "ardumorph.param")));
            Assert.DoesNotContain("Removed", await MainView.WriteFiles(dir, new JsonObject { ["ardumorph.param"] = "A,3" }));
        }
        finally
        {
            Directory.Delete(dir, true);
        }
    }

    [AvaloniaFact]
    public async Task ACheckOfTheOldValuesDoesNotPassAsTheNewAirframe()
    {
        var root = RepoRoot();
        var prevTuner = App.Tuner;
        MainView? view = null;
        App.Tuner = (name, _, _, _, _) =>
        {
            view!.SetFieldForTest("prop.diameter_in", "12");  // an edit while the check runs
            return Task.FromResult("""{"result":null,"error":"the old values"}""");
        };
        view = new MainView(autoCheck: false);
        try
        {
            Assert.True(view.Load(LoadTomlAsJson(root, Path.Combine(root, "examples", "quad10.toml"))));
            await view.InvokeCheckForTest();
            Assert.DoesNotContain("the old values", view.FactsForTest);
        }
        finally
        {
            App.Tuner = prevTuner;
            view.StopTimers();
        }
    }
}
