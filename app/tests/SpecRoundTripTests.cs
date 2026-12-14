using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Headless;
using Xunit;

namespace ArduMorph.Tests;

public sealed class AvaloniaFixture
{
    static bool initialized;

    public AvaloniaFixture()
    {
        if (initialized) return;
        App.Tuner = (_, _, _, _, _) => Task.FromResult("""{"result":null,"error":"stub"}""");
        AppBuilder.Configure<App>()
            .UseHeadless(new AvaloniaHeadlessPlatformOptions())
            .SetupWithoutStarting();
        initialized = true;
    }
}

[CollectionDefinition("Avalonia")]
public sealed class AvaloniaCollection : ICollectionFixture<AvaloniaFixture>;

[Collection("Avalonia")]
public class SpecRoundTripTests
{
    static double AsDouble(JsonNode? node) => node is JsonValue v
        ? (v.TryGetValue(out double d) ? d : v.TryGetValue(out long l) ? l : v.TryGetValue(out int i) ? i : throw new InvalidOperationException($"Not numeric: {node}"))
        : throw new InvalidOperationException($"Not a JsonValue: {node}");

    static string RepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "examples")))
            dir = dir.Parent;
        return dir?.FullName ?? throw new DirectoryNotFoundException("Could not find repository root containing examples/.");
    }

    static string? FindPython(string root)
    {
        var venvUnix = Path.Combine(root, ".venv", "bin", "python");
        if (File.Exists(venvUnix)) return venvUnix;
        var venvWin = Path.Combine(root, ".venv", "Scripts", "python.exe");
        if (File.Exists(venvWin)) return venvWin;
        return "python3";
    }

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

    [Theory]
    [MemberData(nameof(ExampleFiles))]
    public void AllExamplesRoundTripWithoutLoss(string filename)
    {
        var root = RepoRoot();
        var path = Path.Combine(root, "examples", filename);
        var original = LoadTomlAsJson(root, path);

        var view = new MainView(autoCheck: false);
        try
        {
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
        finally
        {
            view.StopTimers();
        }
    }

    [Fact]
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
        try
        {
            Assert.True(view.Load(input));
            var (rt, err) = view.Read();
            Assert.Null(err);
            var ax = rt!["motors"]![0]!["axis"]!.AsArray();
            Assert.Equal(0.15, (double)ax[0]!, 4);
            Assert.Equal(0.25, (double)ax[1]!, 4);
            Assert.Equal(-0.9565, (double)ax[2]!, 4);
        }
        finally
        {
            view.StopTimers();
        }
    }

    [Fact]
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
        try
        {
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
        finally
        {
            view.StopTimers();
        }
    }

    [Fact]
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

    [Fact]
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
        try
        {
            Assert.True(view.Load(input));
            view.SetFieldForTest("motor.kv", "700");
            var (rt, err) = view.Read();
            Assert.Null(err);
            var mot = rt!["motor"]!.AsObject();
            Assert.Equal(700.0, AsDouble(mot["kv"]), 6);
            Assert.Null(mot["resistance_ohm"]);
            Assert.Null(mot["no_load_current_a"]);
        }
        finally
        {
            view.StopTimers();
        }
    }

    [Fact]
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
        try
        {
            Assert.True(view.Load(input));
            view.SetVtolModeForTest("quadplane");
            var (rt, err) = view.Read();
            Assert.Null(err);
            Assert.Equal("quadplane", (string?)rt!["vtol"]!["type"]);
            var surfs = Assert.IsType<JsonArray>(rt["surfaces"]);
            Assert.NotEmpty(surfs);
            ValidateWithPython(root, rt);
        }
        finally
        {
            view.StopTimers();
        }
    }
}
