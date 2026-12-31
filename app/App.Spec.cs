// Form <-> JSON specification conversion, built-in presets, per-motor overrides, and wing tables.
using System;
using System.Globalization;
using System.Linq;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.LogicalTree;
using Avalonia.Layout;
using Avalonia.Media;

namespace ArduMorph;

public partial class MainView
{
    static readonly (string Name, string Json)[] Presets =
    [
        ("Quad 10\" (Example)", """
            {"name": "quad10_2216", "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.1, "max_kg": 2.1},
             "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4}}
            """),
        ("Hexa 15\" Heavy", """
            {"name": "hexa15", "frame": {"class": 2, "type": 1, "size_m": 0.85}, "mass": {"min_kg": 4.2, "max_kg": 6.8},
             "motor": {"kv": 380, "stator_diameter_mm": 40, "stator_height_mm": 10}, "prop": {"diameter_in": 15, "pitch_in": 5.5, "blades": 2}, "battery": {"cells": 6}}
            """),
        ("Quad V-Tail (40° cant)", """
            {"name": "quad_vtail", "frame": {"class": 1, "type": 4, "size_m": 0.65}, "mass": {"min_kg": 1.1, "max_kg": 1.4},
             "motor": {"kv": 980, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 8, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4}}
            """),
        ("Tricopter", """
            {"name": "tricopter", "frame": {"class": 7, "type": 0, "size_m": 0.58}, "mass": {"min_kg": 1.1, "max_kg": 1.4},
             "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2},
             "battery": {"cells": 4}, "yaw_servo": {"max_deg": 30, "tau_s": 0.04}}
            """),
        ("Heterogeneous Tricopter (10\" + 14\")", """
            {"name": "tricopter_het", "frame": {"class": 7, "type": 0, "size_m": 0.78}, "mass": {"min_kg": 2.2, "max_kg": 2.7},
             "motor": {"kv": 620, "stator_diameter_mm": 28, "stator_height_mm": 10}, "prop": {"diameter_in": 10, "pitch_in": 5.0, "blades": 2},
             "battery": {"cells": 6}, "yaw_servo": {"max_deg": 30, "tau_s": 0.04},
             "motors": [{"index": 3, "diameter_in": 14, "pitch_in": 6.0, "kv": 420, "stator_diameter_mm": 35, "stator_height_mm": 12}]}
            """),
        ("Winged Tailsitter (45°)", """
            {"name": "wing45", "frame": {"class": 1, "type": 1, "size_m": 0.5}, "mass": {"min_kg": 1.6, "max_kg": 2.1},
             "motor": {"kv": 920, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 5.5, "blades": 2},
             "battery": {"cells": 4}, "aero": {"cruise_ms": 18},
             "wings": [{"span_m": 1.2, "area_m2": 0.24, "incidence_deg": 45, "mass_kg": 0.25, "position_m": [-0.03, 0, -0.03]}]}
            """),
        ("QuadPlane", """
            {"name": "quadplane", "frame": {"class": 1, "type": 1, "size_m": 0.72}, "vtol": {"type": "quadplane", "assist_speed_ms": 11.0, "cruise_motor_thrust_n": 25.0}, "mass": {"min_kg": 2.6,
            "max_kg": 3.2}, "motor": {"kv": 750, "stator_diameter_mm": 28, "stator_height_mm": 10}, "prop": {"diameter_in": 11, "pitch_in": 4.5, "blades": 2}, "battery": {"cells": 4}, "aero":
            {"cruise_ms": 19.0, "airspeed_min_ms": 13.0, "airspeed_max_ms": 28.0, "cd0": 0.032}, "wings": [{"span_m": 2.0, "area_m2": 0.48, "incidence_deg": 2.5, "position_m": [-0.02, 0.0, -0.02],
            "mass_kg": 0.55}, {"span_m": 0.6, "area_m2": 0.09, "incidence_deg": 0.0, "position_m": [-0.72, 0.0, 0.0], "mass_kg": 0.09}, {"span_m": 0.28, "area_m2": 0.045, "incidence_deg": 0.0,
            "dihedral_deg": 90.0, "position_m": [-0.74, 0.0, -0.1], "mass_kg": 0.06}], "surfaces": [{"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.9], "chord_fraction": 0.25, "max_deg": 20.0,
            "tau_s": 0.04}, {"type": "elevator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04}, {"type": "rudder", "wing": 2, "span_fraction": [0.0,
            0.95], "chord_fraction": 0.35, "max_deg": 25.0, "tau_s": 0.04}]}
            """),
        ("Tiltrotor", """
            {"name": "tiltrotor", "frame": {"class": 1, "type": 1, "size_m": 0.72}, "vtol": {"type": "tiltrotor", "tilt_mask": 5, "tilt_type": 2, "tilt_max_deg": 45, "tilt_rate_dps": 60,
            "assist_speed_ms": 11.0}, "mass": {"min_kg": 2.5, "max_kg": 3.1}, "motor": {"kv": 750, "stator_diameter_mm": 28, "stator_height_mm": 10}, "prop": {"diameter_in": 11, "pitch_in": 8.0,
            "blades": 2}, "battery": {"cells": 4}, "aero": {"cruise_ms": 16.0, "airspeed_min_ms": 13.0, "cd0": 0.03}, "wings": [{"span_m": 1.9, "area_m2": 0.44, "incidence_deg": 2.0, "position_m":
            [-0.03, 0.0, -0.02], "mass_kg": 0.5}, {"span_m": 0.36, "area_m2": 0.055, "incidence_deg": 0.0, "dihedral_deg": 35.0, "position_m": [-0.68, 0.14, -0.08], "mass_kg": 0.05}, {"span_m": 0.36,
            "area_m2": 0.055, "incidence_deg": 0.0, "dihedral_deg": -35.0, "position_m": [-0.68, -0.14, -0.08], "mass_kg": 0.05}], "surfaces": [{"type": "aileron", "wing": 0, "span_fraction": [0.45,
            0.9], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04}, {"type": "ruddervator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04},
            {"type": "ruddervator", "wing": 2, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04}]}
            """),
        ("Biplane tailsitter", """
            {"name": "tandem", "frame": {"class": 1, "type": 1}, "mass": {"min_kg": 1.6, "max_kg": 1.9, "arm_kg": 0.02, "body_size_m": [0.09, 0.09, 0.2], "payload_position_m": [0.0, 0.0, 0.03],
            "payload_size_m": [0.07, 0.07, 0.08]}, "battery": {"cells": 4, "mass_kg": 0.47, "position_m": [0.0, 0.0, 0.05], "size_m": [0.045, 0.035, 0.14]}, "motor": {"kv": 1100, "resistance_ohm":
            0.117, "no_load_current_a": 0.5, "mass_kg": 0.075, "stator_diameter_mm": 22}, "prop": {"diameter_in": 9, "pitch_in": 7, "blades": 2, "mass_kg": 0.012}, "esc": {"telemetry": false}, "aero":
            {"cruise_ms": 16}, "wings": [{"span_m": 0.6, "area_m2": 0.168, "incidence_deg": 90, "position_m": [0.25, 0.0, -0.005], "mass_kg": 0.13}, {"span_m": 0.6, "area_m2": 0.168, "incidence_deg":
            90, "position_m": [-0.25, 0.0, -0.005], "mass_kg": 0.13}], "motors": [{"position_m": [0.25, 0.3, -0.105], "spin": "ccw"}, {"position_m": [-0.25, -0.3, -0.105], "spin": "ccw"}, {"position_m":
            [0.25, -0.3, -0.105], "spin": "cw"}, {"position_m": [-0.25, 0.3, -0.105], "spin": "cw"}]}
            """),
        ("Helicopter 500 (Example)", """
            {"name": "heli500", "frame": {"class": 6, "type": 0}, "mass": {"min_kg": 2.2, "max_kg": 2.8}, "heli": {"rotor_diameter_m": 0.97, "blades": 2, "blade_chord_m": 0.042, "blade_mass_kg": 0.065, "head_rpm": 2200, "cyclic_max_deg": 9, "collective_max_deg": 12, "servo_tau_s": 0.03, "rotor_height_m": 0.14, "tail_arm_m": 0.62}}
            """),
        ("SingleCopter", """
            {"name": "single", "frame": {"class": 8, "type": 0, "size_m": 0.4}, "mass": {"min_kg": 0.85, "max_kg": 1.0}, "battery": {"cells": 4}, "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "vanes": {"area_m2": 0.028, "arm_m": 0.18, "max_deg": 28, "tau_s": 0.04}}
            """),
        ("CoaxCopter", """
            {"name": "coax", "frame": {"class": 9, "type": 0, "size_m": 0.4}, "mass": {"min_kg": 1.1, "max_kg": 1.3}, "battery": {"cells": 4}, "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "vanes": {"area_m2": 0.028, "arm_m": 0.18, "max_deg": 28, "tau_s": 0.04}}
            """),
        ("Bicopter", """
            {"name": "bicopter", "frame": {"class": 10, "type": 0, "size_m": 0.5}, "mass": {"min_kg": 1.2, "max_kg": 1.4}, "battery": {"cells": 4}, "motor": {"kv": 1100, "stator_diameter_mm": 22, "stator_height_mm": 16}, "prop": {"diameter_in": 10, "pitch_in": 4.5, "blades": 2}, "tilt": {"max_deg": 35, "tau_s": 0.04, "cg_below_rotors_m": 0.12}}
            """),
        ("Tandem helicopter", """
            {"name": "tandem_heli", "frame": {"class": 11, "type": 0}, "mass": {"min_kg": 4.5, "max_kg": 6.0}, "heli": {"rotor_diameter_m": 1.1, "blades": 2, "blade_chord_m": 0.048, "blade_mass_kg": 0.09, "head_rpm": 1400, "cyclic_max_deg": 10, "collective_max_deg": 12, "servo_tau_s": 0.04, "rotor_height_m": 0.16, "tail_arm_m": 0.7, "dual_separation_m": 1.25}}
            """),
        ("Fixed-wing plane", """
            {"name": "plane", "mass": {"min_kg": 1.8, "max_kg": 2.4}, "aero": {"cruise_ms": 18.0, "airspeed_min_ms": 12.0, "airspeed_max_ms": 28.0, "cd0": 0.03}, "wings": [{"span_m": 1.8, "area_m2": 0.42, "incidence_deg": 2.0, "position_m": [-0.03, 0.0, 0.0], "mass_kg": 0.45}, {"span_m": 0.56, "area_m2": 0.08, "incidence_deg": 0.0, "position_m": [-0.68, 0.0, 0.0], "mass_kg": 0.08}, {"span_m": 0.26, "area_m2": 0.04, "incidence_deg": 0.0, "dihedral_deg": 90.0, "position_m": [-0.7, 0.0, -0.1], "mass_kg": 0.05}], "surfaces": [{"type": "aileron", "wing": 0, "span_fraction": [0.45, 0.9], "chord_fraction": 0.25, "max_deg": 20.0, "tau_s": 0.04}, {"type": "elevator", "wing": 1, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 22.0, "tau_s": 0.04}, {"type": "rudder", "wing": 2, "span_fraction": [0.0, 0.95], "chord_fraction": 0.35, "max_deg": 25.0, "tau_s": 0.04}]}
            """),
    ];
    static readonly string[] PresetNames = [.. Presets.Select(p => p.Name)];

    static string Show(double x) => x.ToString("0.#########", CultureInfo.InvariantCulture);

    static double? Number(string? text, double scale = 1) =>
        double.TryParse((text ?? "").Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out var x) && double.IsFinite(x) ? x / scale : null;

    static double? AsDouble(JsonNode? node) => node is JsonValue v
        ? (v.TryGetValue(out double d) ? d : v.TryGetValue(out long l) ? l : v.TryGetValue(out int i) ? i : null)
        : null;

    // A TOML read does not check types: a value of the wrong type counts as absent.
    static string? Text(JsonNode? node) => node is JsonValue v && v.TryGetValue(out string? s) ? s : null;

    static bool Flag(JsonNode? node) => node is JsonValue v && v.TryGetValue(out bool b) && b;

    static JsonNode? Get(JsonObject d, string path) => path.Split('.').Aggregate((JsonNode?)d, (node, key) => node is JsonObject o ? o[key] : null);

    // `calibrate` writes calibrated = true. Only a log gives motor.tau_s, also in an older file. An inertia can come from CAD and a thrust from a
    // thrust stand: that vehicle has not flown.
    static bool IsCalibrated(JsonObject d) => Get(d, "motor.tau_s") != null || Get(d, "calibrated") is JsonValue v && v.TryGetValue(out bool yes) && yes;

    static void Set(JsonObject d, string path, JsonNode? value)
    {
        var keys = path.Split('.');
        if (value == null)
        {
            if (keys.Length == 1) { d.Remove(keys[0]); return; }
            if (d[keys[0]] is not JsonObject existing) return;
            existing.Remove(keys[^1]);
            if (existing.Count == 0) d.Remove(keys[0]);
            return;
        }
        if (keys.Length == 1) { d[path] = value; return; }
        if (d[keys[0]] is not JsonObject tbl) d[keys[0]] = tbl = new JsonObject();
        tbl[keys[^1]] = value;
    }

    bool Custom => Frames[FrameIdx].Class == 0;

    internal (JsonObject? Spec, string? Error) Read()
    {
        var d = spec.DeepClone().AsObject();
        var cls = Frames[FrameIdx].Class;
        var isHeli = cls is 6 or 11;
        var isPlane = cls == -2;
        var wing = GroupShown("wing");
        var vtolKind = VtolKind();  // "" for a plane
        for (var i = 0; i < Fields.Length; i++)
        {
            var (group, label, _, path, scale, size, _, _) = Fields[i];
            if (!GroupShown(group)) continue;
            if (path == "frame.size_m" && (cls == 0 || isHeli || isPlane || explicitMotors)) continue;
            var text = boxes[i].Select(b => (b.Text ?? "").Trim()).ToArray();
            var x = text.Select(t => Number(t, scale)).ToArray();
            if (text.All(t => t == "")) Set(d, path, null);
            else if (x.Any(v => v == null)) return (null, size == 1 ? $"{label}: enter a number." : $"{label}: enter the {size} numbers, or none.");
            else Set(d, path, size == 1 ? x[0] : new JsonArray([.. x.Select(v => JsonValue.Create(v!.Value))]));
        }
        if (!GroupShown("site")) d.Remove("site");
        if (cls != 7) d.Remove("yaw_servo");
        if (cls != 10) d.Remove("tilt");
        if (cls is not (8 or 9)) d.Remove("vanes");
        if (isHeli)
        {
            Set(d, "heli.head_type", JsonValue.Create(HeliHeads[Math.Max(0, heliHead.SelectedIndex)]));
            if (cls != 11)
                foreach (var key in new[] { "heli.dual_separation_m", "heli.h_dcp_scaler", "heli.collective_travel_deg" }) Set(d, key, null);
        }
        else
            d.Remove("heli");
        Set(d, "battery.chemistry", chemistry.SelectedIndex > 0 ? JsonValue.Create(Chemistries[chemistry.SelectedIndex].Key) : null);  // LiPo is the default
        if (isHeli) { d.Remove("motor"); d.Remove("prop"); d.Remove("battery"); }  // a plane keeps its propulsion: it gives the level speed
        foreach (var k in new[] { "yaw_servo", "tilt", "vanes", "heli" })
            if (d[k] is JsonObject { Count: 0 }) d.Remove(k);
        d.Remove("wing");
        if (wing)
        {
            var wings = new JsonArray();
            for (var i = 0; i < wingRows.Count; i++)
            {
                var row = wingRows[i];
                var t = row.Extra.DeepClone().AsObject();
                var x = new double?[WingColumns.Length];
                for (var j = 0; j < WingColumns.Length; j++)
                {
                    var raw = (row.Boxes[j].Text ?? "").Trim();
                    if (j is 4 or 5 && raw == "") { x[j] = 0.0; continue; } // dihedral_deg and sweep_deg default to 0
                    x[j] = Number(raw, WingColumns[j].Scale);
                    if (x[j] == null) return (null, $"Wing {i + 1}: enter span, area, weight, angle, dihedral, sweep, and position.");
                }
                t["span_m"] = x[0]!.Value;
                t["area_m2"] = x[1]!.Value;
                t["mass_kg"] = x[2]!.Value;
                t["incidence_deg"] = x[3]!.Value;
                if (Math.Abs(x[4]!.Value) > 1e-9 || row.Extra["dihedral_deg"] != null) t["dihedral_deg"] = x[4]!.Value;
                else t.Remove("dihedral_deg");
                if (Math.Abs(x[5]!.Value) > 1e-9 || row.Extra["sweep_deg"] != null) t["sweep_deg"] = x[5]!.Value;
                else t.Remove("sweep_deg");
                if ((row.Airfoil.Text ?? "").Trim() is { Length: > 0 } foil) t["airfoil"] = foil;
                else t.Remove("airfoil");
                t["position_m"] = new JsonArray([.. x.Skip(6).Select(v => JsonValue.Create(v!.Value))]);
                wings.Add((JsonNode)t);
            }
            d["wings"] = wings;
            d.Remove("surfaces");
            if (vtolKind != null)  // a motor-only tailsitter has none: its hidden rows are not read
            {
                var (surfs, surfErr) = ReadSurfaces();
                if (surfErr != null) return (null, surfErr);
                if (surfs is { Count: > 0 }) d["surfaces"] = surfs;
            }
            if (vtolKind is { Length: > 0 }) Set(d, "vtol.type", JsonValue.Create(vtolKind));
            else d.Remove("vtol");
            if (d["vtol"] is JsonObject vtol)  // a hidden group keeps no values from another VTOL type
            {
                if (!GroupShown("vtol_common")) vtol.Remove("assist_speed_ms");
                if (vtolKind != "quadplane") vtol.Remove("cruise_motor_thrust_n");  // it has no box
                if (!GroupShown("vtol"))
                    foreach (var k in new[] { "tilt_mask", "tilt_type", "tilt_max_deg", "tilt_rate_dps", "tilt_tau_s", "tilt_yaw_angle_deg" })
                        vtol.Remove(k);
            }
        }
        else
        {
            d.Remove("wings"); d.Remove("surfaces"); d.Remove("vtol");
            if (d["aero"] is JsonObject aero)
            {
                foreach (var k in aero.Select(kv => kv.Key).Where(k => k is not ("body_drag_area_m2" or "fin_area_m2" or "fin_position_m")).ToArray()) aero.Remove(k);
                if (aero.Count == 0) d.Remove("aero");
            }
        }

        Set(d, "esc.telemetry", telemetry.IsChecked == true ? JsonValue.Create(true) : null);
        var fastActive = GroupShown("fstrate");
        Set(d, "controller.fast_rate", fastActive ? JsonValue.Create(true) : null);
        if (!fastActive) Set(d, "controller.gyro_rate_hz", null);

        var payload = AsDouble(d["payload"]);
        d.Remove("payload");
        var minMass = AsDouble(Get(d, "mass.min_kg"));
        if (payload != null && minMass != null) Set(d, "mass.max_kg", payload.Value + minMass.Value);
        else Set(d, "mass.max_kg", null);

        var (_, kind, type) = Frames[FrameIdx];
        if (kind == -2)
        {
            d.Remove("frame");
            d.Remove("motors");
        }
        else if (kind == 0 || explicitMotors)
        {
            if (kind == 0) d.Remove("frame");
            else
            {
                Set(d, "frame.class", kind);
                Set(d, "frame.type", type);
                Set(d, "frame.size_m", null);
            }
            var motors = new JsonArray();
            for (var i = 0; i < rows.Count; i++)
            {
                var p = rows[i].Position.Select(b => Number(b.Text, 1000)).ToArray();
                if (p.Any(v => v == null)) return (null, $"Motor {i + 1}: enter forward, right, and down positions in mm.");
                var m = rows[i].Extra.DeepClone().AsObject();
                m["position_m"] = new JsonArray([.. p.Select(v => JsonValue.Create(v!.Value))]);
                m["spin"] = rows[i].Spin.SelectedIndex == 1 ? "cw" : "ccw";
                motors.Add((JsonNode)m);
            }
            d["motors"] = motors;
        }
        else if (isHeli)
        {
            Set(d, "frame.class", kind);
            Set(d, "frame.type", type);
            Set(d, "frame.size_m", null);
            d.Remove("motors");
        }
        else
        {
            Set(d, "frame.class", kind);
            Set(d, "frame.type", type);
            var (ov, ovErr) = ReadOverrides();
            if (ovErr != null) return (null, ovErr);
            if (ov is { Count: > 0 }) d["motors"] = ov;
            else d.Remove("motors");
        }
        if (d["frame"] is JsonObject { Count: 0 }) d.Remove("frame");
        return (d, null);
    }

    (JsonArray? Surfaces, string? Error) ReadSurfaces()
    {
        if (surfaceRows.Count == 0) return (null, null);
        var arr = new JsonArray();
        for (var i = 0; i < surfaceRows.Count; i++)
        {
            var r = surfaceRows[i];
            var wingIdx = Number(r.WingIdx.Text);
            var s0 = Number(r.SpanStart.Text);
            var s1 = Number(r.SpanEnd.Text);
            var chord = Number(r.ChordFrac.Text);
            var maxDeg = Number(r.MaxDeg.Text);
            var tau = Number(r.TauMs.Text, 1000);
            if (wingIdx is null || wingIdx < 1 || wingIdx % 1 != 0 || s0 is null || s1 is null || chord is null || maxDeg is null || tau is null)
                return (null, $"Surface {i + 1}: enter the wing number (from 1), span fraction, chord fraction, max deflection, and servo lag.");
            var s = r.Extra.DeepClone().AsObject();
            s["type"] = SurfaceTypes[Math.Max(0, r.Type.SelectedIndex)];
            s["wing"] = (int)wingIdx.Value - 1;
            s["span_fraction"] = new JsonArray(s0.Value, s1.Value);
            s["chord_fraction"] = chord.Value;
            s["max_deg"] = maxDeg.Value;
            s["tau_s"] = tau.Value;
            arr.Add((JsonNode)s);
        }
        return (arr, null);
    }

    (JsonArray? Overrides, string? Error) ReadOverrides()
    {
        if (overrideRows.Count == 0) return (null, null);
        var arr = new JsonArray();
        for (var i = 0; i < overrideRows.Count; i++)
        {
            var r = overrideRows[i];
            var idx = Number(r.Index.Text);
            if (idx is null || idx < 1 || idx % 1 != 0) return (null, $"Motor override {i + 1}: enter a valid 1-based motor index.");
            var m = r.Extra.DeepClone().AsObject();
            m["index"] = (int)idx.Value;
            (string Key, TextBox Box)[] pairs = [("diameter_in", r.PropIn), ("pitch_in", r.PitchIn), ("blades", r.Blades), ("kv", r.Kv), ("stator_diameter_mm", r.StatorD), ("stator_height_mm", r.StatorH)];
            foreach (var (key, box) in pairs)
            {
                var txt = (box.Text ?? "").Trim();
                if (txt == "") { m.Remove(key); continue; }
                var val = Number(txt);
                if (val is null) return (null, $"Motor override #{(int)idx.Value}: {key} must be a number.");
                m[key] = val.Value;
            }
            if (!r.CantEdited && m["axis"] is JsonArray { Count: 3 } kept && OutSign((int)idx.Value) != r.OutSign && AsDouble(kept[1]) is double ay)
                m["axis"] = new JsonArray(kept[0]?.DeepClone(), -ay, kept[2]?.DeepClone());  // the other side of the frame: the same outward cant mirrors
            if (r.CantEdited || r.Extra["axis"] == null)
            {
                var cantTxt = (r.CantDeg.Text ?? "").Trim();
                if (cantTxt != "")
                {
                    var cant = Number(cantTxt);
                    if (cant is null || Math.Abs(cant.Value) > 85) return (null, $"Motor override #{(int)idx.Value}: cant angle must be between -85° and 85°.");
                    var rad = cant.Value * Math.PI / 180.0;
                    m["axis"] = new JsonArray(0.0, Math.Round(OutSign((int)idx.Value) * Math.Sin(rad), 5), Math.Round(-Math.Cos(rad), 5));
                }
                else m.Remove("axis");
            }
            arr.Add((JsonNode)m);
        }
        return (arr, null);
    }

    internal bool Load(JsonObject d)
    {
        var hasPos = d["motors"] is JsonArray ma && ma.OfType<JsonObject>().Any(m => m["position_m"] != null);
        var hasFrame = d["frame"] is JsonObject;
        int index;
        if (hasFrame)
        {
            var fc = (int?)AsDouble(Get(d, "frame.class"));
            var ft = (int?)AsDouble(Get(d, "frame.type")) ?? 0;
            index = Array.FindIndex(Frames, f => f.Class == fc && f.Type == ft);
        }
        else if (d["heli"] is JsonObject heli)  // spec.py infers the helicopter frame from [heli]
            index = Array.FindIndex(Frames, f => f.Class == (heli["dual_separation_m"] != null ? 11 : 6));
        else if (!hasPos && (d["wings"] != null || d["wing"] != null))
            index = Array.FindIndex(Frames, f => f.Class == -2);
        else
            index = Frames.Length - 1;
        if (index < 0)
        {
            ShowBanner("This frame class/type is not in the dropdown. Use Custom layout or the CLI.", isError: true);
            return false;
        }
        var chem = Get(d, "battery.chemistry");
        var cIdx = chem == null ? 0 : chem is JsonValue cv && cv.TryGetValue(out string? chemKey) ? Array.FindIndex(Chemistries, c => c.Key == chemKey) : -1;
        if (cIdx < 0)
        {
            ShowBanner($"battery.chemistry {chem!.ToJsonString()} is not one of {string.Join(", ", Chemistries.Select(c => c.Key))}.", isError: true);
            return false;
        }
        edits++;
        loading = true;
        try
        {
            placed = ([], -1, "");
            notice = null;  // what an edit of the vehicle before changed
            preset.SelectedIndex = -1;  // the callers that load an example set it again
            motorCatalog.Index = -1;  // a new specification: the motor of the catalog shows again only when it is picked
            propCatalog.Index = batteryCatalog.Index = -1;
            if (d["wing"] is JsonObject one)
            {
                var aero = d["aero"] as JsonObject ?? new JsonObject();
                var wingPanel = one.DeepClone().AsObject();
                foreach (var key in new[] { "cruise_ms", "airspeed_min_ms", "cd0", "body_drag_area_m2" })
                {
                    if (wingPanel[key] is JsonNode v) aero[key] ??= v.DeepClone();
                    wingPanel.Remove(key);
                }
                if (aero.Count > 0) d["aero"] = aero;
                d["wings"] = new JsonArray((JsonNode)wingPanel);
                d.Remove("wing");
            }
            spec = d;
            explicitMotors = hasFrame && hasPos;
            table.Children.Clear(); rows.Clear();
            overrideTable.Children.Clear(); overrideRows.Clear();
            wingTable.Children.Clear(); wingRows.Clear();
            surfaceTable.Children.Clear(); surfaceRows.Clear();
            foreach (var w in (d["wings"] as JsonArray ?? []).OfType<JsonObject>()) AddWing(w);
            foreach (var s in (d["surfaces"] as JsonArray ?? []).OfType<JsonObject>()) AddSurface(s);
            wingCard.IsExpanded = wingRows.Count > 0;
            if (hasPos)
            {
                foreach (var m in (d["motors"] as JsonArray ?? []).OfType<JsonObject>())
                {
                    var extra = m.DeepClone().AsObject();
                    extra.Remove("position_m"); extra.Remove("spin");
                    AddRow([.. (m["position_m"] as JsonArray ?? []).Select(x => (AsDouble(x) ?? 0) * 1000)], Text(m["spin"]) == "cw", extra);
                }
            }
            else if (d["motors"] is JsonArray ovs)
                foreach (var m in ovs.OfType<JsonObject>()) AddOverrideRow(m, d);
            overrideCard.IsExpanded = overrideRows.Count > 0;  // a specification without overrides shows the section closed
            frame.SelectedIndex = index;
            UpdateFrameVisibility();
            var vk = Text(Get(d, "vtol.type"));
            var vIdx = Array.FindIndex(VtolModes, v => v.Kind == vk);
            vtolMode.SelectedIndex = vIdx >= 0 ? vIdx : 0;
            UpdateVtolVisibility();
            var ht = Text(Get(d, "heli.head_type"));
            var hIdx = Array.IndexOf(HeliHeads, ht ?? "fbl");
            heliHead.SelectedIndex = hIdx >= 0 ? hIdx : 0;
            chemistry.SelectedIndex = cIdx;
            for (var i = 0; i < Fields.Length; i++)
            {
                var (_, _, _, path, scale, size, _, _) = Fields[i];
                if (path == "payload")
                {
                    var delta = AsDouble(Get(d, "mass.max_kg")) - AsDouble(Get(d, "mass.min_kg"));
                    boxes[i][0].Text = delta is double v && !double.IsNaN(v) ? Show(v * scale) : "";
                    continue;
                }
                var value = Get(d, path);
                for (var j = 0; j < size; j++)
                    boxes[i][j].Text = AsDouble(size == 1 ? value : value is JsonArray vector ? vector.ElementAtOrDefault(j) : j == 0 ? value : null) is double v && !double.IsNaN(v) ? Show(v * scale) : "";
            }
            fastRate.IsChecked = Flag(Get(d, "controller.fast_rate"));
            telemetry.IsChecked = Flag(Get(d, "esc.telemetry"));
            hasWing.IsChecked = d["wings"] != null;
            UpdateFrameVisibility();
            calibrationWarnings = [];  // those of the vehicle before
            calibratedFromLog = IsCalibrated(d);  // any measured value: inertia, thrust, torque scale or motor lag
            firstFlight.IsChecked = !calibratedFromLog;
            UpdateTuneButtonLabel();
            result.Text = "";
            lastReport = lastSummary = null;
            showingReport = false;
            outputDrawer.IsVisible = false;
            ClearTune();
        }
        finally { loading = false; }  // a throw from the code above must not leave the form locked
        if (Custom || explicitMotors) DrawTable();
        if (autoCheck) { timer.Stop(); timer.Start(); }
        return true;
    }

    static readonly string[] CalibrationPreservingPaths =
        ["payload", "mass.payload_position_m", "battery.capacity_mah", "battery.c_rating", "battery.avionics_w", "battery.avionics_wh", "esc.current_a", "site.altitude_m", "site.temperature_c", "controller.loop_hz", "controller.gyro_rate_hz", "mass.inertia_kgm2", "prop.thrust_max_n", "motor.tau_s", "prop.torque_scale"];

    void OnFieldChanged(string path, TextBox source)
    {
        if (loading) return;
        if (MotorGeometryPaths.Contains(path) && spec["motor"] is JsonObject mot && (mot["resistance_ohm"] != null || mot["no_load_current_a"] != null))
        {
            mot.Remove("resistance_ohm");
            mot.Remove("no_load_current_a");
            ShowNotice("Motor KV/stator changed; hidden measured resistance and no-load current were cleared so estimates update.");
        }
        if (path.StartsWith("motor.")) motorCatalog.Index = -1;  // no longer the catalog motor
        if (path is "battery.mass_kg" or "battery.cells" && spec["battery"] is JsonObject pack) pack.Remove("size_m");  // the hidden size of the pack that a catalog pick or a file gave
        foreach (var (prefix, box) in new[] { ("prop.", propCatalog), ("battery.", batteryCatalog) })
            if (path.StartsWith(prefix)) box.Index = -1;
        Changed(source, clearsCalibration: !CalibrationPreservingPaths.Contains(path));
    }

    void Changed(TextBox? source = null, bool clearsCalibration = true)
    {
        if (loading) return;
        edits++;
        if (preset.SelectedIndex >= 0) { loading = true; preset.SelectedIndex = -1; loading = false; }  // the values are no longer the preset: choosing it again loads it
        result.Text = "";
        lastReport = lastSummary = null;
        showingReport = false;
        outputDrawer.IsVisible = false;
        ClearTune();
        var hasCalibration = IsCalibrated(spec) || calibratedFromLog
            || overrideRows.Select(r => r.Extra).Concat(rows.Select(r => r.Extra)).Any(e => e["tau_s"] != null);
        if (clearsCalibration && hasCalibration)
        {
            foreach (var p in Measured) Set(spec, p, null);
            foreach (var e in overrideRows.Select(r => r.Extra).Concat(rows.Select(r => r.Extra))) { e.Remove("thrust_max_n"); e.Remove("tau_s"); }
            loading = true;
            foreach (var b in Fields.Select((f, i) => (f.Path, i)).Where(f => Measured.Contains(f.Path)).SelectMany(f => boxes[f.i]).Where(b => b != source))
                b.Text = "";
            firstFlight.IsChecked = true;
            calibratedFromLog = false;
            loading = false;
            outputDrawer.IsVisible = true;
            result.Text = "Airframe changed; flight-log calibration values were cleared.";
        }
        UpdateTuneButtonLabel();
        if (Custom || explicitMotors) DrawTable();
        if (autoCheck) { timer.Stop(); timer.Start(); }
    }

    static StackPanel LabeledInput(string label, Control box, string? tip = null)
    {
        AutomationProperties.SetName(box, label);
        var lbl = new TextBlock { Classes = { "muted" }, Text = label, FontSize = 12 };
        if (tip != null) { ToolTip.SetTip(lbl, tip); ToolTip.SetTip(box, tip); }
        return new StackPanel { Spacing = 4, Children = { lbl, box } };
    }

    void AddRow(double[] mm, bool cw, JsonObject? extra = null)
    {
        var position = mm.Concat([0, 0, 0]).Take(3).Select(v => UiTheme.NumericBox(NumericKind.SignedFloat, Show(Math.Round(v, 1)))).ToArray();
        var spin = new ComboBox { ItemsSource = new[] { "CCW", "CW" }, SelectedIndex = cw ? 1 : 0, HorizontalAlignment = HorizontalAlignment.Stretch, MinHeight = 28, FontSize = 12, Padding = new Thickness(4) };
        var number = new TextBlock { VerticalAlignment = VerticalAlignment.Center, Text = $"{rows.Count + 1}", FontWeight = FontWeight.SemiBold, FontSize = 12 };
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("20,*,4,*,4,*,4,70,4,28") };
        var remove = new Button { Content = "×", Padding = new Thickness(8, 4), MinHeight = 28, FontSize = 12 };
        ToolTip.SetTip(remove, "Remove this motor");
        foreach (var (box, name) in position.Cast<Control>().Append(spin).Append(remove).Zip(["X (mm)", "Y (mm)", "Z (mm)", "Spin", "Remove this motor"]))
            AutomationProperties.SetName(box, name);
        Grid.SetColumn(number, 0); Grid.SetColumn(position[0], 1); Grid.SetColumn(position[1], 3); Grid.SetColumn(position[2], 5); Grid.SetColumn(spin, 7); Grid.SetColumn(remove, 9);
        grid.Children.AddRange([number, position[0], position[1], position[2], spin, remove]);
        var row = new MotorRow(new Border { Child = grid, Padding = new Thickness(4), CornerRadius = new CornerRadius(4) }, number, position, spin, extra ?? new JsonObject());
        remove.Click += (_, _) => { table.Children.Remove(row.Row); rows.Remove(row); selected = -1; MotorsChanged(); };
        foreach (var control in grid.Children) control.GotFocus += (_, _) => Select(rows.IndexOf(row));
        foreach (var box in position) box.TextChanging += (_, _) => MotorsChanged();
        spin.SelectionChanged += (_, _) => MotorsChanged();
        rows.Add(row);
        table.Children.Add(row.Row);
    }

    // 1-based spec motor indices with y < 0 (left side) for each standard ArduPilot frame (from ardumorph/frames.py; tests/test_vehicles.py compares them).
    static int[] LeftMotors(int cls, int type) => (cls, type) switch
    {
        (1, 0 or 6) => [2],
        (1, 1 or 2 or 3 or 4 or 5 or 13) => [2, 3],
        (1, 12 or 14 or 18) => [3, 4],
        (1, 19) => [4],
        (2, 0) => [3, 5],
        (2, 1 or 3) => [2, 3, 6],
        (2, 13) => [2, 3, 4],
        (2, 14) => [4, 5, 6],
        (3, 0) => [5, 6, 7],
        (3, 1 or 3) => [2, 5, 6, 7],
        (3, 2) => [1, 3, 5, 8],
        (3, 13) => [2, 3, 4, 5],
        (3, 14) => [5, 6, 7, 8],
        (3, 15) => [1, 3, 4, 8],
        (4, 0) => [2, 5],
        (4, 1 or 2 or 3 or 20) => [2, 3, 5, 8],
        (4, 12 or 18) => [3, 4, 7, 8],
        (4, 14 or 21) => [5, 6, 7, 8],
        (5, 0) => [2, 3],
        (5, 10) => [5, 6],
        (5, 11) => [3, 6],
        (7, 0 or 6) => [2],
        (10, 0) => [2],
        (12, 0) => [9, 10, 11, 12],
        (12, 1) => [7, 8, 9, 10, 11, 12],
        (14, 0) => [7, 8, 9, 10],
        (14, 1) => [6, 7, 8, 9, 10],
        _ => [],
    };

    // A positive cant tilts a motor outward: to the right on the right side, to the left on the left side.
    double OutSign(int number, JsonObject? source = null)
    {
        if (source?["motors"] is JsonArray arr)
        {
            var m = arr.OfType<JsonObject>().FirstOrDefault(o => (int?)AsDouble(o["index"]) == number)
                ?? (number >= 1 && number <= arr.Count ? arr[number - 1] as JsonObject : null);
            if (m?["position_m"] is JsonArray { Count: >= 2 } pos && AsDouble(pos[1]) is double y)
                return y < -1e-6 ? -1.0 : 1.0;
        }
        var (cls, type) = source?["frame"] is JsonObject f && AsDouble(f["class"]) is double fc
            ? ((int)fc, (int)(AsDouble(f["type"]) ?? 0))
            : (Frames[FrameIdx].Class, Frames[FrameIdx].Type);
        return Array.IndexOf(LeftMotors(cls, type), number) >= 0 ? -1.0 : 1.0;
    }

    void AddOverrideRow(JsonObject? m = null, JsonObject? source = null)
    {
        string Str(string k) => AsDouble(m?[k]) is double d ? Show(d) : "";
        var motorNum = (int)(AsDouble(m?["index"]) ?? Math.Max(1, overrideRows.Count + 1));
        var cantInit = "";
        if (m?["axis"] is JsonArray { Count: 3 } ax && AsDouble(ax[1]) is double ay && AsDouble(ax[2]) is double az)
            cantInit = Show(Math.Round(Math.Atan2(OutSign(motorNum, source) * ay, -az) * 180.0 / Math.PI, 1));
        var extra = m?.DeepClone().AsObject() ?? new JsonObject();
        var idx = UiTheme.NumericBox(NumericKind.UnsignedInt, m?["index"]?.ToString() ?? $"{Math.Max(1, overrideRows.Count + 1)}", "#");
        var propIn = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("diameter_in"), "in");
        var pitchIn = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("pitch_in"), "in");
        var blades = UiTheme.NumericBox(NumericKind.UnsignedInt, Str("blades"), "#");
        var cantDeg = UiTheme.NumericBox(NumericKind.SignedFloat, cantInit, "0°");
        var kv = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("kv"), "KV");
        var sd = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("stator_diameter_mm"), "mm");
        var sh = UiTheme.NumericBox(NumericKind.UnsignedFloat, Str("stator_height_mm"), "mm");
        var remove = UiTheme.RemoveButton("Remove");

        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        head.Children.Add(new TextBlock { Text = "Motor override", FontSize = 12, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center });
        Grid.SetColumn(remove, 1); head.Children.Add(remove);

        var r1 = new Grid { ColumnDefinitions = new ColumnDefinitions("64,8,*,8,*,8,*") };
        var i1 = LabeledInput("Motor #", idx, "1-based spec motor index (on Tricopter, index 3 is the rear motor; ArduPilot AP_MotorsTri maps it to MOT_4 / SERVOx_FUNCTION = 36).");
        var i2 = LabeledInput("Prop (in)", propIn, "Override propeller diameter (in) for this motor. Blank inherits default.");
        var i3 = LabeledInput("Pitch (in)", pitchIn, "Override propeller pitch (in) for this motor. Blank scales with diameter.");
        var i4 = LabeledInput("Blades", blades, "Override the number of propeller blades for this motor. Blank inherits default.");
        var j4 = LabeledInput("Cant (°)", cantDeg, "Motor tilt from vertical (deg). Positive tilts outward (e.g. +40° on V-Tail motors 2 and 4), negative tilts inward. Untouched 3D axes are preserved.");
        Grid.SetColumn(i1, 0); Grid.SetColumn(i2, 2); Grid.SetColumn(i3, 4); Grid.SetColumn(i4, 6);
        r1.Children.AddRange([i1, i2, i3, i4]);

        var r2 = new Grid { ColumnDefinitions = new ColumnDefinitions("64,8,*,8,*,8,*") };
        var j1 = LabeledInput("KV", kv, "Override motor KV (RPM/V) for this motor.");
        var j2 = LabeledInput("Stator D", sd, "Override motor stator diameter (mm). Used to estimate resistance and motor mass.");
        var j3 = LabeledInput("Stator H", sh, "Override motor stator height (mm). Used to estimate resistance and motor mass.");
        Grid.SetColumn(j1, 0); Grid.SetColumn(j2, 2); Grid.SetColumn(j3, 4); Grid.SetColumn(j4, 6);
        r2.Children.AddRange([j1, j2, j3, j4]);
        PartBox motor = new("Motor", "Override motor from the catalog"), prop = new("Propeller", "Override propeller from the catalog");
        motor.Margin = prop.Margin = default;

        var content = new StackPanel { Spacing = UiTheme.SpaceSm, Children = { head, motor, prop, r1, r2 } };
        var box = new Border
        {
            Classes = { "subpanel" }, CornerRadius = UiTheme.Radius, BorderThickness = new Thickness(1),
            Padding = UiTheme.PadSubPanel, Background = UiTheme.SubPanelBg(darkMode), BorderBrush = UiTheme.Hairline(darkMode),
            Child = content,
        };
        var row = new OverrideRow(motor, prop, idx, propIn, pitchIn, blades, kv, sd, sh, cantDeg, extra) { OutSign = OutSign(motorNum, source) };
        remove.Click += (_, _) => { overrideTable.Children.Remove(box); overrideRows.Remove(row); Changed(); };
        cantDeg.TextChanging += (_, _) => { if (!loading) row.CantEdited = true; Changed(); };
        idx.TextChanging += (_, _) => Changed();
        WireOverride(row);
        overrideRows.Add(row);
        overrideTable.Children.Add(box);
    }

    void AddWing(JsonObject? w = null)
    {
        var extra = w?.DeepClone().AsObject() ?? new JsonObject();
        double?[] x = w == null ? new double?[WingColumns.Length]
            : [.. WingColumns.Take(6).Select(c => AsDouble(w[c.Key])), .. (w["position_m"] as JsonArray ?? [null, null, null]).Select(AsDouble)];
        NumericKind[] kinds = [NumericKind.UnsignedFloat, NumericKind.UnsignedFloat, NumericKind.UnsignedFloat,
                               NumericKind.SignedFloat, NumericKind.SignedFloat, NumericKind.SignedFloat,
                               NumericKind.SignedFloat, NumericKind.SignedFloat, NumericKind.SignedFloat];
        var wingBoxes = WingColumns.Select((c, j) => UiTheme.NumericBox(kinds[j], x.ElementAtOrDefault(j) is double v ? Show(v * c.Scale) : (j is 4 or 5 ? "0" : ""))).ToArray();
        var remove = UiTheme.RemoveButton("Remove");

        var title = new TextBlock { Text = $"Wing {wingRows.Count + 1}", FontSize = 12, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center };
        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        head.Children.Add(title);
        Grid.SetColumn(remove, 1); head.Children.Add(remove);

        var r1 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*") };
        (string Label, string Tip)[] l1 =
        [
            ("Span (mm)", "Tip-to-tip wingspan (mm)."),
            ("Area (m²)", "Planform wing area in square metres (span × mean chord)."),
            ("Mass (g)", "Mass of this wing panel (g)."),
        ];
        for (var j = 0; j < 3; j++) { var c = LabeledInput(l1[j].Label, wingBoxes[j], l1[j].Tip); Grid.SetColumn(c, j * 2); r1.Children.Add(c); }

        var r2 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*") };
        (string Label, string Tip)[] l2 =
        [
            ("Angle (°)", "Wing chord incidence relative to the hover rotor plane (deg): ~0–5° for planes/QuadPlanes, 45–90° for tailsitters."),
            ("Dihedral (°)", "Wing dihedral angle (deg): 0° horizontal, ±35° V-tail, 90° vertical stabilizer."),
            ("Sweep (°)", "Wing sweepback angle (deg): positive sweeps wing tips aft (typical 15–30° on flying wings)."),
        ];
        for (var j = 0; j < 3; j++) { var c = LabeledInput(l2[j].Label, wingBoxes[3 + j], l2[j].Tip); Grid.SetColumn(c, j * 2); r2.Children.Add(c); }

        var r3 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*") };
        (string Label, string Tip)[] l3 =
        [
            ("Fwd (mm)", "Quarter-chord mid-span forward offset from empty CG (+X forward, mm)."),
            ("Right (mm)", "Quarter-chord mid-span lateral offset from empty CG (+Y right, mm)."),
            ("Down (mm)", "Quarter-chord mid-span vertical offset from empty CG (+Z down, mm)."),
        ];
        for (var j = 0; j < 3; j++) { var c = LabeledInput(l3[j].Label, wingBoxes[6 + j], l3[j].Tip); Grid.SetColumn(c, j * 2); r3.Children.Add(c); }

        var airfoil = UiTheme.NameBox(w?["airfoil"]?.ToString(), "Symmetrical");
        var section = new Canvas { Width = SectionWidth, Height = SectionHeight, VerticalAlignment = VerticalAlignment.Bottom };
        var values = UiTheme.Hint("");
        var r4 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,2*") };
        r4.Children.Add(LabeledInput("Airfoil", airfoil, "NACA airfoil with 4 or 5 digits, for example 2412, 4412 or 23012. The number gives the shape. Blank is a symmetrical airfoil."));
        Grid.SetColumn(section, 2); r4.Children.Add(section);

        var box = new Border
        {
            Classes = { "subpanel" }, CornerRadius = UiTheme.Radius, BorderThickness = new Thickness(1),
            Padding = UiTheme.PadSubPanel, Background = UiTheme.SubPanelBg(darkMode), BorderBrush = UiTheme.Hairline(darkMode),
            Child = new StackPanel { Spacing = UiTheme.SpaceSm, Children = { head, r1, r2, r3, r4, values } },
        };
        var row = new WingRow(box, title, wingBoxes, airfoil, section, values, extra);
        airfoil.TextChanging += (_, _) => Changed();
        remove.Click += (_, _) =>
        {
            var gone = wingRows.IndexOf(row) + 1;
            wingTable.Children.Remove(box);
            wingRows.Remove(row);
            foreach (var s in surfaceRows)  // the surfaces stay on their wings. One without its wing is blank: an error until the user corrects it
                if (Number(s.WingIdx.Text) is { } on && on >= gone) s.WingIdx.Text = on == gone ? "" : Show(on - 1);
            for (var k = 0; k < wingRows.Count; k++) wingRows[k].Header.Text = $"Wing {k + 1}";
            Changed();
        };
        foreach (var b in wingBoxes) b.TextChanging += (_, _) => Changed();
        wingRows.Add(row);
        wingTable.Children.Add(box);
    }

    void AddSurface(JsonObject? s = null)
    {
        var extra = s?.DeepClone().AsObject() ?? new JsonObject();
        var kind = Text(s?["type"]) ?? "aileron";
        var typeIdx = Array.IndexOf(SurfaceTypes, kind);
        var typeBox = new ComboBox
        {
            ItemsSource = SurfaceTypes, SelectedIndex = typeIdx >= 0 ? typeIdx : 0,
            HorizontalAlignment = HorizontalAlignment.Stretch, MinHeight = 28, FontSize = 12, Padding = new Thickness(8, 4),
        };
        var span = s?["span_fraction"] as JsonArray;
        string Val(string k, double scale = 1, string def = "") => AsDouble(s?[k]) is double d ? Show(d * scale) : def;
        var wingIdx = UiTheme.NumericBox(NumericKind.UnsignedInt, Show((AsDouble(s?["wing"]) ?? 0) + 1), "1");
        var span0 = UiTheme.NumericBox(NumericKind.UnsignedFloat, span is { Count: 2 } && AsDouble(span[0]) is double s0 ? Show(s0) : "0.45", "0.45");
        var span1 = UiTheme.NumericBox(NumericKind.UnsignedFloat, span is { Count: 2 } && AsDouble(span[1]) is double s1 ? Show(s1) : "0.9", "0.9");
        var chord = UiTheme.NumericBox(NumericKind.UnsignedFloat, Val("chord_fraction", 1, "0.25"), "0.25");
        var maxDeg = UiTheme.NumericBox(NumericKind.UnsignedFloat, Val("max_deg", 1, "20"), "20");
        var tauMs = UiTheme.NumericBox(NumericKind.UnsignedFloat, Val("tau_s", 1000, "40"), "40");
        var remove = UiTheme.RemoveButton("Remove");

        var head = new Grid { ColumnDefinitions = new ColumnDefinitions("*,Auto") };
        head.Children.Add(new TextBlock { Text = "Control surface", FontSize = 12, FontWeight = FontWeight.SemiBold, VerticalAlignment = VerticalAlignment.Center });
        Grid.SetColumn(remove, 1); head.Children.Add(remove);

        var r1 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,6,62,6,62,6,62") };
        var c1 = LabeledInput("Type", typeBox, "Surface function: aileron, elevator, rudder, elevon, or ruddervator.");
        var c2 = LabeledInput("Wing #", wingIdx, "The number in the heading of the wing: 1 is the first wing.");
        var c3 = LabeledInput("Span 0", span0, "Inboard span fraction (0..1).");
        var c4 = LabeledInput("Span 1", span1, "Outboard span fraction (0..1).");
        Grid.SetColumn(c1, 0); Grid.SetColumn(c2, 2); Grid.SetColumn(c3, 4); Grid.SetColumn(c4, 6);
        r1.Children.AddRange([c1, c2, c3, c4]);

        var r2 = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*") };
        var d1 = LabeledInput("Chord frac", chord, "Control surface chord / wing chord (e.g. 0.25).");
        var d2 = LabeledInput("Max (°)", maxDeg, "Maximum deflection angle (deg).");
        var d3 = LabeledInput("Servo (ms)", tauMs, "Control surface servo lag (ms).");
        Grid.SetColumn(d1, 0); Grid.SetColumn(d2, 2); Grid.SetColumn(d3, 4);
        r2.Children.AddRange([d1, d2, d3]);

        var box = new Border
        {
            Classes = { "subpanel" }, CornerRadius = UiTheme.Radius, BorderThickness = new Thickness(1),
            Padding = UiTheme.PadSubPanel, Background = UiTheme.SubPanelBg(darkMode), BorderBrush = UiTheme.Hairline(darkMode),
            Child = new StackPanel { Spacing = UiTheme.SpaceSm, Children = { head, r1, r2 } },
        };
        var row = new SurfaceRow(box, typeBox, wingIdx, span0, span1, chord, maxDeg, tauMs, extra);
        remove.Click += (_, _) => { surfaceTable.Children.Remove(box); surfaceRows.Remove(row); UpdateModelOnlyBanner(); Changed(); };
        typeBox.SelectionChanged += (_, _) => Changed();
        foreach (var b in new[] { wingIdx, span0, span1, chord, maxDeg, tauMs }) b.TextChanging += (_, _) => Changed();
        surfaceRows.Add(row);
        surfaceTable.Children.Add(box);
        if (!loading) UpdateModelOnlyBanner();
    }

    void EnsureDefaultSurfaces()
    {
        if (wingRows.Count >= 2)
        {
            AddSurface(JsonNode.Parse("""{"type":"aileron","wing":0,"span_fraction":[0.45,0.9],"chord_fraction":0.25,"max_deg":20,"tau_s":0.04}""")!.AsObject());
            AddSurface(JsonNode.Parse("""{"type":"elevator","wing":1,"span_fraction":[0.0,0.95],"chord_fraction":0.35,"max_deg":22,"tau_s":0.04}""")!.AsObject());
            if (wingRows.Count >= 3)
                AddSurface(JsonNode.Parse("""{"type":"rudder","wing":2,"span_fraction":[0.0,0.95],"chord_fraction":0.35,"max_deg":25,"tau_s":0.04}""")!.AsObject());
        }
        else
        {
            AddSurface(JsonNode.Parse("""{"type":"elevon","wing":0,"span_fraction":[0.3,0.9],"chord_fraction":0.25,"max_deg":22,"tau_s":0.04}""")!.AsObject());
        }
    }

    internal void SetFieldForTest(string path, string text, int component = 0)
    {
        var idx = Array.FindIndex(Fields, f => f.Path == path);
        if (idx < 0) throw new ArgumentException($"Unknown field path: {path}");
        boxes[idx][component].Text = text;
        OnFieldChanged(path, boxes[idx][component]);
    }

    internal void SetVtolModeForTest(string? kind)
    {
        hasWing.IsChecked = true;
        var idx = Array.FindIndex(VtolModes, v => v.Kind == kind);
        if (idx < 0) throw new ArgumentException($"Unknown VTOL kind: {kind}");
        vtolMode.SelectedIndex = idx;
    }

    internal string[] SurfaceWingsForTest => [.. surfaceRows.Select(s => s.WingIdx.Text ?? "")];
    internal string FrameNameForTest => Frames[FrameIdx].Name;
    internal string FactsForTest => facts.Text ?? "";
    internal void RemoveWingForTest(int i) => ((Grid)((StackPanel)wingRows[i].Row.Child!).Children[0]).Children.OfType<Button>().Single().RaiseEvent(new(Button.ClickEvent));
    internal void SetFrameSelectedIndexForTest(int idx) => frame.SelectedIndex = idx;
    internal void SelectMotorForTest(int i) => Select(i);
    internal void ApplyMotorForTest(JsonObject m) => ApplyMotor(m);

    internal void SetFrameByClassForTest(int cls, int type = 0)
    {
        var idx = Array.FindIndex(Frames, f => f.Class == cls && f.Type == type);
        if (idx < 0) throw new ArgumentException($"Unknown frame class/type: {cls}/{type}");
        frame.SelectedIndex = idx;
    }

    internal void SetFirstFlightForTest(bool value) => firstFlight.IsChecked = value;
    internal void SetSportForTest(bool value) => sport.IsChecked = value;
    internal bool SportVisibleForTest => sport.IsVisible;
    internal void SetTelemetryForTest(bool value) => telemetry.IsChecked = value;
    internal void SetHasWingForTest(bool value) => hasWing.IsChecked = value;
    internal bool FirstFlightCheckedForTest => firstFlight.IsChecked == true;
    internal bool CalibrateEnabledForTest => calibrateBtn.IsEnabled;
    internal bool FastRateEnabledForTest => fastRate.IsEnabled;
    internal bool FastRateCheckedForTest => fastRate.IsChecked == true;
    internal bool HasWingEnabledForTest => hasWing.IsEnabled;
    internal string TuneButtonTextForTest => (string?)tune.Content ?? "";
    internal string ResultTextForTest => string.Join("\n", result.Text, lastSummary);
    internal bool ModelOnlyBannerVisibleForTest => modelOnlyBanner.IsVisible;
    internal string HudTextForTest => string.Join(", ", statItems.Select(s => $"{s.Label} {s.Value}"));
    internal string SafetyTextForTest => string.Join("\n", safetyText);
    internal bool TuneTabSelectedForTest => tabs.SelectedItem == tuneTab;
    internal string[] TuneTextsForTest => [.. tunePanel.GetLogicalDescendants().OfType<TextBlock>().Select(t => t.Text ?? t.Inlines?.Text ?? "")];
    internal void SelectGainPointForTest(int i) { gainPoint = i; renderTune?.Invoke(); }
    internal void ToggleReportForTest() { showingReport = !showingReport; renderTune?.Invoke(); }
    internal int ChartLinesForTest => chart.Children.OfType<Avalonia.Controls.Shapes.Polyline>().Count();
    internal bool MarginWarnForTest => marginWarn;
    internal void ToggleThemeForTest() { darkMode = !darkMode; ApplyTheme(); }
    internal Color? AboutColorForTest => (about.Foreground as ISolidColorBrush)?.Color;
    internal bool ExportIsPrimaryForTest => tunePanel.GetLogicalDescendants().OfType<ContentControl>()
        .First(c => c.Content is string text && text.StartsWith("Export tune", StringComparison.Ordinal))
        .Resources.TryGetResource("SplitButtonBackground", null, out var bg) && bg is ISolidColorBrush b && b.Color == ((ISolidColorBrush)UiTheme.PrimaryBg(darkMode)).Color;
    internal bool DrawingVisibleForTest => drawing.IsVisible;
    internal string[] DrawingTextsForTest => [.. drawing.Children.OfType<TextBlock>().Select(t => t.Text ?? "")];
    internal bool OutputDrawerVisibleForTest => outputDrawer.IsVisible;
    internal System.Threading.Tasks.Task InvokeCheckForTest() => Check();
    internal System.Threading.Tasks.Task InvokeTuneForTest() => Tune();
    internal async System.Threading.Tasks.Task PickMotorForTest(int i) { await LoadPart(motorCatalog, "motors"); motorCatalog.Pick(motorCatalog.Names[i]); }
    internal int CatalogSelectedForTest => motorCatalog.Index;
    internal async System.Threading.Tasks.Task PickPartForTest(bool battery, int i)
    {
        var box = battery ? batteryCatalog : propCatalog;
        await LoadPart(box, battery ? "batteries" : "props");
        box.Pick(box.Names[i]);
    }
    internal string[] CatalogNamesForTest => motorCatalog.Names;
    internal void ApplyCalibrationForTest(JsonNode r) => ApplyCalibration(r);
    internal System.Threading.Tasks.Task InvokeUploadForTest(string device, JsonObject files) => UploadTo(device, files);
    internal System.Threading.Tasks.Task InvokeCompareForTest(string device, JsonObject files) => CompareWith(device, files);
    internal System.Threading.Tasks.Task InvokeUndoForTest(string device) => CompareUndo(device);
    internal System.Threading.Tasks.Task ConfirmUploadForTest() => uploadNow!();
    internal string? UploadButtonForTest => uploadButton.IsVisible ? (string?)uploadButton.Content : null;
    internal System.Threading.Tasks.Task OpenExportMenuForTest() => openUploadMenu?.Invoke() ?? System.Threading.Tasks.Task.CompletedTask;
    internal (int Number, string Letter)[] ShownMotorsForTest => [.. shown.Select((m, i) => (m.Number > 0 ? m.Number : i + 1, m.TestLetter))];
    internal string OverrideCantForTest(int row) => overrideRows[row].CantDeg.Text ?? "";
    internal void SetOverrideIndexForTest(int row, string text) { overrideRows[row].Index.Text = text; Changed(); }
    internal void SetOverrideCantForTest(int row, string text) { overrideRows[row].CantDeg.Text = text; overrideRows[row].CantEdited = true; Changed(); }

    void MotorsChanged()
    {
        if (loading) return;
        if (Custom) spec.Remove("frame");
        for (var i = 0; i < rows.Count; i++) rows[i].Number.Text = $"{i + 1}";
        Changed();
    }
}
