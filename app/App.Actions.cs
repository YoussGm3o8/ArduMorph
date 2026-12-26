// IPC calls to ardumorph/app.py, HUD telemetry readout, and toolbar command handlers.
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
using Avalonia.LogicalTree;
using Avalonia.Platform.Storage;
using Avalonia.Threading;

namespace ArduMorph;

public partial class MainView
{
    bool factsIsError;

    static string Capitalize(string s) => s.Length == 0 ? s : char.ToUpperInvariant(s[0]) + s[1..];

    static string[] NamesOf(JsonArray list) => [.. list.Select(m => (string)m!["name"]!)];

    void TellMisses(PartBox box, string part) => box.NotFound += words =>
    {
        outputDrawer.IsVisible = true;
        result.Text = $"No {part} in the catalog has \"{words}\" in its name. Try fewer words, or type the values in the fields.";
    };

    // The motor values replace the motor table; the propeller and the battery stay. A calibration of the old motor is cleared.
    void ApplyMotor(JsonObject m)
    {
        var (d, error) = Read();
        if (d == null)
        {
            motorCatalog.Index = -1;  // not applied: the same motor can be picked again
            outputDrawer.IsVisible = true; result.Text = error; return;
        }
        var motor = new JsonObject();
        foreach (var key in new[] { "kv", "stator_diameter_mm", "stator_height_mm", "resistance_ohm", "no_load_current_a", "mass_kg" })
            if (m[key] is JsonNode v) motor[key] = v.DeepClone();
        d["motor"] = motor;
        foreach (var p in Measured) Set(d, p, null);  // the flight-log calibration is for the old motor
        if (d["motors"] is JsonArray rowsJson)
            foreach (var e in rowsJson.OfType<JsonObject>()) { e.Remove("thrust_max_n"); e.Remove("tau_s"); }
        if (!LoadParts(d, motorCatalog, Array.IndexOf(motorCatalog.Names, (string?)m["name"]))) return;
        TellMotor(m, AsDouble(Get(d, "battery.cells")));
    }

    void TellMotor(JsonObject m, double? cells)
    {
        var lo = AsDouble(m["cells_min"]);
        var hi = AsDouble(m["cells_max"]);
        var range = lo > 14 ? $"\nWarning: This motor needs {lo:0} cells. ArduMorph tunes a vehicle with 14 cells at most."
            : lo != null && hi != null && cells != null && (cells < lo || cells > hi)
            ? $"\nWarning: the maker gives {lo:0} to {hi:0} cells for this motor; the battery has {cells:0}." : "";
        outputDrawer.IsVisible = true;
        result.Text = $"Motor: {(string?)m["name"]}. Values from {(string?)m["source"]}." + (m["notes"] is JsonNode n ? $"\nNote: {(string?)n}" : "") + range;
    }

    // Load clears the names of the three parts. A pick changes one part, so the two other names are still correct.
    bool LoadParts(JsonObject d, PartBox picked, int index)
    {
        var names = new[] { motorCatalog, propCatalog, batteryCatalog }.Select(b => (Box: b, Index: b == picked ? index : b.Index)).ToArray();
        var inRows = overrideRows.Select(r => (r.Motor.Index, r.Prop.Index)).ToArray();
        if (!Load(d)) { picked.Index = -1; return false; }
        foreach (var (box, i) in names) box.Index = i;
        foreach (var (r, (motor, prop)) in overrideRows.Zip(inRows)) (r.Motor.Index, r.Prop.Index) = (motor, prop);
        return true;
    }

    async Task LoadPart(PartBox box, string kind)
    {
        if (!parts.ContainsKey(kind))
        {
            var (r, error) = await (kind == "motors" ? Call("motors", []) : Call("parts", [JsonValue.Create(kind)]));
            if (r is not JsonArray list) throw new InvalidOperationException(error ?? $"The {kind} catalog did not load.");  // the next opening tries again
            parts[kind] = list;
        }
        if (box.Names.Length == 0) box.Names = NamesOf(parts[kind]);
    }

    // A propeller or battery from the catalog: its values replace the keys of one table, the keys in clear go (voltages that
    // the chemistry sets), the flight-log calibration of the old parts goes, and the rest of the table (the battery position) stays.
    void WirePart(PartBox box, string kind, string table, string[] keys, string[] clear, string tip)
    {
        ToolTip.SetTip(box, tip);
        box.Fill = () => Safe(() => LoadPart(box, kind));
        box.Picked += i =>
        {
            var m = parts[kind][i]!.AsObject();
            var (d, error) = Read();
            if (d == null)
            {
                box.Index = -1;  // not applied: the same part can be picked again
                outputDrawer.IsVisible = true; result.Text = error; return;
            }
            var t = d[table] as JsonObject ?? new JsonObject();
            d[table] = t;
            foreach (var key in keys.Concat(clear)) t.Remove(key);
            foreach (var key in keys)
                if (m[key] is JsonNode v) t[key] = v.DeepClone();
            foreach (var path in Measured) Set(d, path, null);  // measured with the old parts
            if (d["motors"] is JsonArray rows)
                foreach (var e in rows.OfType<JsonObject>()) { e.Remove("thrust_max_n"); e.Remove("tau_s"); }
            if (LoadParts(d, box, i)) TellPart(table == "prop" ? "Propeller" : "Battery", m);
        };
    }

    void TellPart(string part, JsonObject m)
    {
        outputDrawer.IsVisible = true;
        result.Text = $"{part}: {(string?)m["name"]}. Values from {(string?)m["source"]}, "
            + (m["library"] != null ? "through OpenCopterCalc (github.com/TotallyNotAHackerTrustMeIAmADolphin/opencoptercalc, MIT)"
                : "through FPV-DB (fpv-db.com, CC BY 4.0, https://creativecommons.org/licenses/by/4.0/)") + ", changed to the units of ArduMorph.";
    }

    // The catalogs of one motor override. A pick fills the fields of the row; the values without a field go to Extra. An edit
    // by hand is another part: the name and the values without a field go.
    void WireOverride(OverrideRow r)
    {
        (string Key, string From)[] hiddenMotor = [("resistance_ohm", "resistance_ohm"), ("no_load_current_a", "no_load_current_a"), ("motor_mass_kg", "mass_kg"), ("mass_kg", "")];
        (string Key, string From)[] hiddenProp = [("prop_mass_kg", "mass_kg")];
        void Wire(PartBox box, Func<JsonArray> list, (TextBox Box, string Key)[] fields, (string Key, string From)[] hidden, Action<JsonObject> tell)
        {
            box.Picked += i =>
            {
                var m = list()[i]!.AsObject();
                loading = true;
                foreach (var (field, key) in fields) field.Text = AsDouble(m[key]) is double v ? Show(v) : "";
                loading = false;
                foreach (var (key, from) in hidden)
                    if (m[from] is JsonNode v) r.Extra[key] = v.DeepClone(); else r.Extra.Remove(key);
                Changed();
                tell(m);
            };
            foreach (var (field, _) in fields)
                field.TextChanging += (_, _) =>
                {
                    if (loading) return;
                    if (hidden.Count(h => r.Extra.Remove(h.Key)) > 0)
                        ShowNotice("Motor override changed; hidden values of the old part were cleared so estimates update.");
                    box.Index = -1;
                    Changed();
                };
        }
        r.Motor.Fill = () => Safe(() => LoadPart(r.Motor, "motors"));
        r.Prop.Fill = () => Safe(() => LoadPart(r.Prop, "props"));
        if (parts.TryGetValue("motors", out var motors)) r.Motor.Names = NamesOf(motors);
        if (parts.TryGetValue("props", out var props)) r.Prop.Names = NamesOf(props);
        TellMisses(r.Motor, "motor");
        TellMisses(r.Prop, "propeller");
        Wire(r.Motor, () => parts["motors"], [(r.Kv, "kv"), (r.StatorD, "stator_diameter_mm"), (r.StatorH, "stator_height_mm")], hiddenMotor,
            m => TellMotor(m, Read().Item1 is { } d ? AsDouble(Get(d, "battery.cells")) : null));
        Wire(r.Prop, () => parts["props"], [(r.PropIn, "diameter_in"), (r.PitchIn, "pitch_in"), (r.Blades, "blades")], hiddenProp, m => TellPart("Propeller", m));
    }

    string? notice;  // what the last edit also changed. The check after the edit shows it above its warnings

    void ShowNotice(string text)
    {
        notice = text;
        ShowBanner(text, isError: false);
    }

    void ShowBanner(string? text, bool isError)
    {
        factsIsError = isError;
        factsBanner.IsVisible = !string.IsNullOrWhiteSpace(text);
        facts.Text = text ?? "";
        factsBanner.Background = isError ? UiTheme.ErrBg(darkMode) : UiTheme.WarnBg(darkMode);
        facts.Foreground = isError ? UiTheme.ErrFg(darkMode) : UiTheme.WarnFg(darkMode);
    }

    async Task<(JsonNode? Result, string? Error)> Call(string name, JsonNode?[] arguments, byte[]? log = null, CancellationToken stop = default)
    {
        var (result, error, _) = await Ask(name, arguments, log, stop);
        return (result, error);
    }

    // Fields: the paths in the specification that the error is about
    async Task<(JsonNode? Result, string? Error, string[] Fields)> Ask(string name, JsonNode?[] arguments, byte[]? log = null, CancellationToken stop = default)
    {
        var reply = JsonNode.Parse(await App.Tuner(name, new JsonArray(arguments).ToJsonString(), log, x => Dispatcher.UIThread.Post(() => bar.Value = x), stop))!;
        return (reply["result"], reply["details"] is { } details ? $"{reply["error"]}\n{details}" : (string?)reply["error"], [.. (reply["fields"] as JsonArray ?? []).Select(f => (string)f!)]);
    }

    // Each number box that is in use, with its path in the specification. Required: a blank box is an error.
    IEnumerable<(TextBox Box, string Path, double Scale, bool Required)> Inputs()
    {
        for (var i = 0; i < Fields.Length; i++)
        {
            var (group, path, scale) = (Fields[i].Group, Fields[i].Path, Fields[i].Scale);
            if (!GroupShown(group)) continue;
            var some = boxes[i].Any(b => !string.IsNullOrWhiteSpace(b.Text));  // all the numbers of a vector, or none
            foreach (var box in boxes[i]) yield return (box, path == "payload" ? "mass.max_kg" : path, scale, some);
        }
        for (var i = 0; i < (Custom || explicitMotors ? rows.Count : 0); i++)
            foreach (var box in rows[i].Position) yield return (box, $"motors[{i}].position_m", 1000, true);
        for (var i = 0; i < (Custom || explicitMotors ? 0 : overrideRows.Count); i++)
        {
            var r = overrideRows[i];
            var motor = $"motors[{(Number(r.Index.Text) ?? 0) - 1}].";
            yield return (r.Index, $"motors[{i}].index", 1, true);
            foreach (var (box, key) in new[] { (r.PropIn, "diameter_in"), (r.PitchIn, "pitch_in"), (r.Blades, "blades"), (r.Kv, "kv"), (r.StatorD, "stator_diameter_mm"), (r.StatorH, "stator_height_mm"), (r.CantDeg, "axis") })
                yield return (box, motor + key, 1, false);
        }
        if (!GroupShown("wing")) yield break;
        foreach (var (row, i) in wingRows.Select((r, i) => (r, i))) yield return (row.Airfoil, $"wings[{i}].airfoil", 1, false);
        for (var i = 0; i < wingRows.Count; i++)
            for (var j = 0; j < WingColumns.Length; j++)
                yield return (wingRows[i].Boxes[j], $"wings[{i}].{WingColumns[j].Key}", WingColumns[j].Scale, j is not (4 or 5));
        for (var i = 0; i < (VtolKind() != null ? surfaceRows.Count : 0); i++)
        {
            var r = surfaceRows[i];
            foreach (var (box, key) in new[] { (r.WingIdx, "wing"), (r.SpanStart, "span_fraction"), (r.SpanEnd, "span_fraction"), (r.ChordFrac, "chord_fraction"), (r.MaxDeg, "max_deg"), (r.TauMs, "tau_s") })
                yield return (box, $"surfaces[{i}].{key}", 1, true);
        }
    }

    // A red line on the fields of an error and on the fields with no number. A screen reader reads the reason.
    void MarkWrong(string? problem, string[] paths)
    {
        var wrong = new Dictionary<TextBox, string>();
        if (problem != null)
            foreach (var (box, path, scale, required) in Inputs().Where(x => x.Box.IsEnabled))
                if (!path.EndsWith("].airfoil") && (string.IsNullOrWhiteSpace(box.Text) ? required : Number(box.Text, scale) == null)) wrong[box] = "Enter a number.";
                else if (path.EndsWith("].index") && Number(box.Text) is not >= 1 || path.EndsWith("].axis") && Math.Abs(Number(box.Text) ?? 0) > 85) wrong[box] = problem;  // the limits of ReadOverrides
                else if (paths.Contains(path)) wrong[box] = problem;
        foreach (var box in marked.Where(b => !wrong.ContainsKey(b)))
        {
            box.Classes.Remove("wrong");
            Avalonia.Automation.AutomationProperties.SetHelpText(box, "");
        }
        foreach (var (box, why) in wrong)
        {
            if (!marked.Contains(box))
                foreach (var section in box.GetLogicalAncestors().OfType<Expander>()) section.IsExpanded = true;  // a mark in a closed section shows nothing
            box.Classes.Set("wrong", true);
            Avalonia.Automation.AutomationProperties.SetHelpText(box, why);
        }
        marked = [.. wrong.Keys];
    }

    async Task<(JsonNode? Result, string? Error)> Long(string name, JsonNode?[] arguments, bool steps = true, byte[]? log = null)
    {
        var (result, error, _) = await LongAsk(name, arguments, steps, log);
        return (result, error);
    }

    async Task<(JsonNode? Result, string? Error, string[] Fields)> LongAsk(string name, JsonNode?[] arguments, bool steps = true, byte[]? log = null)
    {
        if (!tune.IsEnabled) return (null, "Wait until the current operation ends.", []);
        tune.IsEnabled = false;
        outputDrawer.IsVisible = true;
        uploadButton.IsVisible = false;  // an upload that waits for a click belongs to the operation before this one
        bar.IsVisible = true;
        bar.IsIndeterminate = !steps;
        bar.Value = 0;
        stop.IsVisible = Desktop;
        tune.IsVisible = !Desktop;  // Stop takes the place of the tune button, so the toolbar keeps its width
        try { return await Ask(name, arguments, log, stopping.Token); }
        finally
        {
            var old = stopping;
            stopping = new CancellationTokenSource();
            old.Dispose();
            tune.IsEnabled = true;
            bar.IsVisible = stop.IsVisible = false;
            tune.IsVisible = true;
        }
    }

    async Task Check()
    {
        var mine = ++round;
        var cts = new CancellationTokenSource();
        var prev = Interlocked.Exchange(ref checkCts, cts);
        if (prev != null)
            try { prev.Cancel(); } catch (ObjectDisposedException) { }
        try
        {
            var token = cts.Token;
            var seen = edits;
            var (d, error) = Read();
            var (c, problem, wrong) = d == null ? (null, error, []) : await Ask("check", [d], stop: token);
            if (mine != round || seen != edits || token.IsCancellationRequested) return;  // an edit in the meantime: its own check comes
            MarkWrong(c == null ? problem : null, wrong);
            (shownWings, wingSections) = (d?["wings"] as JsonArray, c?["wings"] as JsonArray);
            DrawSections();
            if (c == null)
            {
                ShowStats(Frames[FrameIdx].Class == -2 ? [("Vehicle", "Fixed-wing plane", "")] : [("Hover throttle", "—", HoverNote), ("Thrust to weight", "—", LiftNote)]);
                ShowBanner(problem, isError: true);
                (current, checkedEdits) = (null, seen);
                RenderCompare();
                foreach (var b in boxes) if (b[0].PlaceholderText == "auto") b[0].PlaceholderText = null;  // a blank required field must not read "auto"
                if (!Custom && !explicitMotors) Draw([], 0.254, false, false);
                return;
            }
            var items = new List<(string, string, string)>();
            if (Frames[FrameIdx].Class == -2)  // no lift rotors: no hover throttle or thrust/weight
                items.Add(("Vehicle", "Fixed-wing plane", ""));
            else
            {
                double[] hover = [.. c["hover"]!.AsArray().Select(x => (double)x!)], lift = [.. c["thrust_to_weight"]!.AsArray().Select(x => (double)x!)];
                items.Add(("Hover throttle", Math.Abs(hover[0] - hover[1]) < 0.005 ? $"{hover[0]:0%}" : $"{hover[0] * 100:0}–{hover[1]:0%}", HoverNote));
                items.Add(("Thrust to weight", Math.Abs(lift[0] - lift[1]) < 0.05 ? $"{lift[0]:0.0}×" : $"{lift[1]:0.0}–{lift[0]:0.0}×", LiftNote));
            }
            if (AsDouble(Get(d!, "mass.min_kg")) is double lo)
                items.Add(("Takeoff weight", AsDouble(Get(d!, "mass.max_kg")) is double hi && hi > lo + 0.005 ? $"{lo:0.0#}–{hi:0.0#} kg" : $"{lo:0.0#} kg", "No payload to full payload"));
            var more = new List<(string, string, string)>();  // for the Compare tab only: the space above the drawing is small
            foreach (var f in c["figures"]?.AsArray() ?? [])  // battery, current and airspeed figures of the model
                (f!["more"]?.GetValue<bool>() == true ? more : items).Add(((string)f["label"]!, (string)f["value"]!, (string)f["note"]!));
            ShowStats([.. items]);
            (current, checkedEdits) = (ToBuild(d!, c, Frames[FrameIdx].Name, [.. items, .. more]), seen);
            RenderCompare();
            string[] warnings = [.. notice is { } told ? new[] { told } : [], .. c["warnings"]!.AsArray().Select(w => $"Warning: {w}")];
            notice = null;
            ShowBanner(warnings.Length > 0 ? string.Join("\n", warnings) : null, isError: false);
            for (var i = 0; i < Fields.Length; i++)
                if (Fields[i].Size == 1)
                    boxes[i][0].PlaceholderText = c["estimated"]?[Fields[i].Path] is JsonNode v
                        ? Show(double.Parse(((double)v * Fields[i].Scale).ToString("G2", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture))
                        : "auto";  // a blank field: ArduMorph uses its own value
            placed = (Motors(c), FrameIdx, SizeText());
            Draw(placed.Motors, (double)c["prop_m"]!, false, (bool)c["lua_mixer"]!);
        }
        finally
        {
            Interlocked.CompareExchange(ref checkCts, null, cts);
            cts.Dispose();
        }
    }

    static MotorGeom[] Motors(JsonNode c) =>
        [.. c["motors"]!.AsArray().Select((n, idx) =>
        {
            var ax = n!["axis"] as JsonArray;
            return new MotorGeom(
                (double)n["x"]!, (double)n["y"]!, AsDouble(n["z"]) ?? 0.0,
                (string?)n["spin"] == "cw",
                ax is { Count: 3 } ? AsDouble(ax[0]) ?? 0.0 : 0.0,
                ax is { Count: 3 } ? AsDouble(ax[1]) ?? 0.0 : 0.0,
                ax is { Count: 3 } ? AsDouble(ax[2]) ?? -1.0 : -1.0,
                (int)(AsDouble(n["number"]) ?? (idx + 1)),
                (string?)n["test_letter"] ?? "");
        })];

    async Task Tune()
    {
        var (d, error) = Read();
        if (d == null) { outputDrawer.IsVisible = true; result.Text = error; return; }
        var wing = d["wings"] != null;
        var cls = Frames[FrameIdx].Class;
        var isHeli = cls is 6 or 11;
        var isPlane = cls == -2;
        var hasMultirotorMotors = !isHeli && !isPlane;
        var canCalibrate = CanCalibrate(cls);
        var vanesOrTilt = cls is 8 or 9 or 10;
        var isTiltrotor = string.Equals((string?)Get(d, "vtol.type"), "tiltrotor", StringComparison.Ordinal);
        var first = firstFlight.IsChecked == true;
        var mine = (edits, optionChanges);
        outputDrawer.IsVisible = true;
        result.Text = "Computing tune…";
        var profile = sport.IsChecked == true ? "sport" : "standard";
        var (r, problem, wrong) = await LongAsk("tune", [d, JsonValue.Create(first), model == null ? null : JsonValue.Create(model), JsonValue.Create(profile)], true);
        var stale = mine != (edits, optionChanges);
        if (stale) problem = $"{(mine.edits != edits ? "Airframe" : "Tune options")} changed during tuning. Run tune again.";
        else if (r == null) MarkWrong(problem, wrong);  // some limits are in the tune only
        if (r == null || stale) { outputDrawer.IsVisible = true; result.Text = problem; return; }  // an edit closed the drawer

        var factor = (double?)r["factor"] ?? 1.0;
        marginWarn = r["disturbance"] is JsonObject checkedDist && checkedDist["ok"]?.GetValue<bool>() != true;

        var outFiles = r["files"]!.AsObject();
        var hasLua = outFiles.ContainsKey("ardumorph.lua");
        var gentle = first ? "first-flight tune" : "reduced tune";  // without Gentle first flight: outside the training range, or a full tune just outside a margin limit
        var reduced = !first && factor < 0.999 && r["maiden"]?.GetValue<bool>() != true ? "The full tune is just outside a margin limit. This tune has a little less bandwidth and meets all the limits." : null;
        var headline = marginWarn ? (wing ? "ArduPlane 4.7 tune fails the large-disturbance check" : "Tune fails the large-disturbance check") : Capitalize(isHeli
            ? "ArduCopter-Heli 4.7 " + (factor < 0.999 ? $"{gentle} at {factor:0%} bandwidth." : "full-bandwidth tune ready.")
            : (wing ? "ArduPlane 4.7 " : "") + (factor < 0.999
                ? (wing && VtolKind() == null ? $"{gentle} at {factor:0%} hover bandwidth." : $"{gentle} at {factor:0%} bandwidth.")
                : IsCalibrated(d) || calibratedFromLog ? "final calibrated tune." : "full-bandwidth tune ready."));
        var hasSurfaces = d["surfaces"] is JsonArray { Count: > 0 };
        var benchExtra = hasSurfaces && isTiltrotor
            ? " Also check the control-surface directions and throws and the tilt-servo directions on the bench."
            : hasSurfaces
                ? " Also check the control-surface directions and throws on the bench."
                : isTiltrotor
                    ? " Also check the tilt-servo directions on the bench."
                    : "";
        var disturbance = marginWarn && r["disturbance"] is JsonObject dist
            ? dist["ground"]?.GetValue<bool>() == true
                ? "Warning: in the large-disturbance check the tune touches the ground. Do not fly it; read the report."
                : $"Warning: the tune fails the large-disturbance check (attitude error {(double)dist["error"]!:0.0}° of {(double)dist["limit"]!:0.0}°, hard stop {(double)dist["dash"]!:0.0}° of {(double)dist["dash_limit"]!:0.0}°). Read the report before flight."
            : null;
        // "#. ": a step. The numbers come at the end.
        const string others = "#. Do the setup that ArduMorph does not do, in your ground station: ";
        const string calibrations = "accelerometer, compass, radio and ESC calibration, battery monitor, flight modes and failsafes.";
        var load = Desktop ? $"Click the arrow of Export tune, then Upload to flight controller. It loads ardumorph.param{(hasLua ? " and ardumorph.lua" : "")} and reboots. Without it, load"  : "Load";
        var script = hasLua ? (Desktop ? "#. Confirm the message \"ArduMorph adapter loaded\". If you did not use the upload, first copy ardumorph.lua to APM/scripts on the SD card and reboot."
            : "#. Copy ardumorph.lua to APM/scripts on the SD card, reboot, and confirm \"ArduMorph adapter loaded\".") : null;
        string?[] calibrated = calibratedFromLog ? calibrationWarnings : [];  // for example a smaller payload than before
        string?[] lines = isHeli
            ? [
                headline, reduced, .. calibrated,
                (bool)r["maiden"]! ? "Warning: this airframe is outside the training range of the model. Do the first hover with care." : null,
                $"{others}{calibrations}",
                $"#. Remove the main and tail blades, or disconnect the motor. Flash ArduCopter-Heli 4.7. {load} ardumorph.param in Mission Planner (Config → Full Parameter List → Load from file → Write Params).",
                script,
                $"#. With the blades off, check on the bench the swashplate directions for cyclic and collective, the pitch range, the tail rotor direction and the head-speed governor.",
                first && canCalibrate
                    ? $"#. Hover for 30 s in AltHold without payload, at least 25 s in the air. Give 4 quick inputs on roll, pitch and yaw, then click Calibrate from log."
                    : "#. Hover with care.",
            ]
            : [
                headline, reduced, .. calibrated,
                (bool)r["maiden"]! ? "Warning: this airframe is outside the training range of the model. Do the first hover with care." : null,
                disturbance,
                $"{others}{calibrations}",
                $"#. Remove propellers. {load} ardumorph.param in Mission Planner (Config → Full Parameter List → Load from file → Write Params)."
                    + (wing && hasMultirotorMotors ? (isTiltrotor
                        ? " Reboot after Q_ENABLE = 1, load and write again, then reboot once more after Q_TILT_ENABLE = 1 and write a final time."
                        : " Reboot, then load and write once more after Q_ENABLE = 1.") : ""),
                script + (hasLua && (bool)r["lua_mixer"]! ? " Required for custom mixing." : ""),
                isPlane
                    ? "#. Check the control-surface directions and throws on the bench before the first flight."
                    : $"#. Run Motor Test (Setup → Optional Hardware) and check each motor letter and spin direction.{benchExtra}",
                isPlane ? null :
                    wing ? "#. Hover first, then fly the first transition with height to spare." :
                    first && canCalibrate ? "#. " + (vanesOrTilt ? "Check the vane and tilt-servo directions on the bench. Then hover" : "Hover") + " for 30 s in AltHold without payload, at least 25 s in the air. Give 4 quick inputs on roll, pitch and yaw, then click Calibrate from log." :
                    vanesOrTilt ? "#. Check the vane and tilt-servo directions on the bench before the first flight, then fly with care." :
                    "#. Fly with care.",
            ];
        var kept = lines.Where(s => !string.IsNullOrEmpty(s)).Select(s => s!).ToArray();
        var number = 0;
        lastSummary = string.Join("\n", kept.Select(s => s.StartsWith("#. ") ? $"{++number}{s[1..]}" : s));
        lastReport = (string?)outFiles["report.md"];
        showingReport = false;
        result.Text = "";
        outputDrawer.IsVisible = false;
        var steps = kept.Where(s => s.StartsWith("#. ")).ToArray();
        ShowTune(r, d, headline, [.. kept.Skip(1).Except(steps)], [.. steps.Select(s => s[3..])], outFiles);
        Draw(Motors(r), (double)r["prop_m"]!, true, (bool)r["lua_mixer"]!);
    }

    async Task ExportAll(JsonObject outFiles)
    {
        var folders = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFolderPickerAsync(new() { Title = "Export ArduMorph files", AllowMultiple = false });
        if (folders.Count == 0 || folders[0].TryGetLocalPath() is not string dir) return;
        var text = await WriteFiles(dir, outFiles);
        outputDrawer.IsVisible = true;
        result.Text = text;
    }

    // The script of an older tune does not stay in the folder: an upload of the folder would load it (as export.write_files).
    internal static async Task<string> WriteFiles(string dir, JsonObject outFiles)
    {
        Directory.CreateDirectory(dir);
        var script = Path.Combine(dir, "ardumorph.lua");
        var removed = !outFiles.ContainsKey("ardumorph.lua") && File.Exists(script);
        if (removed) File.Delete(script);
        foreach (var (name, text) in outFiles)
            await File.WriteAllTextAsync(Path.Combine(dir, name), (string)text!);
        return $"Exported {outFiles.Count} files to {dir}" + (removed ? "\nRemoved ardumorph.lua of an older tune from this folder: this tune has no script." : "");
    }

    async Task Log()
    {
        var mine = edits;  // before Read: an edit while the file picker is open must not pass as the airframe that was read
        var (d, error) = Read();
        if (d == null) { outputDrawer.IsVisible = true; result.Text = error; return; }
        if (await CallWithLog("calibrate", [d]) is not var (r, problem, _)) return;
        if (mine != edits) problem = "Airframe changed during calibration. Open the log again.";
        if (r == null || mine != edits) { outputDrawer.IsVisible = true; result.Text = problem; return; }  // an edit closed the drawer
        ApplyCalibration(r);
    }

    bool Busy()
    {
        if (tune.IsEnabled) return false;
        outputDrawer.IsVisible = true;
        result.Text = "Wait until the current operation ends.";
        return true;
    }

    // Pick a flight log and call the tuner function `name` with the arguments and the log. Null: no log was picked.
    async Task<(JsonNode? Result, string? Problem, string File)?> CallWithLog(string name, JsonNode?[] arguments)
    {
        if (Busy()) return null;
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("Flight log") { Patterns = ["*.bin", "*.BIN"] }] });
        if (picked.Count == 0 || Busy()) return null;
        outputDrawer.IsVisible = true;
        result.Text = "Reading flight log…";
        (JsonNode? r, string? problem) reply;
        if (Desktop && picked[0].TryGetLocalPath() is string localPath && File.Exists(localPath))
        {
            result.Text = "Analyzing flight log…";
            reply = await Long(name, [.. arguments, JsonValue.Create(localPath)], steps: false);
        }
        else
        {
            const long limit = 80L * 1024 * 1024;
            var tooBig = $"This flight log is larger than 80 MB. Use the Desktop app or CLI (`ardumorph {name}`) to avoid browser memory limits.";
            var props = await picked[0].GetBasicPropertiesAsync();
            if (props.Size > (ulong)limit) return (null, tooBig, picked[0].Name);
            await using var stream = await picked[0].OpenReadAsync();
            using var bytes = new MemoryStream();
            var chunk = new byte[1 << 16];
            int got;
            while ((got = await stream.ReadAsync(chunk)) > 0)  // the size can be missing: the limit holds while reading
            {
                if (bytes.Length + got > limit) return (null, tooBig, picked[0].Name);
                bytes.Write(chunk, 0, got);
            }
            if (Busy()) return null;
            result.Text = "Analyzing flight log…";
            reply = await Long(name, arguments, steps: false, log: bytes.ToArray());
        }
        return (reply.r, reply.problem, picked[0].Name);

        // Asked again after each wait: another operation can start while the file picker is open or the file is read.
    }

    // A helicopter, SingleCopter, CoaxCopter or Bicopter calibration writes the inertia only (no motor.tau_s): the flag marks
    // the specification as calibrated until the next edit.
    void ApplyCalibration(JsonNode r)
    {
        Load(r["spec"]!.DeepClone().AsObject());
        calibratedFromLog = true;
        firstFlight.IsChecked = false;
        UpdateTuneButtonLabel();
        outputDrawer.IsVisible = true;
        static string Change(double x, string more, string less) => Math.Abs(x - 1) < 0.03 ? "as expected" : $"{Math.Abs(x - 1):0%} {(x > 1 ? more : less)}";
        string Response(int axis) => AsDouble(r["response"]![axis]) is { } x ? Change(x, "higher", "lower") : "not clear in this log";
        calibrationWarnings = (r["warnings"] as JsonArray)?.Select(w => $"Warning: {w}").ToArray() ?? [];
        var summary = $"Calibration: hover throttle {(double)r["hover"]![1]!:0%} (expected {(double)r["hover"]![0]!:0%}).\n"
                      + $"Response: roll {Response(0)}, pitch {Response(1)}, yaw {Response(2)}.\n"
                      + (Get(r["spec"]!.AsObject(), "motor.tau_s") != null ? $"Motor lag: {Change((double)r["motor_lag"]!, "slower", "faster")}.\n" : "")  // not measured on helicopters and vane or tilt frames
                      + string.Concat(calibrationWarnings.Select(w => w + "\n")) + "Click Final tune.";
        result.Text = summary;
    }

    async Task Train()
    {
        var count = Number(vehicles.Text);
        var start = Number(seed.Text);
        if (count is not (>= 10 and <= 100000) || count % 1 != 0 || start is not (>= 0 and <= 9007199254740992) || start % 1 != 0)  // up to 2^53: a double holds it exactly
        {
            trained.Text = "Enter an integer vehicle count (10–100000) and integer seed.";
            return;
        }
        var file = await TopLevel.GetTopLevel(this)!.StorageProvider.SaveFilePickerAsync(new() { SuggestedFileName = "surrogate.npz", DefaultExtension = "npz" });
        if (file?.TryGetLocalPath() is not string path) return;
        trained.Text = "Training surrogate model…";
        var (r, problem) = await Long("train", [JsonValue.Create((int)count), JsonValue.Create((long)start), JsonValue.Create(path)]);
        if (r == null) { trained.Text = problem; return; }
        model = (string)r["path"]!;
        TuneOptionChanged();
        trained.Text = $"Active model: {model}";
    }

    async Task UseModel()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("ArduMorph model") { Patterns = ["*.npz"] }] });
        if (picked.Count == 0 || picked[0].TryGetLocalPath() is not string path) return;
        model = path;
        TuneOptionChanged();
        trained.Text = $"Active model: {path}";
    }

    async Task Open()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("ArduMorph drone") { Patterns = ["*.toml"] }] });
        if (picked.Count == 0) return;
        await using var stream = await picked[0].OpenReadAsync();
        var (d, error) = await Call("read", [JsonValue.Create(await new StreamReader(stream).ReadToEndAsync())]);
        if (d == null) ShowBanner(error, isError: true);
        else if (Load(d.DeepClone().AsObject())) ForgetStep();
    }

    async Task Save()
    {
        var (d, error) = Read();
        var (text, problem) = d == null ? (null, error) : await Call("write", [d]);
        if (text == null) ShowBanner(problem, isError: true);
        else await SaveText($"{Text(spec["name"]) ?? "my-drone"}.toml", (string)text!);
    }

    async Task SaveText(string name, string text)
    {
        var file = await TopLevel.GetTopLevel(this)!.StorageProvider.SaveFilePickerAsync(new() { SuggestedFileName = name });
        if (file == null) return;
        await using var stream = await file.OpenWriteAsync();
        await using var writer = new StreamWriter(stream);
        await writer.WriteAsync(text);
    }
}
