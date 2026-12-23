// The ease-of-use harness. It uses the app as a person does: real mouse and keyboard input on a rendered window. The other tests call
// the handlers, so they pass also when a control is hidden, covered or not reachable.
// Journeys: a task from start to end, with a budget of clicks and keys. Audit: names, size, contrast, clipping and the Tab key on each screen.
// ARDUMORPH_SHOTS=<folder> writes an image of each screen and ease-of-use.txt with the numbers.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Controls.Presenters;
using Avalonia.Controls.Primitives;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Threading;
using Avalonia.VisualTree;
using Xunit;

namespace ArduMorph.Tests;

/// <summary>A person at the window. Each action is counted. An action on a control that a person cannot see or hit fails the test.</summary>
sealed class Pilot(Window window)
{
    public int Clicks, Keys, Scrolls;
    public override string ToString() => $"{Clicks} clicks, {Keys} keys, {Scrolls} scrolls";

    // The window and its open popups: a drop-down or a menu can be a top level of its own.
    public IEnumerable<Visual> Screen()
    {
        var roots = new List<Visual> { window };
        for (var i = 0; i < roots.Count; i++)
        {
            foreach (var v in roots[i].GetVisualDescendants().ToArray())
            {
                yield return v;
                var inside = v switch
                {
                    Popup { IsOpen: true } p => p.Child,
                    SplitButton { Flyout: MenuFlyout { IsOpen: true } m } => m.Items.OfType<Control>().FirstOrDefault(),
                    _ => null,
                };
                if (inside != null && TopLevel.GetTopLevel(inside) is { } top && !roots.Contains(top)) roots.Add(top);
            }
        }
    }

    static string Text(Visual v) => string.Join(" ", v.GetVisualDescendants().Prepend(v).OfType<TextBlock>().Select(t => string.IsNullOrEmpty(t.Text) ? t.Inlines?.Text : t.Text)).Trim();
    public static string Name(Control c) => AutomationProperties.GetName(c) is { Length: > 0 } n ? n : Text(c);

    public IEnumerable<T> All<T>() where T : Control => Screen().OfType<T>().Where(c => c.IsEffectivelyVisible);
    public T Find<T>(string name) where T : Control =>
        All<T>().FirstOrDefault(c => Name(c) == name) ?? All<T>().FirstOrDefault(c => Name(c).StartsWith(name, StringComparison.Ordinal))
        ?? throw new InvalidOperationException($"No {typeof(T).Name} \"{name}\" on the screen. There are: {string.Join(" | ", All<T>().Select(Name).Take(40))}");
    public bool Sees(string text) => All<TextBlock>().Any(t => (t.Text ?? t.Inlines?.Text ?? "").Contains(text, StringComparison.Ordinal));

    // The point to click, or null when something else is on top of the control or it is scrolled out.
    static Point? Hit(Control c)
    {
        var root = (Visual)TopLevel.GetTopLevel(c)!;
        if (c.TranslatePoint(new Point(c.Bounds.Width / 2, c.Bounds.Height / 2), root) is not Point p) return null;
        return ((IInputElement?)((TopLevel)root).InputHitTest(p) as Visual) is { } top && (top == c || c.IsVisualAncestorOf(top)) ? p : null;
    }

    public async Task Click(Control c)
    {
        Assert.True(c.IsEffectivelyEnabled, $"\"{Name(c)}\" is disabled");
        AvaloniaHeadlessPlatform.ForceRenderTimerTick();  // a hit test uses the last drawn frame
        if (Hit(c) == null)
        {
            Scrolls++;
            for (var i = 0; i < 3 && Hit(c) == null; i++) { c.BringIntoView(); await Settle(); AvaloniaHeadlessPlatform.ForceRenderTimerTick(); }  // a section that just opened moves its controls again
        }
        var top = TopLevel.GetTopLevel(c)!;
        Point p;
        for (var i = 0; ; i++)
        {
            p = Hit(c) ?? throw new InvalidOperationException($"\"{Name(c)}\" cannot be clicked: it is covered or outside the window");
            top.MouseMove(p);
            await Settle();
            AvaloniaHeadlessPlatform.ForceRenderTimerTick();
            if (Hit(c) == p || i == 5) break;  // a message that opened above the control moved it: aim again
        }
        top.MouseDown(p, MouseButton.Left); top.MouseUp(p, MouseButton.Left);
        Clicks++;
        await Settle();
    }

    public async Task Type(string text)
    {
        foreach (var ch in text) { window.KeyTextInput(ch.ToString()); Keys++; await Settle(); }
    }

    public async Task Press(PhysicalKey key, RawInputModifiers with = default) { window.KeyPressQwerty(key, with); window.KeyReleaseQwerty(key, with); Keys++; await Settle(); }

    public async Task Fill(string field, string text)
    {
        await Click(Find<TextBox>(field));
        Assert.True(Find<TextBox>(field).IsFocused, $"The click on \"{field}\" gave the focus to {TopLevel.GetTopLevel(window)!.FocusManager!.GetFocusedElement()}");
        await Press(PhysicalKey.A, RawInputModifiers.Control);
        if (text == "") await Press(PhysicalKey.Delete);
        await Type(text);
        Assert.Equal(text, Find<TextBox>(field).Text ?? "");
    }

    public static async Task Settle() { Dispatcher.UIThread.RunJobs(); await Task.Yield(); Dispatcher.UIThread.RunJobs(); }

    public async Task<double> Until(Func<bool> done, double seconds, string what)
    {
        var clock = Stopwatch.StartNew();
        while (!done())
        {
            Assert.True(clock.Elapsed.TotalSeconds < seconds, $"No {what} after {seconds} s");
            await Task.Delay(10);
            await Settle();
        }
        return clock.Elapsed.TotalSeconds;
    }
}

public class EaseOfUseTests
{
    static readonly string? Shots = Environment.GetEnvironmentVariable("ARDUMORPH_SHOTS");

    static (Window, MainView, Pilot) Start(int width = 1220, int height = 820)
    {
        var view = new MainView();
        var window = new Window { Width = width, Height = height, Content = view };
        window.Show();
        Dispatcher.UIThread.RunJobs();
        return (window, view, new Pilot(window));
    }

    static void Shot(Window w, string name)
    {
        var frame = w.CaptureRenderedFrame();  // also without pictures: the audit after it reads the colors of a drawn frame
        if (Shots == null) return;
        Directory.CreateDirectory(Shots);
        frame?.Save(Path.Combine(Shots, name + ".png"), new PngBitmapEncoderOptions());
    }

    static void Note(string line)
    {
        TestContext.Current.TestOutputHelper?.WriteLine(line);
        if (Shots != null) { Directory.CreateDirectory(Shots); File.AppendAllText(Path.Combine(Shots, "ease-of-use.txt"), line + "\n"); }
    }

    // The real Python worker; only the flight controller is not real.
    // finished: each answered check, with the specification that it had. A test waits for the check of its last edit.
    static string RepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(dir!.FullName, "examples"))) dir = dir.Parent;
        return dir.FullName;
    }

    static Tuner RealWorker(List<string>? sent = null, List<string>? finished = null) => async (name, arguments, log, progress, stop) =>
    {
        if (name == "ports") return """{"result":["COM3"]}""";
        if (name == "undo") return """{"result":{"when":"2026-12-22 08:38","folder":"C:/undo_1"}}""";
        if (name == "upload" && arguments.StartsWith("[\"C:/undo_1\""))
        {
            var compare = arguments.EndsWith("true]", StringComparison.Ordinal);
            sent?.Add(compare ? "compare undo" : "undo");
            return compare
                ? """{"result":{"set":0,"script":null,"removed":"/APM/scripts/ardumorph.lua","backup":"b.param","undo":null,"warnings":[],"changes":[["ATC_RAT_RLL_P",0.11,0.135]]}}"""
                : """{"result":{"set":1,"script":null,"removed":"/APM/scripts/ardumorph.lua","backup":"b.param","undo":"undo_2","warnings":[]}}""";
        }
        if (name != "upload")
        {
            var reply = await DesktopTuner.Run(name, arguments, log, progress, stop);
            finished?.Add($"{name} {arguments}");
            return reply;
        }
        var dry = arguments.EndsWith("true]", StringComparison.Ordinal);
        sent?.Add(dry ? "compare" : "upload");
        return dry
            ? """{"result":{"set":0,"script":"ardumorph.lua","backup":"b.param","warnings":[],"changes":[["ATC_RAT_RLL_P",0.135,0.11]]}}"""
            : """{"result":{"set":50,"script":"ardumorph.lua","removed":null,"backup":"b.param","undo":"undo_1","warnings":[]}}""";
    };

    // Wait for the figures of a specification that has all these values.
    static async Task<double> Figures(Pilot me, List<string> finished, params string[] values)
    {
        var seconds = await me.Until(() => finished.ToArray().Any(c => c.StartsWith("check ") && values.All(c.Contains)), 20, $"check with {string.Join(", ", values)}");
        await Pilot.Settle();
        Assert.False(me.Sees("—"), "The figures are not on the screen");
        return seconds;
    }

    /// <summary>The main task of the app: from the parts list of a new quad to a tune on the flight controller.</summary>
    [AvaloniaFact(Timeout = 180_000)]
    public async Task FromAPartsListToAnUploadedTune()
    {
        var (before, sent, finished) = (App.Tuner, new List<string>(), new List<string>());
        App.Tuner = RealWorker(sent, finished);
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            await me.Fill("Size (motor-to-motor)", "230");
            await PickPart(me, "Motor from the catalog", "velox 2207", window);
            await PickPart(me, "Propeller from the catalog", "5.1");
            await PickPart(me, "Battery from the catalog", "1300");
            await Figures(me, finished, "\"kv\":1950", "\"diameter_in\":5.1", "\"capacity_mah\":1300");
            Assert.False(me.Sees("19–39%"));  // the hover throttle of the first preset
            Shot(window, "parts");
            Assert.Equal("1950", me.Find<TextBox>("Motor KV").Text);  // the parts are in the fields, and all three names stay
            Assert.Equal("5.1", me.Find<TextBox>("Propeller diameter").Text);
            Assert.Equal(3, me.All<PartBox>().Count(b => b.Index >= 0 && b.Text == b.Names[b.Index]));
            Assert.Equal(["Motor", "Propeller", "Battery"], me.All<PartBox>().Select(b => b.GetVisualDescendants().OfType<TextBlock>().First(t => t.IsEffectivelyVisible).Text));  // a filled box still tells what it is
            Assert.Empty(Audit(window, me));
            await me.Click(me.Find<Button>("First-flight tune"));
            var seconds = await me.Until(() => me.All<SplitButton>().Any(b => Pilot.Name(b).StartsWith("Export tune")), 120, "tune");
            Shot(window, "tuned");
            Assert.Contains(view.TuneTextsForTest, t => t.StartsWith("Do the setup that ArduMorph does not do") && t.Contains("compass") && t.Contains("failsafes"));
            Assert.Contains(view.TuneTextsForTest, t => t.Contains("Upload to flight controller"));
            await me.Click(me.All<Button>().Single(b => b.Name == "PART_SecondaryButton"));
            await me.Until(() => me.All<MenuItem>().Any(), 5, "export menu");
            await me.Click(me.Find<MenuItem>("Upload to flight controller"));
            await me.Until(() => me.All<MenuItem>().Any(i => Pilot.Name(i) == "USB COM3"), 5, "port");
            await me.Click(me.Find<MenuItem>("USB COM3"));
            await me.Until(() => me.Sees("ATC_RAT_RLL_P: 0.135"), 5, "comparison");
            Assert.Equal(["compare"], sent);
            Shot(window, "compare");
            Assert.True(me.Sees("The upload changes 1 parameter of COM3"));
            Assert.Empty(Audit(window, me));
            await me.Click(me.Find<Button>("Upload to COM3"));
            await me.Until(() => me.Sees("Uploaded 50 parameters"), 5, "upload result");
            Assert.Equal(["compare", "upload"], sent);
            Note($"parts list to uploaded tune: {me}; the tune took {seconds:0.0} s");
            Assert.True(me.Clicks <= 10 && me.Keys <= 30, $"Budget: 10 clicks and 30 keys. Used: {me}");

            // The way back: the text of the upload tells it, and the changes show before a click sets anything.
            Assert.True(me.Sees("To undo it, open the arrow menu of Export tune… and click Undo the last upload."));
            Shot(window, "uploaded");
            var clicks = me.Clicks;
            await me.Click(me.All<Button>().Single(b => b.Name == "PART_SecondaryButton"));
            await me.Until(() => me.All<MenuItem>().Any(), 5, "export menu");
            await me.Click(me.Find<MenuItem>("Undo the last upload"));
            await me.Until(() => me.All<MenuItem>().Any(i => Pilot.Name(i) == "USB COM3"), 5, "port");
            Shot(window, "undo-menu");
            await me.Click(me.Find<MenuItem>("USB COM3"));
            await me.Until(() => me.Sees("ATC_RAT_RLL_P: 0.11 → 0.135"), 5, "comparison of the undo");
            Assert.True(me.Sees("The undo changes 1 parameter of COM3 to the values from before"));
            Assert.True(me.Sees("the upload of 2026-12-22 08:38"));
            Assert.True(me.Sees("It also removes /APM/scripts/ardumorph.lua."));
            Assert.Equal(["compare", "upload", "compare undo"], sent);
            Shot(window, "undo-compare");
            Assert.Empty(Audit(window, me));
            await me.Click(me.Find<Button>("Undo the upload on COM3"));
            await me.Until(() => me.Sees("The undo set 1 parameter on COM3 and removed /APM/scripts/ardumorph.lua"), 5, "undo result");
            Assert.Equal(["compare", "upload", "compare undo", "undo"], sent);
            Shot(window, "undone");
            Assert.True(me.Clicks - clicks <= 4, $"Budget of the undo: 4 clicks. Used: {me.Clicks - clicks}");
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>Two batteries side by side, and a warning when the takeoff weight stayed the same.</summary>
    [AvaloniaFact(Timeout = 120_000)]
    public async Task TwoBatteriesSideBySide()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            await PickPart(me, "Battery from the catalog", "1300");
            await Figures(me, finished, "\"capacity_mah\":1300");
            await me.Click(me.Find<TabItem>("Compare"));
            await me.Click(me.Find<Button>("Keep this airframe"));
            Assert.True(me.Sees("Airframe A") && me.Sees("In the fields"));
            finished.Clear();
            await PickPart(me, "Battery from the catalog", "2200");
            await me.Until(() => me.Sees("heavier than those of Airframe A"), 20, "warning about the weight");
            Assert.Equal(2, me.All<TextBlock>().Count(t => t.Text is { } s && s.Contains(" mAh, ") && s.EndsWith(" g")));
            Assert.True(me.Sees("Frame") && me.Sees("Quad X") && me.Sees("Estimate at"));
            Shot(window, "compare parts");
            Assert.Empty(Audit(window, me));
            await me.Fill("Takeoff weight (no payload) (kg)", "1.45");
            await me.Until(() => !me.Sees("heavier than those of Airframe A"), 20, "end of the warning");
            Note($"two batteries side by side: {me}");
            Assert.True(me.Clicks <= 7 && me.Keys <= 20, $"Budget: 7 clicks and 20 keys. Used: {me}");
            await me.Click(me.Find<Button>("Use Airframe A"));
            await me.Until(() => me.Find<TextBox>("Takeoff weight").Text == "1.1", 10, "the kept airframe in the fields");
            await me.Click(me.Find<Button>("Remove Airframe A"));
            Assert.False(me.Sees("Airframe A"));
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>From two requirements to a vehicle in the fields, and a set that is not possible.</summary>
    [AvaloniaFact(Timeout = 180_000)]
    public async Task FromRequirementsToAVehicle()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        try
        {
            await me.Click(me.Find<TabItem>("Design"));
            await me.Fill("Hover time, at least (min)", "20");
            await me.Fill("Payload (kg)", "0.5");
            await me.Click(me.Find<Button>("Find the best design"));
            Note($"requirements to designs: {await me.Until(() => me.Sees("Option 1"), 60, "design"):0.0} s");
            Shot(window, "design");
            finished.Clear();
            await me.Click(me.Find<Button>("Use option 1"));
            await me.Until(() => finished.ToArray().Any(c => c.StartsWith("check ") && c.Contains("\"name\":\"design\"")), 20, "check of the design");
            await Pilot.Settle();
            Assert.True(me.Sees("Hover throttle") && !me.Sees("—"));
            Assert.Equal(0.5, double.Parse(me.Find<TextBox>("Max payload (kg)").Text!, System.Globalization.CultureInfo.InvariantCulture), 3);

            await me.Click(me.Find<TabItem>("Design"));
            await me.Fill("Hover time, at least (min)", "30");
            await me.Fill("Takeoff weight, at most (kg)", "1");
            Assert.False(me.Sees("Option 1"));  // the old answer is not for these requirements
            await me.Click(me.Find<Button>("Find the best design"));
            await me.Until(() => me.Sees("One of these changes is enough"), 90, "answer");
            Shot(window, "design impossible");
            Assert.True(me.Sees("instead of 1 kg"));
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>From two requirements to a plane in the fields, and a set that is not possible. Each kind of vehicle shows its own fields.</summary>
    [AvaloniaFact(Timeout = 180_000)]
    public async Task FromRequirementsToAPlane()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        try
        {
            await me.Click(me.Find<TabItem>("Design"));
            await me.Fill("Hover time, at least (min)", "20");  // it does not go to the search of a plane
            me.Find<ComboBox>("Kind of vehicle").SelectedIndex = 1;
            await Pilot.Settle();
            var fields = me.All<TextBox>().Select(Pilot.Name).ToArray();
            Assert.Contains("Stall speed, at most (m/s)", fields);
            Assert.DoesNotContain("Hover time, at least (min)", fields);
            Assert.DoesNotContain(me.All<ComboBox>(), b => Pilot.Name(b) == "Motors");
            await me.Fill("Flight time, at least (min)", "45");
            await me.Fill("Payload (kg)", "0.5");
            await me.Click(me.Find<Button>("Find the best design"));
            Note($"requirements to planes: {await me.Until(() => me.Sees("Option 1"), 60, "design"):0.0} s");
            Shot(window, "design plane");
            Assert.True(me.Sees("Cruise speed") && me.Sees("for the cruise speed") && me.Sees("Wing span") && me.Sees("Climb rate") && !me.Sees("Frame size") && !me.Sees("Hover, 20 % reserve"));
            finished.Clear();
            await me.Click(me.Find<Button>("Use option 1"));
            await me.Until(() => finished.ToArray().Any(c => c.StartsWith("check ") && c.Contains("\"name\":\"design\"")), 20, "check of the design");
            await me.Until(() => me.Sees("Stall speed") && me.Sees("Range"), 20, "figures of the plane");
            Assert.Equal(0.5, double.Parse(me.Find<TextBox>("Max payload (kg)").Text!, System.Globalization.CultureInfo.InvariantCulture), 3);
            Shot(window, "design plane in the fields");
            Assert.False(me.Sees("change them in the file"));
            await me.Fill("Motor KV (rpm/V)", "1234");  // the values of the parts that the user buys
            await me.Fill("Battery series cells (S)", "5");
            await me.Until(() => finished.ToArray()[^1] is { } last && last.Contains("\"kv\":1234") && last.Contains("\"cells\":5"), 20, "check with the typed KV and cells");
            await me.Until(() => me.Sees("Range"), 20, "figures of the plane");
            Assert.Empty(Audit(window, me));

            await me.Click(me.Find<TabItem>("Design"));
            await me.Fill("Flight time, at least (min)", "240");
            await me.Fill("Takeoff weight, at most (kg)", "2");
            Assert.False(me.Sees("Option 1"));
            await me.Click(me.Find<Button>("Find the best design"));
            await me.Until(() => me.Sees("One of these changes is enough"), 90, "answer");
            Assert.True(me.Sees("Flight time: at most ") && me.Sees("instead of 240 min"));
            me.Find<ComboBox>("Kind of vehicle").SelectedIndex = 0;
            await Pilot.Settle();
            Assert.False(me.Sees("instead of 240 min"));  // the answer is for a plane
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>A CAD file of the vehicle: its motor positions and propellers come into the fields, and its shape into Gazebo.</summary>
    [AvaloniaFact(Timeout = 180_000)]
    public async Task FromAStepFileToAGazeboModel()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        var folder = Directory.CreateTempSubdirectory("ardumorph").FullName;
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            me.Find<Button>("Import STEP file…");
            var read = view.ReadStep(Path.Combine(RepoRoot(), "tests", "data", "quad.step"), null);
            await me.Until(() => read.IsCompleted, 90, "STEP file");
            if (me.Sees("extra cad")) return;  // this Python has no CAD library
            Assert.True(me.Sees("4 propellers of 10 in"));
            Assert.Equal("500", me.Find<TextBox>("Size (motor-to-motor)").Text);
            Assert.Equal("10", me.Find<TextBox>("Propeller diameter").Text);
            await me.Until(() => finished.ToArray().Any(c => c.StartsWith("check ") && c.Contains("\"body_drag_area_m2\":0.0")), 20, "check with the drag area of the STEP file");
            Shot(window, "step");
            Assert.Empty(Audit(window, me));
            finished.Clear();
            await me.Click(me.Find<Button>("Turn the nose 90°"));
            await me.Until(() => finished.ToArray().Any(c => c.StartsWith("step ") && c.Contains(",210")), 60, "turned nose");
            await Pilot.Settle();
            var write = view.WriteGazebo(folder);
            await me.Until(() => write.IsCompleted, 60, "Gazebo model");
            Assert.True(me.Sees("README.txt tells how to start it"));
            Assert.NotEmpty(Directory.GetFiles(folder, "body_0.stl", SearchOption.AllDirectories));

            me.All<ComboBox>().First(b => Pilot.Name(b) == "Example").SelectedIndex = 1;  // another vehicle: not the shape of the STEP file
            await Pilot.Settle();
            Assert.False(me.Sees("4 propellers of 10 in") || me.Sees("Turn the nose"));
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); Directory.Delete(folder, true); }
    }

    /// <summary>A frame with a different motor and propeller on one arm: the same catalogs, and no value of the old part stays.</summary>
    [AvaloniaFact(Timeout = 120_000)]
    public async Task AMotorOverrideTakesItsPartsFromTheCatalog()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            var figures = view.HudTextForTest;
            await me.Click(me.Find<Expander>("Per-motor overrides"));
            await me.Click(me.Find<Button>("+ Override motor"));
            await PickPart(me, "Override motor from the catalog", "bsc2807.5 1300");
            await PickPart(me, "Override propeller from the catalog", "5.1");
            JsonNode Row() { var (d, error) = view.Read(); Assert.Null(error); return d!["motors"]![0]!; }
            Assert.Equal("1300", me.Find<TextBox>("KV").Text);
            Assert.Equal("3", me.Find<TextBox>("Blades").Text);
            Assert.True(Row()["resistance_ohm"] != null && Row()["no_load_current_a"] != null && Row()["motor_mass_kg"] != null);
            await Figures(me, finished, "\"kv\":1300", "\"diameter_in\":5.1");
            Assert.NotEqual(figures, view.HudTextForTest);
            Shot(window, "override");
            Assert.Empty(Audit(window, me));

            await PickPart(me, "Motor from the catalog", "velox 2207");  // a new main motor keeps the parts of the override
            Assert.True(me.Find<PartBox>("Override motor from the catalog").Index >= 0);
            Assert.Equal(1300, (double)Row()["kv"]!);

            await me.Fill("KV", "1700");  // another motor by hand: the hidden values and the name of the catalog motor go
            Assert.True(Row()["resistance_ohm"] == null && Row()["no_load_current_a"] == null && Row()["motor_mass_kg"] == null);
            Assert.Equal(-1, me.Find<PartBox>("Override motor from the catalog").Index);
            Assert.True(me.Find<PartBox>("Override propeller from the catalog").Index >= 0);
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    // Open the list, type a part of the name, take the first match.
    static async Task PickPart(Pilot me, string list, string words, Window? shot = null)
    {
        var box = me.Find<PartBox>(list);
        await me.Click(box);
        await me.Until(() => box.Names.Length > 0 && me.Sees(box.Names[0]), 30, list);
        await me.Type(words);
        if (shot != null) Shot(shot, "search");
        await me.Press(PhysicalKey.Enter);
        Assert.True(box.Index >= 0, $"{list}: \"{words}\" picked no part");
        Assert.True(words.Split(' ').All(w => box.Names[box.Index].Contains(w, StringComparison.OrdinalIgnoreCase)), $"{list}: \"{words}\" gave \"{box.Text}\"");
    }

    /// <summary>Only Enter and a click pick a part. A look at the list or a search without a pick changes nothing.</summary>
    [AvaloniaFact]
    public async Task TheCatalogBoxPicksOnlyOnEnterOrAClick()
    {
        var (picks, misses) = (new List<int>(), new List<string>());
        var box = new PartBox("Motor");
        box.Fill = () => { if (box.Names.Length == 0) box.Names = ["Maker A 2207 1800KV", "Maker B 2207 2400KV", "Maker B 2806 1300KV"]; return Task.CompletedTask; };
        box.Picked += picks.Add;
        box.NotFound += misses.Add;
        var window = new Window { Width = 400, Height = 300, Content = new StackPanel { Children = { box, new TextBox { Name = "other" } } } };
        window.Show();
        await Pilot.Settle();
        var me = new Pilot(window);
        await me.Click(box);
        Assert.Equal(3, me.All<ListBoxItem>().Count());
        await me.Type("b 2207");  // the words in any order, not the start of the name
        await me.Until(() => me.All<ListBoxItem>().Count() == 1, 5, "one match");
        await me.Click(me.All<ListBoxItem>().Single());
        Assert.Equal([1], picks);
        Assert.Equal("Maker B 2207 2400KV", box.Text);

        await me.Click(box);  // the picked name is not a search: all the parts show
        await me.Until(() => me.All<ListBoxItem>().Count() == 3, 5, "all the parts");
        await me.Press(PhysicalKey.ArrowDown);
        await me.Press(PhysicalKey.Escape);
        await me.Click(window.GetVisualDescendants().OfType<TextBox>().Single(t => t.Name == "other"));
        Assert.Equal("Maker B 2207 2400KV", box.Text);

        await me.Click(box);
        await me.Type("zzz");
        await me.Press(PhysicalKey.Enter);  // no match
        Assert.Equal(["zzz"], misses);
        await me.Click(window.GetVisualDescendants().OfType<TextBox>().Single(t => t.Name == "other"));
        Assert.Equal("Maker B 2207 2400KV", box.Text);
        Assert.Equal([1], picks);
        window.Close();
    }

    /// <summary>The box never shows a part that it did not pick, and never picks a part that the person did not ask for.</summary>
    [AvaloniaFact]
    public async Task TheCatalogBoxAgreesWithItsPick()
    {
        string[] all = ["Maker A 2207 1800KV", "Maker B 2207 2400KV", "Maker B 2806 1300KV"];
        var (picks, misses, reads, loaded) = (new List<int>(), new List<string>(), 0, new TaskCompletionSource());
        var box = new PartBox("Motor");
        box.Fill = async () => { reads++; await loaded.Task; if (box.Names.Length == 0) box.Names = all; };
        box.Picked += picks.Add;
        box.NotFound += misses.Add;
        var window = new Window { Width = 400, Height = 300, Content = new StackPanel { Children = { box, new TextBox { Name = "other" } } } };
        window.Show();
        await Pilot.Settle();
        var me = new Pilot(window);
        var other = window.GetVisualDescendants().OfType<TextBox>().Single(t => t.Name == "other");

        await me.Click(box);  // the catalog is slow: the person types, or goes to another field
        await me.Type("b 28");
        loaded.SetResult();
        await me.Until(() => me.All<ListBoxItem>().Any(), 5, "the list");
        await me.Type("06");
        Assert.Equal("b 2806", box.Text);  // the late catalog did not select the typed text

        box.IsDropDownOpen = false;
        await Task.Delay(600);  // not a double click, which selects a word
        await Pilot.Settle();
        await me.Click(box);  // a click in a search puts the caret there: the search stays
        await me.Type("0");
        Assert.Equal("b 28060", box.Text);
        await me.Press(PhysicalKey.Escape);
        await me.Click(other);
        Assert.Equal("", box.Text);

        await me.Click(box);
        await me.Press(PhysicalKey.Escape);
        await me.Press(PhysicalKey.Enter);  // no search: no part and no message
        Assert.Empty(picks);
        Assert.Empty(misses);

        await me.Click(box);
        await me.Press(PhysicalKey.ArrowDown);
        await me.Click(me.All<ListBoxItem>().Single(i => i.IsSelected));  // a click on the part that the arrow key selected
        Assert.Equal(box.Text, all[Assert.Single(picks)]);
        window.Close();

        (loaded, box) = (new TaskCompletionSource(), new PartBox("Motor"));
        box.Fill = async () => { await loaded.Task; box.Names = all; };
        box.Picked += picks.Add;
        window = new Window { Width = 400, Height = 300, Content = new StackPanel { Children = { box, new TextBox { Name = "other" } } } };
        window.Show();
        await Pilot.Settle();
        me = new Pilot(window);
        await me.Click(box);
        await me.Click(window.GetVisualDescendants().OfType<TextBox>().Single(t => t.Name == "other"));
        loaded.SetResult();
        await Pilot.Settle();
        Assert.False(box.IsDropDownOpen);  // the person left: no list opens behind them
        window.Close();
    }

    /// <summary>The right button does not pick a part. A part that the arrow keys selected does not stay in the box without a pick.</summary>
    [AvaloniaFact]
    public async Task OnlyAClickOrEnterPicksAPart()
    {
        var picks = new List<int>();
        var box = new PartBox("Motor") { Names = ["Maker A 2207 1800KV", "Maker B 2207 2400KV"] };
        box.Picked += picks.Add;
        var window = new Window { Width = 400, Height = 300, Content = new StackPanel { Children = { box } } };
        window.Show();
        await Pilot.Settle();
        var me = new Pilot(window);
        await me.Click(box);
        var part = me.All<ListBoxItem>().First();
        AvaloniaHeadlessPlatform.ForceRenderTimerTick();
        var top = TopLevel.GetTopLevel(part)!;
        var at = part.TranslatePoint(new Point(20, 10), top)!.Value;
        top.MouseMove(at); top.MouseDown(at, MouseButton.Right); top.MouseUp(at, MouseButton.Right);
        await Pilot.Settle();
        Assert.Empty(picks);

        if (!box.IsDropDownOpen) await me.Click(box);
        await me.Press(PhysicalKey.ArrowDown);
        box.IsDropDownOpen = false;  // as a press on an empty place does: the focus stays
        await Pilot.Settle();
        Assert.Empty(picks);
        Assert.Equal("", box.Text);
        window.Close();
    }

    /// <summary>An answer for older requirements does not show. The changes that the tool names have enough digits, and also name what is not a number.</summary>
    [AvaloniaFact(Timeout = 60_000)]
    public async Task TheDesignAnswerIsForTheRequirementsOnTheScreen()
    {
        var before = App.Tuner;
        var reply = new TaskCompletionSource();
        var searches = 0;
        App.Tuner = async (name, _, _, _, _) =>
        {
            if (name != "design") return """{"error":"none"}""";
            searches++;
            await reply.Task;
            return """{"result":{"options":[],"assumed":[],"blocked":[{"key":"takeoff_kg","asked":0.2,"best":0.249},{"key":"cells","asked":2,"best":4},{"key":"chemistry","asked":"liion","best":"lipo"},{"key":"twr","asked":2,"best":1.27}]}}""";
        };
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("none"), 10, "message of the first check");  // it opens above the tabs and moves them
            await me.Click(me.Find<TabItem>("Design"));
            await me.Fill("Takeoff weight, at most (kg)", "0.2");
            await me.Click(me.Find<Button>("Find the best design"));
            await me.Fill("Takeoff weight, at most (kg)", "0.3");
            reply.SetResult();
            await me.Until(() => me.Find<Button>("Find the best design").IsEffectivelyEnabled && searches == 1, 10, "end of the first search");
            await Pilot.Settle();
            Assert.False(me.Sees("0.249"));
            Assert.True(me.Sees("changed during the search"));
            await me.Click(me.Find<Button>("Find the best design"));
            await me.Until(() => me.Sees("at least 0.249 kg, instead of 0.2 kg"), 10, "answer");
            Assert.True(me.Sees("4 S, instead of 2 S") && me.Sees("LiPo, instead of Li-ion") && me.Sees("at most 1.27, instead of 2"));
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>One screen with each fault that the audit must find, and the same screen without them.</summary>
    [AvaloniaFact]
    public async Task TheAuditFindsWhatItClaims()
    {
        static Control At(Control c, double x, double y) { Canvas.SetLeft(c, x); Canvas.SetTop(c, y); return c; }
        static Button Big(string name) => new() { Content = name, Width = 80, Height = 30 };
        static TextBox Field(string name, double width) { var t = new TextBox { Text = "123456.789", Width = width, Height = 30 }; AutomationProperties.SetName(t, name); return t; }
        async Task<string> Faults(params Control[] controls)
        {
            var canvas = new Canvas();
            canvas.Children.AddRange(controls);
            var window = new Window { Width = 500, Height = 300, Content = canvas };
            window.Show();
            await Pilot.Settle();
            var found = string.Join("\n", Audit(window, new Pilot(window)));
            window.Close();
            return found;
        }
        static Border Sub(Control c) { var b = new Border { Child = c, Padding = new Thickness(2) }; b.Classes.Add("subpanel"); return b; }
        Assert.Equal("", await Faults(At(Big("Fine"), 10, 10), At(Field("Mass", 160), 10, 60), At(Sub(Big("Inner")), 200, 10), At(new Border { Width = 200, ClipToBounds = true, Child = new TextBlock { Text = "Short", HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Left } }, 10, 120)));
        Assert.Contains("cut by its parent", await Faults(At(new Border { Width = 40, Height = 20, ClipToBounds = true, Child = new Canvas { Children = { new TextBlock { Text = "A long text here" } } } }, 10, 10)));
        Assert.Contains("\"Mass\" cuts its value", await Faults(At(Field("Mass", 50), 10, 10)));
        Assert.Contains("touches", await Faults(At(Sub(Big("Inner")), 100, 10), At(Big("Outer"), 182, 12)));
        Assert.Contains("\"Left\" goes over the side of the window", await Faults(At(Big("Left"), -20, 10)));
        Assert.Contains("\"Low\" goes over the side of the window", await Faults(At(Big("Low"), 10, 290)));
    }

    /// <summary>An edit shows its result fast: a person who tries parts must not wait.</summary>
    [AvaloniaFact(Timeout = 120_000)]
    public async Task AnEditShowsNewFiguresWithinASecond()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            var times = new List<double>();
            foreach (var pitch in new[] { "3.5", "5.5", "3.8" })
            {
                var old = view.HudTextForTest;
                await me.Fill("Propeller pitch", pitch);
                times.Add(await Figures(me, finished, $"\"pitch_in\":{pitch}"));
                Assert.NotEqual(old, view.HudTextForTest);
            }
            Note($"edit to new figures: {string.Join(", ", times.Select(t => $"{t:0.00}"))} s");
            Assert.True(times.Order().ElementAt(1) < 1.0, $"median {times.Order().ElementAt(1):0.00} s from the last key to the new figures");
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>A wrong value: its field has a red line and tells the reason, and no other field has one. The line goes away with the error.</summary>
    [AvaloniaFact(Timeout = 120_000)]
    public async Task AWrongValueMarksItsField()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        string[] Marked() => [.. me.All<TextBox>().Where(b => b.Classes.Contains("wrong")).Select(b => Pilot.Name(b))];
        try
        {
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            Assert.Empty(Marked());
            await me.Fill("Propeller diameter", "0");
            await me.Until(() => Marked().Length > 0, 10, "mark");
            Assert.StartsWith("Propeller diameter", Assert.Single(Marked()));
            Assert.Contains("must be > 0", Avalonia.Automation.AutomationProperties.GetHelpText(me.Find<TextBox>("Propeller diameter")));
            await me.Click(me.Find<TextBox>("Propeller pitch"));  // the line stays when the focus goes away
            var line = me.Find<TextBox>("Propeller diameter").GetVisualDescendants().OfType<Border>().First(b => b.Name == "PART_BorderElement");
            Assert.Equal(UiTheme.ErrFg(false).ToString(), line.BorderBrush!.ToString());
            Shot(window, "wrong-field");
            Assert.Empty(Audit(window, me));
            await me.Fill("Propeller diameter", ".");  // not a number: the app finds this without the worker
            await me.Until(() => me.Sees("Propeller diameter: enter a number."), 10, "message");
            Assert.StartsWith("Propeller diameter", Assert.Single(Marked()));
            await me.Fill("Propeller diameter", "10");
            await me.Until(() => Marked().Length == 0 && !me.Sees("—"), 10, "end of the mark");
            Assert.True(string.IsNullOrEmpty(Avalonia.Automation.AutomationProperties.GetHelpText(me.Find<TextBox>("Propeller diameter"))));

            async Task Wrong(string field, string wrong, string right, params string[] marks)
            {
                await me.Fill(field, wrong);
                await me.Until(() => Marked().Length > 0, 10, $"mark for {field} = {wrong}");
                Assert.Equal(marks.Length == 0 ? [field] : marks, Marked());
                await me.Fill(field, right);
                await me.Until(() => Marked().Length == 0, 10, $"end of the mark for {field}");
            }
            await Wrong("Max payload (kg)", "20", "0.5");  // the weight is right: the payload is too large
            await me.Click(me.Find<Expander>("Per-motor overrides"));
            await me.Click(me.Find<Button>("+ Override motor"));
            await Wrong("Pitch (in)", "40", "", "Prop (in)", "Pitch (in)");  // the fields of the override, not of the main propeller
            await Wrong("KV", ".", "");
            await Wrong("Motor #", "0", "1");
            await Wrong("Cant (°)", "90", "");

            var examples = me.All<ComboBox>().First(b => Pilot.Name(b) == "Example");
            examples.SelectedIndex = examples.Items.IndexOf("Fixed-wing plane");
            await me.Until(() => me.Sees("Stall speed"), 20, "figures of the plane");
            Assert.Equal("", me.Find<TextBox>("Motor KV (rpm/V)").Text ?? "");  // no motor data: blank fields, and no error
            Assert.Empty(Marked());
            Assert.DoesNotContain("\"kv\"", finished.ToArray()[^1]);
            await Wrong("Span (mm)", "0", "1800");
            await Wrong("Span (mm)", "", "1800");  // a blank field that is necessary
            await Wrong("Max (°)", "90", "20");
            foreach (var section in me.All<Expander>().ToArray()) section.IsExpanded = false;
            view.SetFieldForTest("aero.airspeed_min_ms", "50");
            await me.Until(() => Marked().Length == 2, 10, "a mark in a closed section");  // the minimum and the cruise airspeed: the section opens

            examples.SelectedIndex = examples.Items.IndexOf("QuadPlane");
            await me.Until(() => Marked().Length == 0, 10, "end of the marks for another vehicle");
            view.SetFieldForTest("aero.airspeed_min_ms", "");
            view.SetFieldForTest("vtol.assist_speed_ms", "16");
            await me.Until(() => finished.ToArray()[^1].Contains("\"assist_speed_ms\":16"), 10, "check");
            Assert.Empty(Marked());
            await view.InvokeTuneForTest();
            Assert.Equal(2, Marked().Length);  // only the tune knows this limit
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>The number of an airfoil gives the shape and the values of the wing. A wrong number marks its field and tells what to type.</summary>
    [AvaloniaFact(Timeout = 120_000)]
    public async Task AnAirfoilNumberGivesTheSectionOfTheWing()
    {
        var before = App.Tuner;
        App.Tuner = RealWorker();
        var (window, view, me) = Start();
        Avalonia.Controls.Shapes.Polygon Section() => me.Find<Canvas>("Section of wing 1").Children.OfType<Avalonia.Controls.Shapes.Polygon>().Single();
        double Middle() => Section().Points.Average(p => p.Y);
        try
        {
            var examples = me.All<ComboBox>().First(b => Pilot.Name(b) == "Example");
            examples.SelectedIndex = examples.Items.IndexOf("Fixed-wing plane");
            await me.Until(() => me.Sees("Symmetrical: no lift at"), 30, "section without an airfoil");
            var flat = Middle();
            await me.Fill("Airfoil", "4412");
            await me.Until(() => me.Sees("NACA 4412: no lift at -4."), 20, "section of the airfoil");
            Assert.True(Middle() < flat - 2);  // the camber is up
            Assert.Equal(1, me.All<TextBlock>().Count(t => (t.Text ?? "").StartsWith("NACA 4412:")));  // the tail keeps its own
            Assert.Equal("4412", (string)view.Read().Item1!["wings"]![0]!["airfoil"]!);
            Shot(window, "airfoil");
            Assert.Empty(Audit(window, me));
            await me.Fill("Airfoil", "99");
            await me.Until(() => me.Find<TextBox>("Airfoil").Classes.Contains("wrong"), 20, "mark");
            Assert.Contains("NACA 2412", Avalonia.Automation.AutomationProperties.GetHelpText(me.Find<TextBox>("Airfoil")));
            Shot(window, "airfoil wrong");
            await me.Fill("Airfoil", "NACA 23012");
            await me.Until(() => me.Sees("NACA 23012: no lift at"), 20, "section of a 5-digit airfoil");
            view.ToggleThemeForTest();
            await Pilot.Settle();
            Shot(window, "airfoil dark");
            Assert.Empty(Audit(window, me));
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>The 3D view has the quarter chord of each tip where the tuner has it. The values are aero.span_points at -0.5 and 0.5.</summary>
    [Theory]
    [InlineData("a swept fin", new[] { -0.6, 0, -0.2 }, 0.5, 0.06, 0, 90, 30, new[] { -0.4557, 0, 0.05 }, new[] { -0.7443, 0, -0.45 })]
    [InlineData("a fin given with its top down", new[] { -0.6, 0, -0.2 }, 0.5, 0.06, 0, -90, 30, new[] { -0.7443, 0, -0.45 }, new[] { -0.4557, 0, 0.05 })]
    [InlineData("the right half of a V-tail", new[] { -0.6, 0.18, -0.15 }, 0.5, 0.06, 2, 40, 20, new[] { -0.5035, -0.0115, 0.0074 }, new[] { -0.6965, 0.3715, -0.3074 })]
    [InlineData("the left half of a V-tail", new[] { -0.6, -0.18, -0.15 }, 0.5, 0.06, 2, -40, 20, new[] { -0.6965, -0.3715, -0.3074 }, new[] { -0.5035, 0.0115, 0.0074 })]
    [InlineData("a swept wing with dihedral", new[] { 0.02, 0, -0.03 }, 1.2, 0.24, 3, 5, 25, new[] { -0.2621, -0.5977, -0.0676 }, new[] { -0.2621, 0.5977, -0.0676 })]
    [InlineData("a swept wing", new[] { 0.02, 0, -0.03 }, 1.2, 0.24, 0, 0, 25, new[] { -0.2598, -0.6, -0.03 }, new[] { -0.2598, 0.6, -0.03 })]
    public void TheWingOfThe3DViewIsWhereTheTunerHasIt(string what, double[] position, double span, double area, double incidence, double dihedral, double sweep, double[] left, double[] right)
    {
        var (at, sides) = MainView.Skin(new System.Text.Json.Nodes.JsonObject
        {
            ["span_m"] = span, ["area_m2"] = area, ["incidence_deg"] = incidence, ["dihedral_deg"] = dihedral, ["sweep_deg"] = sweep,
            ["position_m"] = new System.Text.Json.Nodes.JsonArray(position[0], position[1], position[2]),
        });
        foreach (var (side, tip) in new[] { (-1.0, left), (1.0, right) })
        {
            var (x, y, z) = at(0.25, 0, side);
            var off = Math.Sqrt(Math.Pow(x - tip[0], 2) + Math.Pow(y - tip[1], 2) + Math.Pow(z - tip[2], 2));
            Assert.True(off < 2e-4, $"{what}, side {side}: {1000 * off:0} mm from the tuner");
        }
        Assert.Equal(Math.Abs(position[1]) < 1e-3 && Math.Abs(dihedral) < 85, sides.Length == 3);  // only two halves have a bend
    }

    /// <summary>A wing with the values of a polar is not called symmetrical, and a large Reynolds number has its separators.</summary>
    [Fact]
    public void TheSectionTextSaysWhereTheValuesComeFrom()
    {
        static string Text(string json) => MainView.SectionText(System.Text.Json.Nodes.JsonNode.Parse(json)!);
        Assert.StartsWith("Your values: no lift at -3.0°, largest lift coefficient of the wing 1.21,", Text("""{"airfoil":null,"own":true,"zero_lift_deg":-3.0,"cl_max":1.21,"cm0":-0.05,"reynolds":250400}"""));
        Assert.StartsWith("Symmetrical:", Text("""{"airfoil":null,"own":false,"zero_lift_deg":0.0,"cl_max":1.08,"cm0":0.0,"reynolds":250400}"""));
        Assert.EndsWith("Reynolds number of 1,279,000.", Text("""{"airfoil":"NACA4412","own":false,"zero_lift_deg":-4.1,"cl_max":1.4,"cm0":-0.08,"reynolds":1279400}"""));
    }

    /// <summary>Each vehicle of the example list has its figures, with no error.</summary>
    [AvaloniaFact(Timeout = 180_000)]
    public async Task EachExampleHasItsFigures()
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start();
        try
        {
            var examples = me.All<ComboBox>().First(b => Pilot.Name(b) == "Example");
            for (var i = examples.Items.Count - 1; i >= 0; i--)
            {
                finished.Clear();
                examples.SelectedIndex = i;
                await me.Until(() => finished.ToArray().Any(c => c.StartsWith("check ")), 20, $"figures of {examples.Items[i]}");
                await Pilot.Settle();
                Assert.False(me.Sees("—"), $"{examples.Items[i]} has no figures");
                Assert.DoesNotContain(me.All<TextBox>(), b => b.Classes.Contains("wrong"));
            }
        }
        finally { App.Tuner = before; view.StopTimers(); window.Close(); }
    }

    /// <summary>Each screen, in the default and the smallest window, light and dark.</summary>
    [AvaloniaTheory(Timeout = 180_000)]
    [InlineData(1220, 820, false)]
    [InlineData(960, 600, false)]
    [InlineData(1220, 820, true)]
    [InlineData(960, 600, true)]
    public async Task EachScreenIsReadableAndReachable(int width, int height, bool dark)
    {
        var (before, finished) = (App.Tuner, new List<string>());
        App.Tuner = RealWorker(finished: finished);
        var (window, view, me) = Start(width, height);
        var problems = new SortedSet<string>();
        try
        {
            if (dark) await me.Click(me.Find<Button>("Dark theme"));
            await me.Until(() => me.Sees("Hover throttle") && !me.Sees("—"), 60, "live figures");
            var size = $"{width}x{height}{(dark ? " dark" : "")}";
            foreach (var section in me.All<Expander>().ToArray()) section.IsExpanded = true;
            await Pilot.Settle();
            async Task Screen(string name)
            {
                Shot(window, $"{size} {name}");
                foreach (var p in Audit(window, me)) problems.Add($"{name}: {p}");
                foreach (var p in await NotOnTheTabKey(window, me)) problems.Add($"{name}: {p}");
            }
            await Screen("Airframe");
            await me.Click(me.Find<TabItem>("Design"));
            await me.Fill("Hover time, at least (min)", "20");
            await me.Click(me.Find<CheckBox>("Separate avionics battery"));
            await me.Click(me.Find<Button>("Find the best design"));
            await me.Until(() => me.Sees("Option 1"), 60, "design");
            await Screen("Design");
            me.Find<ComboBox>("Kind of vehicle").SelectedIndex = 1;
            await Pilot.Settle();
            await me.Click(me.Find<Button>("Find the best design"));
            await me.Until(() => me.Sees("Option 1"), 60, "design of a plane");
            await Screen("Design plane");
            await me.Click(me.Find<TabItem>("Airframe"));
            foreach (var add in new[] { "+ Override motor", "+ Add wing", "+ Add surface" })
            {
                if (add == "+ Add wing") await me.Click(me.Find<CheckBox>("Enable wings"));
                if (add == "+ Add surface") { view.SetVtolModeForTest("quadplane"); await Pilot.Settle(); }
                await me.Click(me.Find<Button>(add));
            }
            await Screen("Rows");
            await me.Click(me.Find<CheckBox>("Enable wings"));
            view.SetFrameByClassForTest(0);  // Custom layout: a row for each motor
            await Pilot.Settle();
            await me.Click(me.Find<Button>("+ Add motor"));  // CCW is the longer text
            await Screen("Custom layout");
            view.SetFrameByClassForTest(1, 1);
            await me.Click(me.Find<Button>("First-flight tune"));
            await me.Until(() => me.All<SplitButton>().Any(b => Pilot.Name(b).StartsWith("Export tune")), 120, "tune");
            await Screen("Tune");
            await me.Click(me.Find<TabItem>("Log"));
            await Screen("Log");
            view.ShowLogForTest(JsonNode.Parse("""{"guard":[],"dmod":{"roll":1.0,"pitch":1.0},"surfaces":[],"axes":[{"axis":"roll","tracking":{"rate_error_rms_deg_s":12.2,"rate_target_rms_deg_s":12.9}},{"axis":"pitch"}],"noise_text":["Motor lines: 80.1 Hz","Check first: the motors turn at 4800 RPM","Change: INS_HNTCH_FREQ 60 -> 80"],"calibration":{"flown":[{"axis":"roll","pm":[3.4,27.2],"gm":[0.4,4.3],"verdict":"high"},{"axis":"pitch","pm":[35.0,56.0],"gm":[5.0,12.0],"verdict":"near"}]}}""")!, "hover.bin");
            await Pilot.Settle();
            await Screen("Log result");
            await me.Click(me.Find<TabItem>("Compare"));
            await me.Click(me.Find<Button>("Keep this airframe"));
            await me.Click(me.Find<Button>("Keep this airframe"));
            await Screen("Compare");
            await me.Click(me.Find<TabItem>("Airframe"));
            foreach (var (cls, name) in new[] { (6, "Helicopter"), (7, "Tricopter"), (9, "Coaxial"), (-2, "Plane") })
            {
                finished.Clear();
                view.SetFrameByClassForTest(cls);
                await me.Until(() => finished.Any(c => c.StartsWith("check ")), 20, $"figures of the {name}");
                await Pilot.Settle();
                await Screen(name);
            }
            Note($"{size}: {problems.Count} problems");
            foreach (var p in problems) Note("  " + p);
            Assert.True(problems.Count == 0, $"{size}:\n{string.Join("\n", problems)}");
        }
        finally { App.Tuner = before; view.StopTimers(); if (dark) view.ToggleThemeForTest(); window.Close(); }
    }

    static bool Interactive(Control c) => c.TemplatedParent == null && c is Button or TextBox or ComboBox or PartBox or CheckBox or TabItem or SplitButton or Expander;

    static IEnumerable<string> Audit(Window window, Pilot me)
    {
        const double target = 24;  // px: WCAG 2.2, 2.5.8 Target Size (Minimum)
        foreach (var c in me.All<Control>().Where(Interactive))
        {
            var name = Pilot.Name(c);
            if (string.IsNullOrWhiteSpace(name) || (c is TextBox or ComboBox or PartBox && AutomationProperties.GetName(c) is null or ""))
                yield return $"{c.GetType().Name} has no name for a screen reader: \"{(c as TextBox)?.PlaceholderText}\" under \"{Near(c)}\"";
            if (c.Bounds.Width < target || c.Bounds.Height < target) yield return $"\"{name}\" is {c.Bounds.Width:0}x{c.Bounds.Height:0} px, less than {target} px";
            if (c is not Expander && TopLevel.GetTopLevel(c) == window && !Within(Place(c), Seen(c), 0.5)) yield return $"\"{name}\" goes over the side of the window or of its parent ({Place(c)} in {Seen(c)})";
            if (c is TextBox { TextWrapping: TextWrapping.NoWrap } box && box.GetVisualDescendants().OfType<ScrollViewer>().FirstOrDefault() is { } text && text.Extent.Width > text.Viewport.Width + 1)
                yield return $"\"{name}\" cuts its value ({text.Extent.Width:0} px in {text.Viewport.Width:0}): \"{box.Text}\"";
        }
        Rect Place(Visual c) => c.TransformToVisual(window) is { } m ? new Rect(c.Bounds.Size).TransformToAABB(m) : default;  // with the scale of a Viewbox
        static bool Within(Rect inner, Rect outer, double slack) => outer.Inflate(slack).Contains(inner);
        // The part of the window that can show a control: inside each ancestor that clips. In a direction that scrolls, there is no limit.
        Rect Seen(Visual c)
        {
            var (x0, y0, x1, y1, freeX, freeY) = (0.0, 0.0, window.Bounds.Width, window.Bounds.Height, false, false);
            foreach (var a in c.GetVisualAncestors().Where(a => a.ClipToBounds && a != window))
            {
                var r = Place(a);
                if (a is ScrollContentPresenter s) (freeX, freeY) = (freeX || s.Extent.Width > s.Viewport.Width + 1, freeY || s.Extent.Height > s.Viewport.Height + 1);
                if (!freeX) (x0, x1) = (Math.Max(x0, r.Left), Math.Min(x1, r.Right));
                if (!freeY) (y0, y1) = (Math.Max(y0, r.Top), Math.Min(y1, r.Bottom));
            }
            const double far = 1e5;
            return new Rect(new Point(freeX ? -far : x0, freeY ? -far : y0), new Point(freeX ? far : x1, freeY ? far : y1));
        }
        // The buttons of a WrapPanel are one control of joined parts (Roll, Pitch, Yaw).
        foreach (var siblings in me.All<Control>().Where(c => Interactive(c) && c is not (Expander or TabItem)).GroupBy(c => c.FindAncestorOfType<ScrollViewer>()))
        {
            foreach (var c in siblings)
                if (c.GetVisualAncestors().OfType<Border>().FirstOrDefault(b => b.Classes.Contains("subpanel")) is { } panel && Place(panel).Deflate(panel.Padding) is var inner && !Within(Place(c), inner, 1))
                    yield return $"\"{Pilot.Name(c)}\" goes over the side of its panel ({Place(c)} in {inner})";
            var row = siblings.ToArray();
            for (var i = 0; i < row.Length; i++)
                for (var j = 0; j < i; j++)
                    if (!row[j].IsVisualAncestorOf(row[i]) && !(row[i] is Button && row[i].Parent is WrapPanel strip && row[j].Parent == strip) && Place(row[i]).Inflate(1).Intersects(Place(row[j]))) yield return $"\"{Pilot.Name(row[i])}\" touches \"{Pilot.Name(row[j])}\" ({Place(row[i])}, {Place(row[j])})";
        }
        foreach (var c in me.All<ContentControl>())
            if (c.Content is string s && s.Replace("__", "").Contains('_')) yield return $"\"{s}\" loses its underscore: the button reads it as an access key";
        foreach (var t in me.All<TextBlock>().Where(t => t.IsEffectivelyEnabled && !string.IsNullOrWhiteSpace(Said(t))))
        {
            var size = t.FontSize * (t.TransformToVisual(TopLevel.GetTopLevel(t)!)?.M22 ?? 1);  // with the scale of a Viewbox
            if (size < 11) yield return $"text of {size:0.#} px: \"{Said(t)}\"";
            var wraps = t.TextWrapping != TextWrapping.NoWrap;
            var free = new TextBlock
            {
                Text = t is AccessText ? t.Text?.Replace("__", "_") : string.IsNullOrEmpty(t.Text) ? t.Inlines?.Text : t.Text, Padding = t.Padding, TextWrapping = t.TextWrapping, LineHeight = t.LineHeight,
                FontSize = t.FontSize, FontFamily = t.FontFamily, FontWeight = t.FontWeight, FontStyle = t.FontStyle, FontFeatures = t.FontFeatures,
            };
            free.Measure(new Size(wraps ? t.Bounds.Width + 0.5 : double.PositiveInfinity, double.PositiveInfinity));
            if (free.DesiredSize.Width > t.Bounds.Width + 1.5) yield return $"cut text ({free.DesiredSize.Width:0} px in {t.Bounds.Width:0}): \"{Said(t)}\"";
            if (free.DesiredSize.Height > t.Bounds.Height + 1.5) yield return $"cut text ({free.DesiredSize.Height:0} px high in {t.Bounds.Height:0}): \"{Said(t)}\"";
            if (TopLevel.GetTopLevel(t) == window && !Within(Place(t), Seen(t), 1.5)) yield return $"cut by its parent ({Place(t)} in {Seen(t)}): \"{Said(t)}\"";
            if (t.Foreground is ISolidColorBrush ink && Paper(t) is Color paper)
            {
                var faded = t.GetVisualAncestors().Prepend(t).Aggregate(1.0, (o, v) => o * v.Opacity);
                var ratio = Contrast(Over(ink.Color, ink.Opacity * faded, paper), paper);
                var need = t.FontSize >= 24 || (t.FontSize >= 18.7 && t.FontWeight >= FontWeight.Bold) ? 3.0 : 4.5;  // WCAG 2.2, 1.4.3
                if (ratio < need - 0.005) yield return $"contrast {ratio:0.0} of {need}: \"{Said(t)}\"";
            }
        }
    }

    static string Said(TextBlock t) { var s = (string.IsNullOrEmpty(t.Text) ? t.Inlines?.Text : t.Text) ?? ""; return s.Length > 50 ? s[..50] + "…" : s; }
    static string Near(Control c) => c.GetVisualAncestors().OfType<Expander>().FirstOrDefault() is { } e ? Pilot.Name(e.Header as Control ?? e).Split('\n')[0] : "";

    // The opaque colour behind a text.
    static Color? Paper(Visual v)
    {
        foreach (var a in v.GetVisualAncestors())
        {
            var brush = a switch { Border b => b.Background, Panel p => p.Background, ContentPresenter c => c.Background, TemplatedControl t => t.Background, _ => null };
            if (brush is ISolidColorBrush s && s.Color.A * s.Opacity > 0)
                return s.Color.A * s.Opacity >= 254 ? s.Color : Paper(a) is Color under ? Over(s.Color, s.Opacity, under) : null;
            if (brush is not (null or ISolidColorBrush)) return null;
        }
        return null;
    }

    static Color Over(Color c, double opacity, Color under)
    {
        var a = c.A / 255.0 * opacity;
        byte Mix(byte x, byte y) => (byte)Math.Round(a * x + (1 - a) * y);
        return Color.FromRgb(Mix(c.R, under.R), Mix(c.G, under.G), Mix(c.B, under.B));
    }

    static double Contrast(Color a, Color b)
    {
        static double Light(Color c)
        {
            static double F(byte v) { var x = v / 255.0; return x <= 0.04045 ? x / 12.92 : Math.Pow((x + 0.055) / 1.055, 2.4); }
            return 0.2126 * F(c.R) + 0.7152 * F(c.G) + 0.0722 * F(c.B);
        }
        var (x, y) = (Light(a), Light(b));
        return (Math.Max(x, y) + 0.05) / (Math.Min(x, y) + 0.05);
    }

    /// <summary>The audit finds each kind of problem: an audit that is blind would pass every screen.</summary>
    [AvaloniaFact]
    public async Task TheAuditFindsABadScreen()
    {
        var panel = new StackPanel
        {
            Background = Brushes.White,
            Children =
            {
                new TextBlock { Text = "faint", Foreground = Brushes.LightGray },
                new TextBlock { Text = "faded", Foreground = Brushes.Black, Opacity = 0.3 },
                new TextBlock { Text = "tiny", FontSize = 8 },
                new TextBlock { Text = "a long text in a small space", Width = 40 },
                new TextBox { PlaceholderText = "no name" },
                new Button { Content = "x", Padding = default, MinHeight = 0, Width = 12, Height = 12 },
                new Button { Content = "SOME_PARAM" },
                new Button { Content = "too wide", Width = 500 },
                new Button { Content = "no tab", IsTabStop = false },
                new TextBlock { Text = "words that need more than one line", TextWrapping = TextWrapping.Wrap, Width = 80, Height = 16 },
                new TextBlock { Text = "padded", Padding = new Thickness(20, 0), Width = 50 },
                new Expander { Header = "closed off", Focusable = false, IsTabStop = false },
                new Border
                {
                    Classes = { "subpanel" }, Padding = new Thickness(8), Width = 200, HorizontalAlignment = Avalonia.Layout.HorizontalAlignment.Left,
                    Child = new StackPanel
                    {
                        Children =
                        {
                            new Button { Content = "above" }, new CheckBox { Content = "between", Margin = new Thickness(0, 8), IsVisible = false },
                            new Button { Content = "below" }, new Button { Content = "out of the panel", Width = 190, Margin = new Thickness(0, 8, -20, 0) },
                        },
                    },
                },
            },
        };
        var window = new Window { Width = 300, Height = 700, Content = panel };
        window.Show();
        await Pilot.Settle();
        var me = new Pilot(window);
        me.Find<Expander>("closed off").GetVisualDescendants().OfType<ToggleButton>().Single().IsTabStop = false;
        var found = string.Join("\n", Audit(window, me).Concat(await NotOnTheTabKey(window, me)));
        window.Close();
        foreach (var part in new[] { "contrast 1.5 of 4.5: \"faint\"", "of 4.5: \"faded\"", "text of 8 px", "cut text", "TextBox has no name", "\"x\" is 12x12 px",
                     "loses its underscore", "\"too wide\" goes over", "does not reach \"no tab\"", "px high in 16", "\"padded\"",
                     "does not reach \"closed off\"", "\"below\" touches \"above\"", "\"out of the panel\" goes over the side of its panel" })
            Assert.Contains(part, found);
        Assert.DoesNotContain("reach \"too wide\"", found);
    }

    [Fact]
    public void TheContrastFormulaGivesTheKnownValues()
    {
        Assert.Equal(21.0, Contrast(Colors.Black, Colors.White), 2);
        Assert.Equal(4.54, Contrast(Color.Parse("#767676"), Colors.White), 2);
    }

    // Press Tab until the focus comes back to its start. The tabs of a TabControl are one stop: the arrow keys change the tab.
    static async Task<List<string>> NotOnTheTabKey(Window window, Pilot me)
    {
        var seen = new HashSet<Control>();
        for (var i = 0; i < 400; i++)
        {
            await me.Press(PhysicalKey.Tab);
            if (window.FocusManager?.GetFocusedElement() is not Control c) continue;
            if (!seen.Add(c)) break;
        }
        var reached = seen.SelectMany(c => c.GetVisualAncestors().OfType<Control>().Prepend(c)).ToHashSet();
        return [.. me.All<Control>().Where(c => Interactive(c) && c.IsEffectivelyEnabled && c is not TabItem && !reached.Contains(c))
            .Select(c => $"the Tab key does not reach \"{Pilot.Name(c)}\" ({c.GetType().Name})")];
    }
}
