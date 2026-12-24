// The STEP import and the Gazebo export below the drawing of the Airframe tab. Desktop only: both work with files on the disk.
using System.IO;
using System.Text.Json.Nodes;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Platform.Storage;

namespace ArduMorph;

public partial class MainView
{
    readonly TextBlock stepText = new() { TextWrapping = TextWrapping.Wrap, FontSize = 13, IsVisible = false };
    readonly TextBox stepPropellers = new() { Width = 190, PlaceholderText = "Name, or numbers: 3, 8, 12, 15" };
    readonly StackPanel stepNames = new() { Orientation = Orientation.Horizontal, Spacing = 8, IsVisible = false };
    Button? turnNose;
    string? stepFile;  // the STEP file of the vehicle on the screen; null after another vehicle comes
    string? stepParts;  // the propeller names that this file was read with
    double stepFront;
    (string File, double Front, string? Parts) stepAsked;  // the last import, also when it failed: the buttons read this file again
    bool stepIsError;

    StackPanel BuildStep()
    {
        AutomationProperties.SetName(stepPropellers, "Propeller parts");
        turnNose = UiTheme.ToolButton("Turn the nose 90°", () => Safe(() => ReadStep(stepAsked.File, stepAsked.Front + 90, stepAsked.Parts)));
        turnNose.IsVisible = false;
        ToolTip.SetTip(turnNose, "The STEP file does not tell which side is the front. Turn it until the nose is right.");
        stepNames.Children.AddRange([
            new TextBlock { Text = "Propeller parts", VerticalAlignment = VerticalAlignment.Center },
            stepPropellers,
            UiTheme.ToolButton("Read again", () => Safe(() => ReadStep(stepAsked.File, null, stepPropellers.Text))),
        ]);
        var row = new WrapPanel { ItemSpacing = 8, LineSpacing = 8 };
        row.Children.AddRange([
            UiTheme.ToolButton("Import STEP file…", () => Safe(ImportStep)),
            UiTheme.ToolButton("Export to Gazebo…", () => Safe(ExportToGazebo)),
            turnNose, stepNames,
        ]);
        return new StackPanel { Spacing = 8, Margin = new Thickness(12, 8), IsVisible = Desktop, Children = { row, stepText } };
    }

    async Task ImportStep()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFilePickerAsync(new() { FileTypeFilter = [new("STEP file of the vehicle") { Patterns = ["*.step", "*.stp", "*.STEP", "*.STP"] }] });
        if (picked.Count == 0 || picked[0].TryGetLocalPath() is not { } path) return;
        stepPropellers.Text = "";
        await ReadStep(path, null);
    }

    internal async Task ReadStep(string path, double? front, string? parts = null)
    {
        if (Busy()) return;
        var mine = edits;
        var (d, problem) = Read();
        if (d == null) { ShowStep(problem, isError: true); return; }
        ShowStep($"Reading {Path.GetFileName(path)}. A large file takes up to some minutes.", isError: false);
        var names = string.IsNullOrWhiteSpace(parts) ? null : parts.Trim();
        var (r, error) = await Long("step", [d, JsonValue.Create(path), front is { } deg ? JsonValue.Create(deg) : null, names == null ? null : JsonValue.Create(names)], steps: false);
        outputDrawer.IsVisible = false;
        if (mine != edits) { ShowStep("The airframe changed during the import. Import the STEP file again.", isError: true); return; }
        if (r == null)
        {
            turnNose!.IsVisible = true;  // the direction of the nose can be the problem
            stepAsked = (path, front ?? 0, names);  // stepFile stays: the vehicle on the screen is still that of the other file
            stepNames.IsVisible = names != null || (error?.Contains("in its name") ?? false);
            ShowStep(error, isError: true);
            return;
        }
        if (!Load(r["spec"]!.DeepClone().AsObject())) return;
        (stepFile, stepParts, stepFront) = (path, names, (double)r["front_deg"]!);
        stepAsked = (path, stepFront, names);
        ShowStep((string)r["text"]!, isError: false);
        turnNose!.IsVisible = true;
    }

    void ShowStep(string? text, bool isError)
    {
        (stepIsError, stepText.Text, stepText.IsVisible) = (isError, text ?? "", !string.IsNullOrEmpty(text));
        ColourStep();
    }

    void ColourStep() => stepText.Foreground = stepIsError ? UiTheme.ErrFg(darkMode) : UiTheme.WarnFg(darkMode);

    internal Button TurnNoseForTest => turnNose!;

    // Another vehicle is on the screen: the shape of the STEP file is not its shape.
    void ForgetStep()
    {
        stepFile = null;
        stepNames.IsVisible = false;
        if (turnNose != null) turnNose.IsVisible = false;
        ShowStep(null, isError: false);
    }

    async Task ExportToGazebo()
    {
        var picked = await TopLevel.GetTopLevel(this)!.StorageProvider.OpenFolderPickerAsync(new() { Title = "Folder for the Gazebo model" });
        if (picked.Count > 0 && picked[0].TryGetLocalPath() is { } folder) await WriteGazebo(folder);
    }

    internal async Task WriteGazebo(string folder)
    {
        if (Busy()) return;
        var (d, problem) = Read();
        if (d == null) { ShowStep(problem, isError: true); return; }
        var (r, error) = await Long("gazebo", [d, JsonValue.Create(folder), stepFile == null ? null : JsonValue.Create(stepFile), JsonValue.Create(stepFront),
            stepParts == null ? null : JsonValue.Create(stepParts)], steps: false);
        outputDrawer.IsVisible = false;
        ShowStep(r == null ? error : (string)r!, isError: r == null);
    }
}
