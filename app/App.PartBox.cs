// A catalog list with a search: the parts whose names hold all the typed words.
using System;
using System.Linq;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Controls.Primitives;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Threading;
using Avalonia.VisualTree;

namespace ArduMorph;

/// <summary>Type words of a name in any order, then press Enter for the first match, or click a part. Only these two pick a part.</summary>
sealed class PartBox : AutoCompleteBox
{
    string[] names = [];
    int index = -1;
    TextBox? box;

    protected override Type StyleKeyOverride => typeof(AutoCompleteBox);

    /// <summary>Reads the catalog and sets Names. It runs each time the box gets the focus.</summary>
    public Func<Task> Fill { get; set; } = () => Task.CompletedTask;
    public event Action<int>? Picked;
    /// <summary>Enter with a search that no part matches.</summary>
    public event Action<string>? NotFound;

    public PartBox(string part, string? name = null)
    {
        AutomationProperties.SetName(this, name ?? $"{part} from the catalog");
        PlaceholderText = "Search the catalog (optional)";
        InnerLeftContent = new TextBlock { Text = part, Width = 58, Margin = new Thickness(8, 0, 0, 0), VerticalAlignment = VerticalAlignment.Center, Opacity = 0.75 };
        HorizontalAlignment = HorizontalAlignment.Stretch;
        (FontSize, MinHeight, CornerRadius, Margin) = (12, 28, UiTheme.Radius, new Thickness(0, 0, 0, 8));
        (MinimumPrefixLength, FilterMode) = (0, AutoCompleteFilterMode.Custom);
        ItemFilter = (search, name) => Matches(search, (string)name!);
        GotFocus += async (_, _) => await Fill();
        // A press on a part moves the focus, which closes the list, and then selects the part. The arrow keys select while the list is open.
        SelectionChanged += (_, _) => { if (!IsDropDownOpen) Pick(SelectedItem as string); };
        // A search without a pick does not stay. Posted: after the selection above.
        LostFocus += (_, _) => Dispatcher.UIThread.Post(() => { if (!IsDropDownOpen && !IsKeyboardFocusWithin) ShowPicked(); });
        // The same for a part that the arrow keys selected, when a press outside closes the list and the focus stays.
        DropDownClosed += (_, _) => Dispatcher.UIThread.Post(() => { if (!IsDropDownOpen && SelectedItem != null && !IsPickedName(Text)) ShowPicked(); });
        AddHandler(PointerReleasedEvent, async (_, e) =>  // the events of the drop-down come here too
        {
            if (box == null || e.InitialPressMouseButton != MouseButton.Left || e.Source is not Visual source || !box.IsVisualAncestorOf(source)) return;
            if (string.IsNullOrEmpty(Text) || IsPickedName(Text)) box.SelectAll();  // the next key starts a search; a click in a search only moves the caret
            await Fill();
            if (IsKeyboardFocusWithin && names.Length > 0) IsDropDownOpen = true;  // the person can leave during a slow load
        }, RoutingStrategies.Bubble, handledEventsToo: true);
        AddHandler(KeyDownEvent, async (_, e) =>
        {
            if (e.Key != Key.Enter || IsPickedName(Text) || (string.IsNullOrWhiteSpace(Text) && SelectedItem == null)) return;
            e.Handled = true;
            if (names.Length == 0) await Fill();
            if (names.Length == 0) return;  // Fill told the error
            if ((SelectedItem as string ?? names.FirstOrDefault(n => Matches(Text, n))) is { } name) Pick(name);
            else NotFound?.Invoke(Text!);
        }, RoutingStrategies.Tunnel);
    }

    bool IsPickedName(string? text) => index >= 0 && text == names[index];

    // The name of the picked part in the box is not a search: the list then shows all the parts.
    bool Matches(string? search, string name) => string.IsNullOrWhiteSpace(search) || IsPickedName(search)
        || search.Split(' ', StringSplitOptions.RemoveEmptyEntries).All(word => name.Contains(word, StringComparison.OrdinalIgnoreCase));

    public string[] Names
    {
        get => names;
        set { names = value; ItemsSource = value; }
    }

    /// <summary>The part that the box shows, or -1. Setting it does not raise Picked.</summary>
    public int Index
    {
        get => index;
        set { index = value; ShowPicked(); }
    }

    public void Pick(string? name)
    {
        IsDropDownOpen = false;
        if (Array.IndexOf(names, name) is var i && (i < 0 || i == index)) return;  // no match, or the box shows it already
        Index = i;
        Picked?.Invoke(i);
    }

    void ShowPicked()
    {
        SelectedItem = index < 0 ? null : names[index];
        Text = index < 0 ? "" : names[index];
        IsDropDownOpen = false;
    }

    protected override void OnApplyTemplate(TemplateAppliedEventArgs e)
    {
        base.OnApplyTemplate(e);
        box = e.NameScope.Find<TextBox>("PART_TextBox");
        if (box != null) AutomationProperties.SetName(box, AutomationProperties.GetName(this));
        // A press on the part that the arrow keys selected changes no selection, so SelectionChanged does not pick it.
        e.NameScope.Find<SelectingItemsControl>("PART_SelectingItemsControl")?.AddHandler(PointerPressedEvent, (_, press) =>
        {
            // A touch can be the start of a scroll: the list selects at its release, and SelectionChanged picks.
            if (press.Pointer.Type != PointerType.Mouse || !press.Properties.IsLeftButtonPressed) return;
            if ((press.Source as Visual)?.FindAncestorOfType<ListBoxItem>(includeSelf: true) is { } item) Pick(item.DataContext as string);
        }, RoutingStrategies.Bubble, handledEventsToo: true);
    }
}
