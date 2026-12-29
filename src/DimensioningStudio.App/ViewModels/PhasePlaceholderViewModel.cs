using CommunityToolkit.Mvvm.ComponentModel;

namespace DimensioningStudio.App.ViewModels;

/// <summary>
/// Honest phase-gated view for modules scheduled in subsequent development phases (2–7).
/// </summary>
public sealed partial class PhasePlaceholderViewModel : ObservableObject
{
    public string Title { get; }
    public string PhaseBadge { get; }
    public string Description { get; }
    public IReadOnlyList<string> PlannedCapabilities { get; }

    public PhasePlaceholderViewModel(
        string title,
        string phaseBadge,
        string description,
        IReadOnlyList<string> plannedCapabilities)
    {
        Title = title;
        PhaseBadge = phaseBadge;
        Description = description;
        PlannedCapabilities = plannedCapabilities;
    }
}
