using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

public sealed class ActiveMeasurementService : IActiveMeasurementService
{
    public MeasurementResult? ActiveResult { get; private set; }
    public LabeledPointCloud? ActiveLabeledCloud { get; private set; }
    public event EventHandler<MeasurementResult?>? ActiveResultChanged;

    public void SetActiveResult(MeasurementResult? result, LabeledPointCloud? labeledCloud = null)
    {
        ActiveResult = result;
        ActiveLabeledCloud = labeledCloud;
        ActiveResultChanged?.Invoke(this, result);
    }
}

/// <summary>Holds the operator crop box; persists it to settings through the supplied callback.</summary>
public sealed class MeasurementRegionService : IMeasurementRegionService
{
    private readonly Action<MeasurementRegion>? _persist;

    public MeasurementRegionService(MeasurementRegion? initial = null, Action<MeasurementRegion>? persist = null)
    {
        Region = (initial ?? new MeasurementRegion()).Normalized();
        _persist = persist;
    }

    public MeasurementRegion Region { get; private set; }
    public event EventHandler<MeasurementRegion>? RegionChanged;

    public void SetRegion(MeasurementRegion region, bool persist = true)
    {
        Region = region.Normalized();
        RegionChanged?.Invoke(this, Region);
        if (persist) _persist?.Invoke(Region);
    }
}
