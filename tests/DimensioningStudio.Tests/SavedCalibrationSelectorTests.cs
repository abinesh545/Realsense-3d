using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;
using DimensioningStudio.Vision.Aruco;
using Xunit;

namespace DimensioningStudio.Tests;

public class SavedCalibrationSelectorTests
{
    private static readonly DateTimeOffset T0 = new(2026, 12, 29, 5, 0, 0, TimeSpan.Zero);
    private static readonly string[] Both = ["A", "B"];

    private static CalibrationProfile Profile(string serial, double minutes, bool world = true)
    {
        var m = ArucoPoseMath.MatrixToArray(Matrix4x4.Identity);
        var pose = new WorldPoseCalibration(
            ArucoBoardPresets.All[0].Board, BoardWorldPlacement.Origin, m, m,
            Vector3.Zero, 0, 0, 0, 0, 0, 0, 0, 0.6, 0, 0.6, 1, 1, 4, 4, [], 0, 0, [], T0);
        return new CalibrationProfile(Guid.NewGuid(), $"{serial}@{minutes}", serial, T0.AddMinutes(minutes),
            CalibrationStatus.WorldCalibrated, new FloorPlaneParameters(0, 0, 1, 0.6, 1, 0), m, null,
            WorldPose: world ? pose : null);
    }

    private static string[] Names(IReadOnlyList<CalibrationProfile> p) => p.Select(x => x.Name).Order().ToArray();

    [Fact]
    public void AfterRestart_LoadsLatestRunForBothCameras()
    {
        var saved = new[] { Profile("A", 0), Profile("B", 0), Profile("A", 60), Profile("B", 60.01) };
        Assert.Equal(["A@60", "B@60.01"], Names(SavedCalibrationSelector.Select(Both, _ => null, saved)));
    }

    [Fact]
    public void DifferentRuns_AreNeverCombined()
    {
        // B was recalibrated alone later: neither its new nor its old profile belongs with A's latest.
        var saved = new[] { Profile("A", 0), Profile("B", 0), Profile("B", 30) };
        Assert.Equal(["A@0"], Names(SavedCalibrationSelector.Select(Both, _ => null, saved)));
    }

    [Fact]
    public void OperatorChoseOlderProfile_PartnerComesFromThatRun()
    {
        var chosen = Profile("A", 0);
        var saved = new[] { chosen, Profile("B", 0), Profile("A", 60), Profile("B", 60) };
        Assert.Equal(["B@0"], Names(SavedCalibrationSelector.Select(Both, s => s == "A" ? chosen : null, saved)));
    }

    [Fact]
    public void AlreadyCalibrated_OrNothingUsable_LoadsNothing()
    {
        var a = Profile("A", 0);
        Assert.Empty(SavedCalibrationSelector.Select(["A"], _ => a, [Profile("A", 60)]));
        Assert.Empty(SavedCalibrationSelector.Select(Both, _ => null, [Profile("A", 0, world: false), Profile("C", 5)]));
    }
}
