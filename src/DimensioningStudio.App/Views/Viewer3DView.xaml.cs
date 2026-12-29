using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Media.Media3D;
using DimensioningStudio.App.Services;
using DimensioningStudio.App.ViewModels;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Vision;
using HelixToolkit.Wpf;
using NVector3 = System.Numerics.Vector3;
using NMatrix = System.Numerics.Matrix4x4;

namespace DimensioningStudio.App.Views;

/// <summary>
/// Two scene modes:
///  • Camera mode (no world calibration): viewer = primary camera frame with Y flipped (+Y up, +Z depth), as before.
///  • World mode (any camera calibrated): viewer = ArUco world frame (Z up, floor Z = 0). The floor, the board, the
///    world axes and each calibrated camera (frustum, 6-DoF body axes, nadir line) are drawn, and the clouds of all
///    calibrated cameras are placed with their camera-to-world transforms.
/// </summary>
public partial class Viewer3DView : UserControl
{
    private Viewer3DViewModel? _vm;
    private bool? _sceneIsWorld;

    public Viewer3DView()
    {
        InitializeComponent();
        BuildAxesVisual();
        DataContextChanged += OnDataContextChanged;
        Viewport3D.PreviewMouseLeftButtonDown += OnViewportMouseDown;
        Viewport3D.PreviewMouseMove += OnViewportMouseMove;
        Viewport3D.PreviewMouseLeftButtonUp += OnViewportMouseUp;
        Loaded += (_, _) => Attach();
        Unloaded += (_, _) => Detach();
    }

    private bool _attached;
    private bool WorldMode => _vm?.IsWorldMode == true;

    private void OnDataContextChanged(object sender, DependencyPropertyChangedEventArgs e)
    {
        Detach();
        _vm = e.NewValue as Viewer3DViewModel;
        Attach();
    }

    private void Attach()
    {
        if (_vm is null || _attached) return;
        _vm.CloudUpdated += OnCloudUpdated;
        _vm.FloorPlaneUpdated += OnFloorPlaneUpdated;
        _vm.BoundingBoxUpdated += OnBoundingBoxUpdated;
        _vm.WorldPoseUpdated += OnWorldPoseUpdated;
        _vm.ResetCameraRequested += OnResetCameraRequested;
        _vm.VisualOptionsChanged += OnVisualOptionsChanged;
        _vm.RegionUpdated += OnRegionUpdated;
        _vm.MeasurementCloudUpdated += OnMeasurementCloudUpdated;
        _attached = true;
        RefreshScene();
    }

    private void Detach()
    {
        if (_vm is null || !_attached) return;
        _vm.CloudUpdated -= OnCloudUpdated;
        _vm.FloorPlaneUpdated -= OnFloorPlaneUpdated;
        _vm.BoundingBoxUpdated -= OnBoundingBoxUpdated;
        _vm.WorldPoseUpdated -= OnWorldPoseUpdated;
        _vm.ResetCameraRequested -= OnResetCameraRequested;
        _vm.VisualOptionsChanged -= OnVisualOptionsChanged;
        _vm.RegionUpdated -= OnRegionUpdated;
        _vm.MeasurementCloudUpdated -= OnMeasurementCloudUpdated;
        _attached = false;
    }

    private void OnFloorPlaneUpdated(object? sender, FloorPlaneParameters? plane) => RefreshScene();
    private void OnBoundingBoxUpdated(object? sender, OrientedBoundingBox3D? obb) => RenderBoundingBox(obb);
    private void OnWorldPoseUpdated(object? sender, WorldPoseCalibration? pose) => RefreshScene();
    private void OnCloudUpdated(object? sender, PointCloudData cloud) => RenderPointClouds();
    private void OnVisualOptionsChanged(object? sender, EventArgs e) => RefreshScene();
    private void OnResetCameraRequested(object? sender, EventArgs e) => ResetViewCamera();
    private void OnMeasurementCloudUpdated(object? sender, EventArgs e) => RenderPointClouds();

    private void OnRegionUpdated(object? sender, EventArgs e)
    {
        if (_drag is not null) return; // the drag renders itself; clouds are recoloured on release
        RenderRegion();
        RenderPointClouds();
    }

    /// <summary>Rebuilds every layer for the current mode; switches the orbit camera when the mode changes.</summary>
    private void RefreshScene()
    {
        if (_vm is null) return;
        bool world = WorldMode;
        if (_sceneIsWorld != world)
        {
            _sceneIsWorld = world;
            Viewport3D.ModelUpDirection = world ? new Vector3D(0, 0, 1) : new Vector3D(0, 1, 0);
            ResetViewCamera();
        }

        UpdateReferenceGrid();
        GridVisual.Visible = _vm.ShowGrid;
        if (_vm.ShowAxes) BuildAxesVisual(); else AxesVisual.Content = null;
        RenderPointClouds();
        RenderFloorPlane(_vm.ActiveFloorPlane);
        RenderBoundingBox(_vm.ActiveBoundingBox);
        RenderWorldReference();
        RenderRegion();
    }

    private void ResetViewCamera()
    {
        if (WorldMode && _vm!.ActiveWorldPose is { } pose)
        {
            // Oblique view from the -Y / +X side, above the floor, framing the board and all cameras.
            var center = new Point3D(pose.Board.BoardWidthMeters * 0.5, -pose.Board.BoardHeightMeters * 0.5, 0.15);
            double extent = 0.6;
            foreach (var cam in _vm.WorldCameras)
            {
                var p = cam.Pose.CameraPositionWorldMeters;
                extent = Math.Max(extent, Math.Sqrt(Math.Pow(p.X - center.X, 2) + Math.Pow(p.Y - center.Y, 2) + Math.Pow(p.Z, 2)));
            }
            var eye = center + (new Vector3D(0.75, -1.25, 0.95) * (extent * 1.35));
            Viewport3D.Camera = new PerspectiveCamera
            {
                Position = eye,
                LookDirection = center - eye,
                UpDirection = new Vector3D(0, 0, 1),
                FieldOfView = 52,
                NearPlaneDistance = 0.01,
                FarPlaneDistance = 50
            };
            return;
        }

        Viewport3D.Camera = new PerspectiveCamera
        {
            Position = new Point3D(0.45, 0.25, -0.35),
            LookDirection = new Vector3D(-0.45, -0.25, 0.78),
            UpDirection = new Vector3D(0, 1, 0),
            FieldOfView = 52,
            NearPlaneDistance = 0.01,
            FarPlaneDistance = 20
        };
    }

    // ------------------------------------------------------------------ world reference (board + cameras)

    private void RenderWorldReference()
    {
        WorldReferenceVisual.Children.Clear();
        if (_vm is null || !_vm.ShowWorldReference || !WorldMode || _vm.ActiveWorldPose is not { } pose0)
        {
            WorldReferenceVisual.Content = null;
            return;
        }

        var group = new Model3DGroup();
        var placement = ArucoPoseMath.ToRowVectorMatrix(ArucoPoseMath.BoardPlacementMatrix(pose0.BoardPlacement));
        var board = pose0.Board;
        double w = board.BoardWidthMeters, h = board.BoardHeightMeters;
        Point3D B(double x, double y) => ToPoint(NVector3.Transform(new NVector3((float)x, (float)y, 0f), placement));

        // Board fill + outline + marker cells.
        var fillBuilder = new MeshBuilder(false, false);
        fillBuilder.AddQuad(B(0, 0), B(w, 0), B(w, -h), B(0, -h));
        var fillMat = Frozen(new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(110, 0x00, 0xC2, 0xD1))));
        group.Children.Add(new GeometryModel3D(fillBuilder.ToMesh(true), fillMat) { BackMaterial = fillMat });

        var edgeBuilder = new MeshBuilder(false, false);
        var outline = new[] { B(0, 0), B(w, 0), B(w, -h), B(0, -h) };
        for (int i = 0; i < 4; i++) edgeBuilder.AddCylinder(outline[i], outline[(i + 1) % 4], 0.0024, 8);
        double step = board.MarkerSizeMeters + board.MarkerGapMeters;
        for (int row = 0; row < board.MarkersY; row++)
        {
            for (int col = 0; col < board.MarkersX; col++)
            {
                double x0 = col * step, y0 = -row * step, s = board.MarkerSizeMeters;
                var c = new[] { B(x0, y0), B(x0 + s, y0), B(x0 + s, y0 - s), B(x0, y0 - s) };
                for (int i = 0; i < 4; i++) edgeBuilder.AddCylinder(c[i], c[(i + 1) % 4], 0.0009, 6);
            }
        }
        group.Children.Add(new GeometryModel3D(edgeBuilder.ToMesh(true), Frozen(new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(0x00, 0xC2, 0xD1))))));

        // Each calibrated camera: body, 6-DoF axes, FOV frustum, optical axis, nadir drop line + floor ring.
        foreach (var cam in _vm.WorldCameras)
        {
            AddCameraModel(group, cam);
            var p = cam.Pose.CameraPositionWorldMeters;
            WorldReferenceVisual.Children.Add(new BillboardTextVisual3D
            {
                Text = $"{cam.Label}  H {cam.Pose.CameraHeightAboveFloorMeters * 100:F1} cm",
                Position = new Point3D(p.X, p.Y, p.Z + 0.05),
                Foreground = new SolidColorBrush(cam.Color),
                Background = new SolidColorBrush(Color.FromArgb(170, 0x0A, 0x0D, 0x12)),
                FontSize = 12,
                Padding = new Thickness(4, 1, 4, 1)
            });
        }

        // Baseline between the first two cameras.
        if (_vm.WorldCameras.Count >= 2)
        {
            var a = _vm.WorldCameras[0].Pose.CameraPositionWorldMeters;
            var b = _vm.WorldCameras[1].Pose.CameraPositionWorldMeters;
            var lineBuilder = new MeshBuilder(false, false);
            AddDashedLine(lineBuilder, ToPoint(a), ToPoint(b), 0.0012, 0.02);
            group.Children.Add(new GeometryModel3D(lineBuilder.ToMesh(true), Frozen(new DiffuseMaterial(new SolidColorBrush(Color.FromRgb(0x9B, 0xA9, 0xBD))))));
            var mid = (a + b) * 0.5f;
            WorldReferenceVisual.Children.Add(new BillboardTextVisual3D
            {
                Text = $"{NVector3.Distance(a, b) * 100:F1} cm",
                Position = new Point3D(mid.X, mid.Y, mid.Z + 0.03),
                Foreground = new SolidColorBrush(Color.FromRgb(0xE8, 0xEE, 0xF5)),
                Background = new SolidColorBrush(Color.FromArgb(150, 0x0A, 0x0D, 0x12)),
                FontSize = 11
            });
        }

        group.Freeze();
        WorldReferenceVisual.Content = group;
    }

    private static void AddCameraModel(Model3DGroup group, WorldCameraInfo cam)
    {
        var desc = ArucoPoseMath.DescribeCameraPose(cam.CameraToWorld);
        var pos = desc.PositionMeters;
        var optical = desc.OpticalAxisWorld;
        var right = desc.RightAxisWorld;
        var up = desc.UpAxisWorld;
        var camPt = ToPoint(pos);
        var mat = Frozen(new DiffuseMaterial(new SolidColorBrush(cam.Color)));

        // Camera body: small box oriented with the camera (D405 is ~42 x 42 x 23 mm).
        var body = new MeshBuilder(false, false);
        var bodyCenter = pos - (optical * 0.012f);
        body.AddBox(ToPoint(bodyCenter), ToVector(right), ToVector(-up), 0.042, 0.042, 0.023);
        group.Children.Add(new GeometryModel3D(body.ToMesh(true), mat));

        // Frustum (D405 depth FOV ~87° x 58°).
        const double frustumDepth = 0.14;
        double halfW = frustumDepth * Math.Tan(87.0 * 0.5 * Math.PI / 180.0);
        double halfH = frustumDepth * Math.Tan(58.0 * 0.5 * Math.PI / 180.0);
        var tip = pos + (optical * (float)frustumDepth);
        var fc = new[]
        {
            tip - (right * (float)halfW) + (up * (float)halfH),
            tip + (right * (float)halfW) + (up * (float)halfH),
            tip + (right * (float)halfW) - (up * (float)halfH),
            tip - (right * (float)halfW) - (up * (float)halfH)
        };
        var frustum = new MeshBuilder(false, false);
        for (int i = 0; i < 4; i++)
        {
            frustum.AddCylinder(camPt, ToPoint(fc[i]), 0.0011, 6);
            frustum.AddCylinder(ToPoint(fc[i]), ToPoint(fc[(i + 1) % 4]), 0.0011, 6);
        }
        group.Children.Add(new GeometryModel3D(frustum.ToMesh(true), mat));
        AddArrow(group, camPt, ToPoint(pos + (optical * 0.2f)), 0.0036, cam.Color);

        // 6-DoF body axes: camera +X (red), +Y (green, image down), +Z optical (blue).
        AddArrow(group, camPt, ToPoint(pos + (right * 0.06f)), 0.0022, Color.FromRgb(0xEF, 0x44, 0x44));
        AddArrow(group, camPt, ToPoint(pos - (up * 0.06f)), 0.0022, Color.FromRgb(0x22, 0xC5, 0x5E));
        AddArrow(group, camPt, ToPoint(pos + (optical * 0.06f)), 0.0022, Color.FromRgb(0x2B, 0x95, 0xFF));

        // Nadir drop line and floor ring at the camera's world XY.
        var nadir = new MeshBuilder(false, false);
        var floorPt = new Point3D(pos.X, pos.Y, 0);
        AddDashedLine(nadir, camPt, floorPt, 0.001, 0.015);
        Point3D? prev = null;
        for (int i = 0; i <= 24; i++)
        {
            double ang = 2.0 * Math.PI * i / 24;
            var rp = new Point3D(pos.X + (0.024 * Math.Cos(ang)), pos.Y + (0.024 * Math.Sin(ang)), 0);
            if (prev is not null) nadir.AddCylinder(prev.Value, rp, 0.0012, 6);
            prev = rp;
        }
        group.Children.Add(new GeometryModel3D(nadir.ToMesh(true), mat));
    }

    private static void AddDashedLine(MeshBuilder builder, Point3D a, Point3D b, double radius, double dash)
    {
        var d = b - a;
        double len = d.Length;
        if (len < 1e-6) return;
        d /= len;
        for (double s = 0; s < len; s += dash * 2)
        {
            double e = Math.Min(len, s + dash);
            builder.AddCylinder(a + (d * s), a + (d * e), radius, 6);
        }
    }

    // ------------------------------------------------------------------ grid / floor / bounding box

    private void UpdateReferenceGrid()
    {
        if (_vm is null) return;

        if (WorldMode && _vm.ActiveWorldPose is { } pose)
        {
            var placement = ArucoPoseMath.ToRowVectorMatrix(ArucoPoseMath.BoardPlacementMatrix(pose.BoardPlacement));
            var c = NVector3.Transform(new NVector3((float)(pose.Board.BoardWidthMeters * 0.5), (float)(-pose.Board.BoardHeightMeters * 0.5), 0f), placement);
            GridVisual.Center = new Point3D(c.X, c.Y, -0.0005);
            GridVisual.Normal = new Vector3D(0, 0, 1);
            GridVisual.LengthDirection = new Vector3D(1, 0, 0);
            double span = 2.0;
            foreach (var cam in _vm.WorldCameras)
            {
                var p = cam.Pose.CameraPositionWorldMeters;
                span = Math.Max(span, (Math.Max(Math.Abs(p.X - c.X), Math.Abs(p.Y - c.Y)) * 2) + 0.6);
            }
            GridVisual.Length = Math.Ceiling(span);
            GridVisual.Width = Math.Ceiling(span);
            GridVisual.MinorDistance = 0.1;
            GridVisual.MajorDistance = 0.5;
            return;
        }

        if (_vm.ActiveFloorPlane is { } plane)
        {
            var nCam = NVector3.Normalize(plane.Normal);
            var nView = new Vector3D(nCam.X, -nCam.Y, nCam.Z);
            var centerCam = nCam * (float)(-plane.D);
            var center = new Point3D(centerCam.X, -centerCam.Y, centerCam.Z);
            var refAxis = Math.Abs(Vector3D.DotProduct(nView, new Vector3D(1, 0, 0))) < 0.9
                ? new Vector3D(1, 0, 0)
                : new Vector3D(0, 1, 0);
            var u = Vector3D.CrossProduct(refAxis, nView);
            u.Normalize();
            GridVisual.Center = center;
            GridVisual.Normal = nView;
            GridVisual.LengthDirection = u;
            GridVisual.Length = 2.0;
            GridVisual.Width = 2.0;
            GridVisual.MinorDistance = 0.1;
            GridVisual.MajorDistance = 0.5;
            return;
        }

        // Default: camera-frame horizontal grid.
        GridVisual.Center = new Point3D(0, -0.35, 0.45);
        GridVisual.Normal = new Vector3D(0, 1, 0);
        GridVisual.LengthDirection = new Vector3D(1, 0, 0);
        GridVisual.Length = 2.0;
        GridVisual.Width = 2.0;
        GridVisual.MinorDistance = 0.1;
        GridVisual.MajorDistance = 0.5;
    }

    private void RenderBoundingBox(OrientedBoundingBox3D? obb)
    {
        if (_vm is null || !_vm.ShowBoundingBox || obb is null || obb.CornersCameraMeters.Length != 8)
        {
            BoundingBoxVisual.Content = null;
            return;
        }

        var pts = new Point3D[8];
        if (WorldMode)
        {
            // Results are fitted in the calibrated floor frame, which is the shared ArUco world frame: draw the
            // floor-frame corners directly (works for single-camera and dual-camera fused results alike).
            if (obb.CornersFloorMeters.Length != 8 || _vm.PrimaryCameraToWorld is null)
            {
                BoundingBoxVisual.Content = null;
                return;
            }
            for (int i = 0; i < 8; i++) pts[i] = ToPoint(obb.CornersFloorMeters[i]);
        }
        else
        {
            for (int i = 0; i < 8; i++)
            {
                var c = obb.CornersCameraMeters[i];
                pts[i] = new Point3D(c.X, -c.Y, c.Z);
            }
        }

        int[,] edges =
        {
            {0, 1}, {1, 2}, {2, 3}, {3, 0},
            {4, 5}, {5, 6}, {6, 7}, {7, 4},
            {0, 4}, {1, 5}, {2, 6}, {3, 7}
        };

        var builder = new MeshBuilder(false, false);
        for (int i = 0; i < edges.GetLength(0); i++)
            builder.AddCylinder(pts[edges[i, 0]], pts[edges[i, 1]], 0.0028, 8);

        var group = new Model3DGroup();
        group.Children.Add(new GeometryModel3D(builder.ToMesh(true), Frozen(new EmissiveMaterial(new SolidColorBrush(Color.FromRgb(0x22, 0xC5, 0x5E))))));
        group.Freeze();
        BoundingBoxVisual.Content = group;
    }

    private void RenderFloorPlane(FloorPlaneParameters? plane)
    {
        if (_vm is null || !_vm.ShowFloorPlane)
        {
            FloorPlaneVisual.Content = null;
            return;
        }

        Point3D center;
        Vector3D nView, u, v;
        double half;
        if (WorldMode && _vm.ActiveWorldPose is { } pose)
        {
            // World floor = Z 0, centred under the board / cameras.
            double cx = pose.Board.BoardWidthMeters * 0.5, cy = -pose.Board.BoardHeightMeters * 0.5;
            half = 0.45;
            foreach (var cam in _vm.WorldCameras)
            {
                var p = cam.Pose.CameraPositionWorldMeters;
                half = Math.Max(half, Math.Max(Math.Abs(p.X - cx), Math.Abs(p.Y - cy)) + 0.25);
            }
            center = new Point3D(cx, cy, -0.001);
            nView = new Vector3D(0, 0, 1);
            u = new Vector3D(1, 0, 0);
            v = new Vector3D(0, 1, 0);
        }
        else if (plane is not null)
        {
            var nCam = NVector3.Normalize(plane.Normal);
            nView = new Vector3D(nCam.X, -nCam.Y, nCam.Z);
            var centerCam = nCam * (float)(-plane.D);
            center = new Point3D(centerCam.X, -centerCam.Y, centerCam.Z);
            var refAxis = Math.Abs(Vector3D.DotProduct(nView, new Vector3D(1, 0, 0))) < 0.9
                ? new Vector3D(1, 0, 0)
                : new Vector3D(0, 1, 0);
            u = Vector3D.CrossProduct(refAxis, nView); u.Normalize();
            v = Vector3D.CrossProduct(nView, u); v.Normalize();
            half = 0.45;
        }
        else
        {
            FloorPlaneVisual.Content = null;
            return;
        }

        var builder = new MeshBuilder(false, false);
        builder.AddQuad(center - u * half - v * half, center + u * half - v * half, center + u * half + v * half, center - u * half + v * half);
        var planeMat = Frozen(new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(60, 0x00, 0xC2, 0xD1))));

        var group = new Model3DGroup();
        group.Children.Add(new GeometryModel3D(builder.ToMesh(true), planeMat) { BackMaterial = planeMat });
        AddArrow(group, center, center + nView * 0.16, 0.004, Color.FromRgb(0x00, 0xC2, 0xD1));
        group.Freeze();
        FloorPlaneVisual.Content = group;
    }

    // ------------------------------------------------------------------ point clouds

    /// <summary>One batch of points to draw: world (or camera-view) positions, RGB colours and the triangle axes.</summary>
    private sealed record CloudBatch(Point3D[] Points, byte[] Rgb, Vector3D[] Axes);

    /// <summary>
    /// Renders all cloud layers in a single WPF draw call using a WriteableBitmap texture atlas (one pixel per point,
    /// mapped via UV triangles). Smooth on integrated Intel UHD Graphics without SharpDX driver quirks.
    /// With a dual-camera measurement shown, its labelled cloud (parts in role colours) replaces the live clouds.
    /// </summary>
    private void RenderPointClouds()
    {
        if (_vm is null || !_vm.ShowPointCloud)
        {
            PointCloudVisual.Content = null;
            return;
        }

        var batches = new List<CloudBatch>();
        var measured = WorldMode ? _vm.MeasurementCloud : null;
        if (measured is { Count: > 0 })
        {
            batches.Add(MeasurementBatch(measured));
        }
        else
        {
            foreach (var layer in _vm.GetCloudLayers()) batches.Add(LiveBatch(layer));
        }

        int n = batches.Sum(b => b.Points.Length);
        if (n == 0)
        {
            PointCloudVisual.Content = null;
            return;
        }

        int perPoint = batches.Max(b => b.Axes.Length / 2);
        int texW = (int)Math.Ceiling(Math.Sqrt(n));
        int texH = (n + texW - 1) / texW;
        int stride = texW * 4;
        var pixels = new byte[stride * texH];
        double half = Math.Max(0.00075, (_vm.PointSizeMm * 0.001) * 0.5);
        var positions = new Point3DCollection(n * 3 * perPoint);
        var uvs = new PointCollection(n * 3 * perPoint);
        var indices = new Int32Collection(n * 3 * perPoint);

        int k = 0;
        foreach (var batch in batches)
        {
            int tris = batch.Axes.Length / 2;
            for (int i = 0; i < batch.Points.Length; i++, k++)
            {
                int dst = k * 4;
                pixels[dst] = batch.Rgb[(i * 3) + 2];
                pixels[dst + 1] = batch.Rgb[(i * 3) + 1];
                pixels[dst + 2] = batch.Rgb[i * 3];
                pixels[dst + 3] = 255;
                var uv = new Point(((k % texW) + 0.5) / texW, ((k / texW) + 0.5) / texH);
                var c = batch.Points[i];
                for (int t = 0; t < tris; t++)
                {
                    var dx = batch.Axes[2 * t] * half;
                    var dy = batch.Axes[(2 * t) + 1] * half;
                    int baseIdx = positions.Count;
                    positions.Add(c - dx - dy);
                    positions.Add(c + dx - dy);
                    positions.Add(c + dy);
                    uvs.Add(uv);
                    uvs.Add(uv);
                    uvs.Add(uv);
                    indices.Add(baseIdx);
                    indices.Add(baseIdx + 1);
                    indices.Add(baseIdx + 2);
                }
            }
        }

        var atlas = new WriteableBitmap(texW, texH, 96, 96, PixelFormats.Bgra32, null);
        atlas.WritePixels(new Int32Rect(0, 0, texW, texH), pixels, stride, 0);
        atlas.Freeze();

        var brush = new ImageBrush(atlas)
        {
            Stretch = Stretch.Fill,
            ViewportUnits = BrushMappingMode.Absolute,
            Viewbox = new Rect(0, 0, 1, 1)
        };
        RenderOptions.SetBitmapScalingMode(brush, BitmapScalingMode.NearestNeighbor);
        brush.Freeze();

        positions.Freeze();
        uvs.Freeze();
        indices.Freeze();
        var mesh = new MeshGeometry3D { Positions = positions, TextureCoordinates = uvs, TriangleIndices = indices };
        mesh.Freeze();

        // Emissive material ensures exact unshaded RGB colors regardless of light angle.
        var material = new EmissiveMaterial(brush);
        material.Freeze();
        var model = new GeometryModel3D(mesh, material) { BackMaterial = material };
        model.Freeze();
        PointCloudVisual.Content = model;
    }

    /// <summary>Live cloud of one camera, coloured by the selected mode.</summary>
    private CloudBatch LiveBatch(CloudLayer layer)
    {
        var cloud = layer.Cloud;
        int n = cloud.PointCount;
        var pts = new Point3D[n];
        var world = new NVector3[n];
        for (int i = 0; i < n; i++)
        {
            var pt = cloud.Points[i];
            if (layer.CameraToWorld is { } m)
            {
                world[i] = NVector3.Transform(pt, m);
                pts[i] = ToPoint(world[i]);
            }
            else
            {
                pts[i] = new Point3D(pt.X, -pt.Y, pt.Z); // camera frame, Y flipped so scenes appear right-side-up
            }
        }

        // Each point is a tiny triangle facing its own camera (in world mode: the camera's X / -Y axes).
        Vector3D ax, ay;
        if (layer.CameraToWorld is { } cw)
        {
            ax = new Vector3D(cw.M11, cw.M12, cw.M13);
            ay = new Vector3D(-cw.M21, -cw.M22, -cw.M23);
        }
        else
        {
            ax = new Vector3D(1, 0, 0);
            ay = new Vector3D(0, 1, 0);
        }

        var mode = _vm!.ColorMode;
        byte[] rgb;
        if (layer.CameraToWorld is null || mode is PointCloudColorMode.RgbColor or PointCloudColorMode.DepthColormap)
        {
            rgb = PointCloudColorizer.ComputeDisplayColors(cloud, mode is PointCloudColorMode.Role or PointCloudColorMode.PerCamera ? PointCloudColorMode.RgbColor : mode);
        }
        else
        {
            rgb = new byte[n * 3];
            var camColor = _vm.WorldCameras.FirstOrDefault(c => string.Equals(c.SerialNumber, layer.SerialNumber, StringComparison.OrdinalIgnoreCase))?.Color ?? Colors.White;
            var region = _vm.Region;
            var boardTest = BoardFootprintTest();
            for (int i = 0; i < n; i++)
            {
                Color c;
                var w = world[i];
                if (mode == PointCloudColorMode.PerCamera)
                {
                    // Camera colour, darker near the floor so the object still stands out.
                    double shade = w.Z < 0.015f ? 0.45 : 1.0;
                    c = Color.FromRgb((byte)(camColor.R * shade), (byte)(camColor.G * shade), (byte)(camColor.B * shade));
                }
                else if (mode == PointCloudColorMode.ElevationZ)
                {
                    var (r, g, b) = PointCloudColorizer.DepthToRgb(w.Z, 0f, 0.6f);
                    c = Color.FromRgb(r, g, b);
                }
                else
                {
                    c = w.Z < 0.015f ? RoleColors.For(PointRole.Floor)
                        : boardTest(w) ? RoleColors.For(PointRole.Board)
                        : region.Enabled && !region.Contains(w) ? RoleColors.For(PointRole.OutsideRegion)
                        : RoleColors.Candidate;
                }
                rgb[i * 3] = c.R;
                rgb[(i * 3) + 1] = c.G;
                rgb[(i * 3) + 2] = c.B;
            }
        }

        return new CloudBatch(pts, rgb, [ax, ay]);
    }

    /// <summary>The last dual-camera measurement's labelled cloud: each point in its role colour (or by height / plain).</summary>
    private CloudBatch MeasurementBatch(LabeledPointCloud cloud)
    {
        int n = cloud.Count;
        var pts = new Point3D[n];
        var rgb = new byte[n * 3];
        var mode = _vm!.ColorMode;
        for (int i = 0; i < n; i++)
        {
            var w = cloud.Points[i];
            pts[i] = ToPoint(w);
            Color c;
            if (mode == PointCloudColorMode.ElevationZ && (byte)cloud.Roles[i] < 10)
            {
                var (r, g, b) = PointCloudColorizer.DepthToRgb(w.Z, 0f, 0.6f);
                c = Color.FromRgb(r, g, b);
            }
            else
            {
                c = RoleColors.For(cloud.Roles[i]);
            }
            rgb[i * 3] = c.R;
            rgb[(i * 3) + 1] = c.G;
            rgb[(i * 3) + 2] = c.B;
        }
        // Two triangles per point: one flat (seen from above), one upright facing the viewer's side.
        var look = Viewport3D.Camera is ProjectionCamera pc ? pc.LookDirection : new Vector3D(0, 1, -1);
        var side = Vector3D.CrossProduct(look, new Vector3D(0, 0, 1));
        if (side.Length < 1e-6) side = new Vector3D(1, 0, 0);
        side.Normalize();
        return new CloudBatch(pts, rgb, [new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), side, new Vector3D(0, 0, 1)]);
    }

    /// <summary>Test "is this world point on the ArUco board" (for the Role colours).</summary>
    private Func<NVector3, bool> BoardFootprintTest()
    {
        if (_vm?.ActiveWorldPose is not { } pose) return _ => false;
        var toBoard = ArucoPoseMath.ToRowVectorMatrix(ArucoPoseMath.InvertRigid(ArucoPoseMath.BoardPlacementMatrix(pose.BoardPlacement)));
        float bw = (float)pose.Board.BoardWidthMeters, bh = (float)pose.Board.BoardHeightMeters;
        const float m = 0.02f;
        return w =>
        {
            if (w.Z > 0.035f) return false;
            var b = NVector3.Transform(w, toBoard);
            return b.X >= -m && b.X <= bw + m && b.Y >= -bh - m && b.Y <= m;
        };
    }

    // ------------------------------------------------------------------ crop box (measurement selection)

    private enum RegionHandle { XMinus, XPlus, YMinus, YPlus, ZTop, ZBottom, Move, Rotate }

    private sealed class RegionDrag
    {
        public required RegionHandle Handle { get; init; }
        public required MeasurementRegion Start { get; init; }
        public required Point3D StartHit { get; init; }
        public double StartAngle { get; init; }
    }

    private readonly Dictionary<GeometryModel3D, RegionHandle> _handles = [];
    private RegionDrag? _drag;
    private MeasurementRegion? _dragRegion;

    private static readonly Color RegionColor = Color.FromRgb(0xF5, 0x9E, 0x0B);

    private void RenderRegion()
    {
        _handles.Clear();
        if (_vm is null || !WorldMode || !_vm.RegionEnabled)
        {
            RegionVisual.Content = null;
            return;
        }

        var r = _dragRegion ?? _vm.Region;
        var c = r.Corners().Select(ToPoint).ToArray();
        var group = new Model3DGroup();

        var fill = new MeshBuilder(false, false);
        fill.AddQuad(c[4], c[5], c[6], c[7]);                 // top
        for (int i = 0; i < 4; i++) fill.AddQuad(c[i], c[(i + 1) % 4], c[((i + 1) % 4) + 4], c[i + 4]);
        var fillMat = Frozen(new DiffuseMaterial(new SolidColorBrush(Color.FromArgb(28, RegionColor.R, RegionColor.G, RegionColor.B))));
        group.Children.Add(new GeometryModel3D(fill.ToMesh(true), fillMat) { BackMaterial = fillMat });

        var edges = new MeshBuilder(false, false);
        for (int i = 0; i < 4; i++)
        {
            edges.AddCylinder(c[i], c[(i + 1) % 4], 0.0022, 6);
            edges.AddCylinder(c[i + 4], c[((i + 1) % 4) + 4], 0.0022, 6);
            edges.AddCylinder(c[i], c[i + 4], 0.0022, 6);
        }
        group.Children.Add(new GeometryModel3D(edges.ToMesh(true), Frozen(new EmissiveMaterial(new SolidColorBrush(RegionColor)))));

        var ax = r.AxisX;
        var ay = r.AxisY;
        double zMid = 0.5 * (r.ZMin + r.ZMax);
        var center = new Point3D(r.CenterX, r.CenterY, zMid);
        Vector3D A = new(ax.X, ax.Y, 0), B = new(ay.X, ay.Y, 0);
        void Handle(RegionHandle h, Point3D p, Color col, double radius)
        {
            var mb = new MeshBuilder(false, false);
            if (h == RegionHandle.Move) mb.AddBox(p, radius * 2.2, radius * 2.2, radius * 2.2);
            else mb.AddSphere(p, radius, 14, 10);
            var model = new GeometryModel3D(mb.ToMesh(true), Frozen(new EmissiveMaterial(new SolidColorBrush(col))));
            group.Children.Add(model);
            _handles[model] = h;
        }

        var sideCol = RegionColor;
        Handle(RegionHandle.XPlus, center + (A * (r.LengthX / 2)), sideCol, 0.016);
        Handle(RegionHandle.XMinus, center - (A * (r.LengthX / 2)), sideCol, 0.016);
        Handle(RegionHandle.YPlus, center + (B * (r.WidthY / 2)), sideCol, 0.016);
        Handle(RegionHandle.YMinus, center - (B * (r.WidthY / 2)), sideCol, 0.016);
        Handle(RegionHandle.ZTop, new Point3D(r.CenterX, r.CenterY, r.ZMax), Color.FromRgb(0x38, 0xBD, 0xF8), 0.016);
        Handle(RegionHandle.ZBottom, new Point3D(r.CenterX, r.CenterY, r.ZMin + 0.012), Color.FromRgb(0x38, 0xBD, 0xF8), 0.013);
        Handle(RegionHandle.Move, center, Color.FromRgb(0xF1, 0xF5, 0xF9), 0.014);
        var rot = new Point3D(r.CenterX, r.CenterY, r.ZMin + 0.012) + (A * ((r.LengthX / 2) + 0.07));
        Handle(RegionHandle.Rotate, rot, Color.FromRgb(0xC0, 0x84, 0xFC), 0.017);
        var arm = new MeshBuilder(false, false);
        arm.AddCylinder(new Point3D(r.CenterX, r.CenterY, r.ZMin + 0.012) + (A * (r.LengthX / 2)), rot, 0.0018, 6);
        group.Children.Add(new GeometryModel3D(arm.ToMesh(true), Frozen(new EmissiveMaterial(new SolidColorBrush(Color.FromRgb(0xC0, 0x84, 0xFC))))));

        group.Freeze();
        RegionVisual.Content = group;
    }

    private void OnViewportMouseDown(object sender, MouseButtonEventArgs e)
    {
        if (_vm is null || !WorldMode || !_vm.RegionEnabled || _handles.Count == 0) return;
        var pos = e.GetPosition(Viewport3D.Viewport);
        RegionHandle? hit = null;
        Point3D hitPoint = default;
        double best = double.MaxValue;
        VisualTreeHelper.HitTest(
            Viewport3D.Viewport,
            d => d == PointCloudVisual || d == GridVisual || d == WorldReferenceVisual || d == BoundingBoxVisual || d == FloorPlaneVisual
                ? HitTestFilterBehavior.ContinueSkipSelfAndChildren
                : HitTestFilterBehavior.Continue,
            result =>
            {
                if (result is RayMeshGeometry3DHitTestResult rm && rm.ModelHit is GeometryModel3D gm && _handles.TryGetValue(gm, out var h)
                    && rm.DistanceToRayOrigin < best)
                {
                    best = rm.DistanceToRayOrigin;
                    hit = h;
                    hitPoint = rm.PointHit;
                }
                return HitTestResultBehavior.Continue;
            },
            new PointHitTestParameters(pos));
        if (hit is null) return;

        var start = _vm.Region;
        double angle = Math.Atan2(hitPoint.Y - start.CenterY, hitPoint.X - start.CenterX);
        _drag = new RegionDrag { Handle = hit.Value, Start = start, StartHit = hitPoint, StartAngle = angle };
        Viewport3D.CaptureMouse();
        e.Handled = true;
    }

    private void OnViewportMouseMove(object sender, MouseEventArgs e)
    {
        if (_drag is null || _vm is null) return;
        var ray = Viewport3DHelper.GetRay(Viewport3D.Viewport, e.GetPosition(Viewport3D.Viewport));
        if (ray is null) return;
        var s = _drag.Start;
        var ax = s.AxisX;
        var ay = s.AxisY;
        MeasurementRegion? next = null;

        Point3D? Horizontal(double z) =>
            ray.PlaneIntersection(new Point3D(0, 0, z), new Vector3D(0, 0, 1), out var p) ? p : null;

        switch (_drag.Handle)
        {
            case RegionHandle.XPlus or RegionHandle.XMinus or RegionHandle.YPlus or RegionHandle.YMinus:
            {
                if (Horizontal(_drag.StartHit.Z) is not { } p) return;
                bool alongX = _drag.Handle is RegionHandle.XPlus or RegionHandle.XMinus;
                var axis = alongX ? ax : ay;
                double half = (alongX ? s.LengthX : s.WidthY) / 2;
                double t = ((p.X - s.CenterX) * axis.X) + ((p.Y - s.CenterY) * axis.Y);
                bool plus = _drag.Handle is RegionHandle.XPlus or RegionHandle.YPlus;
                double fixedSide = plus ? -half : half;
                double moving = plus ? Math.Max(t, fixedSide + MeasurementRegion.MinSize) : Math.Min(t, fixedSide - MeasurementRegion.MinSize);
                double size = Math.Abs(moving - fixedSide);
                double shift = 0.5 * (moving + fixedSide);
                double cx = s.CenterX + (axis.X * shift), cy = s.CenterY + (axis.Y * shift);
                next = alongX ? s with { CenterX = cx, CenterY = cy, LengthX = size } : s with { CenterX = cx, CenterY = cy, WidthY = size };
                break;
            }
            case RegionHandle.ZTop or RegionHandle.ZBottom:
            {
                var look = Viewport3D.Camera is ProjectionCamera pc ? pc.LookDirection : new Vector3D(1, 0, 0);
                var normal = new Vector3D(look.X, look.Y, 0);
                if (normal.Length < 1e-6) return;
                normal.Normalize();
                if (!ray.PlaneIntersection(_drag.StartHit, normal, out var p)) return;
                next = _drag.Handle == RegionHandle.ZTop
                    ? s with { ZMax = Math.Max(p.Z, s.ZMin + MeasurementRegion.MinSize) }
                    : s with { ZMin = Math.Clamp(p.Z - 0.012, 0, s.ZMax - MeasurementRegion.MinSize) };
                break;
            }
            case RegionHandle.Move:
            {
                if (Horizontal(_drag.StartHit.Z) is not { } p) return;
                next = s with { CenterX = s.CenterX + (p.X - _drag.StartHit.X), CenterY = s.CenterY + (p.Y - _drag.StartHit.Y) };
                break;
            }
            case RegionHandle.Rotate:
            {
                if (Horizontal(_drag.StartHit.Z) is not { } p) return;
                double angle = Math.Atan2(p.Y - s.CenterY, p.X - s.CenterX);
                double yaw = s.YawDegrees + ((angle - _drag.StartAngle) * 180.0 / Math.PI);
                if ((Keyboard.Modifiers & ModifierKeys.Shift) != 0) yaw = Math.Round(yaw / 5.0) * 5.0;
                next = s with { YawDegrees = yaw };
                break;
            }
        }

        if (next is null) return;
        _dragRegion = next.Normalized();
        _vm.SetRegion(_dragRegion, persist: false);
        RenderRegion();
        e.Handled = true;
    }

    private void OnViewportMouseUp(object sender, MouseButtonEventArgs e)
    {
        if (_drag is null || _vm is null) return;
        var final = _dragRegion;
        _drag = null;
        _dragRegion = null;
        Viewport3D.ReleaseMouseCapture();
        if (final is not null) _vm.SetRegion(final, persist: true);
        RenderRegion();
        RenderPointClouds();
        e.Handled = true;
    }

    // ------------------------------------------------------------------ helpers

    private void BuildAxesVisual()
    {
        var group = new Model3DGroup();
        const double len = 0.18;
        const double radius = 0.0035;

        // Camera mode: camera-frame axes (+Y up, +Z depth). World mode: world axes at the board origin (+Z up).
        AddArrow(group, new Point3D(0, 0, 0), new Point3D(len, 0, 0), radius, Color.FromRgb(0xEF, 0x44, 0x44));
        AddArrow(group, new Point3D(0, 0, 0), new Point3D(0, len, 0), radius, Color.FromRgb(0x22, 0xC5, 0x5E));
        AddArrow(group, new Point3D(0, 0, 0), new Point3D(0, 0, len), radius, Color.FromRgb(0x2B, 0x95, 0xFF));

        group.Freeze();
        AxesVisual.Content = group;
    }

    private static void AddArrow(Model3DGroup group, Point3D from, Point3D to, double radius, Color color)
    {
        if ((to - from).Length < 1e-5) return;
        var builder = new MeshBuilder(false, false);
        builder.AddArrow(from, to, radius * 2.0, 2.5, 10);
        group.Children.Add(new GeometryModel3D(builder.ToMesh(true), Frozen(new DiffuseMaterial(new SolidColorBrush(color)))));
    }

    private static Point3D ToPoint(NVector3 v) => new(v.X, v.Y, v.Z);
    private static Vector3D ToVector(NVector3 v) => new(v.X, v.Y, v.Z);

    private static T Frozen<T>(T freezable) where T : Freezable
    {
        freezable.Freeze();
        return freezable;
    }
}
