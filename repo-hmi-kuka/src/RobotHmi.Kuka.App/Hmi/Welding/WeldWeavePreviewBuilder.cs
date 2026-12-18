using System.Globalization;
using System.Windows;

namespace RobotController.UI.Hmi.Welding;

public sealed record WeldWeavePreviewModel(
    IReadOnlyList<Point> WavePoints,
    IReadOnlyList<Point> DwellDots,
    Point StartDot,
    Point EndDot,
    double CenterY,
    double StartX,
    double EndX,
    string Caption,
    string ValiditySummary);

public static class WeldWeavePreviewBuilder
{
    public static WeldWeavePreviewModel Build(WeaveSlotRecord w, double width = 164.0, double height = 56.0)
    {
        var safeW = double.IsFinite(width) && width >= 40.0 ? width : 164.0;
        var safeH = double.IsFinite(height) && height >= 24.0 ? height : 56.0;
        var padX = Math.Clamp(safeW * 0.075, 6.0, Math.Max(6.0, safeW * 0.2));
        var startX = Math.Round(padX, 1);
        var endX = Math.Round(safeW - padX, 1);
        var centerY = Math.Round(safeH * 0.5, 1);
        var startDot = new Point(startX, centerY);
        var endDot = new Point(endX, centerY);

        var isValid = WeldRecipeValidation.TryValidateWeave(w, out var err);
        var hasValidShape = (int)w.Type is 0 or 1 or 2 &&
                            double.IsFinite(w.FreqHz) && w.FreqHz > 0.0 && w.FreqHz <= 20.0 &&
                            double.IsFinite(w.AmplitudeMm) && w.AmplitudeMm > 0.0 && w.AmplitudeMm <= 50.0;
        if (!isValid && !hasValidShape)
        {
            return new WeldWeavePreviewModel(
                WavePoints: [startDot, endDot],
                DwellDots: [],
                StartDot: startDot,
                EndDot: endDot,
                CenterY: centerY,
                StartX: startX,
                EndX: endX,
                Caption: "Invalid weave parameters · preview suspended",
                ValiditySummary: err ?? "Invalid weave configuration.");
        }

        var sign = w.InitDirection == 1 ? -1.0 : 1.0;
        var cycles = Math.Clamp((int)Math.Round(w.FreqHz, MidpointRounding.AwayFromZero), 2, 4);
        var maxAmpPx = Math.Max(6.0, (safeH * 0.5) - 6.0);
        var ampPx = Math.Clamp(((w.AmplitudeMm / 50.0) * (maxAmpPx - 8.0)) + 8.0, 6.0, maxAmpPx);
        var adaptiveDt = w.FreqHz > 3.125 ? "4 ms" : "20 ms";

        var model = w.Type switch
        {
            PendelWeaveType.Sine => BuildSine(w, startDot, endDot, centerY, startX, endX, sign, cycles, ampPx, adaptiveDt),
            PendelWeaveType.Zigzag => BuildZigzag(w, startDot, endDot, centerY, startX, endX, sign, cycles, ampPx),
            PendelWeaveType.Circle => BuildCircle(w, startDot, endDot, centerY, startX, endX, sign, cycles, ampPx, maxAmpPx),
            _ => new WeldWeavePreviewModel(
                [startDot, endDot], [], startDot, endDot, centerY, startX, endX,
                "Unsupported weave type", "Pendel weave type must be 0, 1 or 2.")
        };
        return isValid ? model : model with { ValiditySummary = err ?? "Invalid weave configuration." };
    }

    private static WeldWeavePreviewModel BuildSine(
        WeaveSlotRecord w, Point startDot, Point endDot, double centerY, double startX, double endX,
        double sign, int cycles, double ampPx, string adaptiveDt)
    {
        const int steps = 72;
        var pts = new List<Point>(steps + 1);
        for (var i = 0; i <= steps; i++)
        {
            if (i == 0)
            {
                pts.Add(startDot);
                continue;
            }
            if (i == steps)
            {
                pts.Add(endDot);
                continue;
            }
            var u = (double)i / steps;
            var x = Math.Round(startX + ((endX - startX) * u), 2);
            var y = Math.Round(centerY - (sign * ampPx * Math.Sin(2.0 * Math.PI * cycles * u)), 2);
            pts.Add(new Point(x, y));
        }

        var caption = $"Type 0 Sine · K={cycles} cycles · u=0,1 offset 0.0 mm";
        var summary = string.Create(
            CultureInfo.InvariantCulture,
            $"Valid · LIN/CIRC · N ≥ Q, K ≥ 1 · {w.FreqHz:0.##} Hz / {w.AmplitudeMm:0.##} mm · dt={adaptiveDt}");
        return new WeldWeavePreviewModel(pts, [], startDot, endDot, centerY, startX, endX, caption, summary);
    }

    private static WeldWeavePreviewModel BuildZigzag(
        WeaveSlotRecord w, Point startDot, Point endDot, double centerY, double startX, double endX,
        double sign, int cycles, double ampPx)
    {
        var pts = new List<Point> { startDot };
        var dwellDots = new List<Point>();
        var holdFrac = Math.Min(0.12, ((w.UpStandingTimeS + w.DownStandingTimeS) * 0.5) * 0.06);
        var span = (endX - startX) / cycles;
        var yUp = Math.Round(centerY - (sign * ampPx), 2);
        var yDn = Math.Round(centerY + (sign * ampPx), 2);

        for (var c = 0; c < cycles; c++)
        {
            var cx = startX + (c * span);
            var xUp1 = Math.Round(cx + (span * 0.22), 2);
            var xUp2 = Math.Round(cx + (span * (0.22 + (w.IsMove ? Math.Max(0.06, holdFrac) : 0.0))), 2);
            var xDn1 = Math.Round(cx + (span * 0.72), 2);
            var xDn2 = Math.Round(cx + (span * (0.72 + (w.IsMove ? Math.Max(0.06, holdFrac) : 0.0))), 2);

            pts.Add(new Point(xUp1, yUp));
            if (w.IsMove && xUp2 > xUp1) pts.Add(new Point(xUp2, yUp));
            if (!w.IsMove && w.UpStandingTimeS > 0.0) dwellDots.Add(new Point(xUp1, yUp));

            pts.Add(new Point(xDn1, yDn));
            if (w.IsMove && xDn2 > xDn1) pts.Add(new Point(xDn2, yDn));
            if (!w.IsMove && w.DownStandingTimeS > 0.0) dwellDots.Add(new Point(xDn1, yDn));
        }

        pts.Add(endDot);

        var caption = w.IsMove
            ? $"Type 1 Zigzag (Move) · K={cycles} · quadratic plateaus · 0.0 mm residual"
            : $"Type 1 Zigzag (Dwell) · 2K+1={(2 * cycles) + 1} segs · stationary edge holds";
        var summary = string.Create(
            CultureInfo.InvariantCulture,
            $"Valid · LIN/CIRC · N ≥ Q, K ≥ 1 · {(w.IsMove ? "moving plateau" : "stationary hold")} · dwell {w.UpStandingTimeS:0.##}/{w.DownStandingTimeS:0.##} s");
        return new WeldWeavePreviewModel(pts, dwellDots, startDot, endDot, centerY, startX, endX, caption, summary);
    }

    private static WeldWeavePreviewModel BuildCircle(
        WeaveSlotRecord w, Point startDot, Point endDot, double centerY, double startX, double endX,
        double sign, int cycles, double ampPx, double maxAmpPx)
    {
        // Nabot 1.0.3 orthogonalized z' perpendicular to t with M = 2*K + 1 odd half-turns:
        // base(u) = (startX + r) + ((endX - startX) - 2*r) * u
        // p(u) = (base(u) - r*cos(sign*M*pi*u), centerY - r*sin(sign*M*pi*u))
        // Guarantees exact 0.0 mm start (u=0 -> startX) and goal (u=1 -> endX) residual.
        const int steps = 96;
        var halfTurns = (2 * cycles) + 1;
        var rPx = Math.Min(Math.Min(maxAmpPx * 0.85, (endX - startX) * 0.18), ampPx * 0.78);
        var travelSpan = (endX - startX) - (2.0 * rPx);
        var pts = new List<Point>(steps + 1);

        for (var i = 0; i <= steps; i++)
        {
            if (i == 0)
            {
                pts.Add(startDot);
                continue;
            }
            if (i == steps)
            {
                pts.Add(endDot);
                continue;
            }
            var u = (double)i / steps;
            var baseX = (startX + rPx) + (travelSpan * u);
            var ang = sign * halfTurns * Math.PI * u;
            var x = Math.Round(baseX - (rPx * Math.Cos(ang)), 2);
            var y = Math.Round(centerY - (rPx * Math.Sin(ang)), 2);
            pts.Add(new Point(x, y));
        }

        var caption = $"Type 2 Circle (LIN only) · z'⊥t · M={halfTurns} half-turns · 0.0 mm residual";
        var summary = string.Create(
            CultureInfo.InvariantCulture,
            $"Valid · LIN only · N ≥ Q, K ≥ 1 · ortho z'⊥t · {w.FreqHz:0.##} Hz / {w.AmplitudeMm:0.##} mm");
        return new WeldWeavePreviewModel(pts, [], startDot, endDot, centerY, startX, endX, caption, summary);
    }
}
