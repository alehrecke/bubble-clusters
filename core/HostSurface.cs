using System;
using System.Collections.Generic;

// A wet solid the bubbles can rest on (Phase 5): a table, a plane, a ball, later an arm mesh.
//
// The solid is region FoamMesh.Solid (-1). Where a bubble sits on it, the bubble is closed by a
// "footprint": film triangles labelled (Solid | k) lying on the surface. Footprints carry no tension
// (a wet solid under a soap film has the same energy wet or dry), and their vertices slide on the
// surface. The film meets the surface at 90 degrees, which isn't imposed: it's what tension balance
// gives when the contact line can only move along the surface. Dry solid (Solid | outside) isn't
// meshed at all. For volumes the solid is just "outside", so footprints close each bubble.
public abstract class HostSurface
{
    // Signed distance: > 0 on the air side, < 0 inside the solid.
    public abstract double Height(Vec3 x);
    // Closest point on the surface.
    public abstract Vec3 Project(Vec3 x);
    // Unit normal at (or near) x, pointing into the air.
    public abstract Vec3 Normal(Vec3 x);

    // Mesher phase for the solid: steep, so it wins right at the surface and nowhere above it.
    public const double Steepness = 1000;
    public double Phase(Vec3 x) { return -Steepness * Height(x); }
}

public class PlaneHost : HostSurface
{
    public readonly Vec3 Origin, N;
    public PlaneHost(Vec3 origin, Vec3 normal) { Origin = origin; N = normal.Normalized(); }
    public override double Height(Vec3 x) { return Vec3.Dot(x - Origin, N); }
    public override Vec3 Project(Vec3 x) { return x - N * Height(x); }
    public override Vec3 Normal(Vec3 x) { return N; }
}

// Bubbles sitting on the outside of a ball (a simple curved host for testing).
public class SphereHost : HostSurface
{
    public readonly Vec3 C; public readonly double R;
    public SphereHost(Vec3 c, double r) { C = c; R = r; }
    public override double Height(Vec3 x) { return (x - C).Length - R; }
    public override Vec3 Project(Vec3 x) { var d = x - C; double l = d.Length; return l > 1e-12 ? C + d * (R / l) : C + new Vec3(R, 0, 0); }
    public override Vec3 Normal(Vec3 x) { var d = x - C; double l = d.Length; return l > 1e-12 ? d / l : new Vec3(1, 0, 0); }
}

// A finger (2026-10-24, ring jewellery): bubbles resting on the outside of an infinite cylinder, axis through Origin
// along Axis, radius R. The bore of the ring stays exactly round.
public class CylinderHost : HostSurface
{
    public readonly Vec3 Origin, Axis; public readonly double R;
    public CylinderHost(Vec3 origin, Vec3 axis, double r) { Origin = origin; Axis = axis.Normalized(); R = r; }
    Vec3 Perp(Vec3 x) { var d = x - Origin; return d - Axis * Vec3.Dot(d, Axis); }
    public override double Height(Vec3 x) { return Perp(x).Length - R; }
    public override Vec3 Project(Vec3 x)
    {
        var p = Perp(x); double l = p.Length;
        var dir = l > 1e-12 ? p / l : AnyPerp();
        return x - p + dir * R;
    }
    public override Vec3 Normal(Vec3 x) { var p = Perp(x); double l = p.Length; return l > 1e-12 ? p / l : AnyPerp(); }
    Vec3 AnyPerp() { var t = Math.Abs(Axis.X) < 0.9 ? new Vec3(1, 0, 0) : new Vec3(0, 1, 0); return Vec3.Cross(Axis, t).Normalized(); }
}

// An open-top glass box (2026-12-06, foam beds cropped to the plot window): floor z = Z0 plus four walls round
// [Cx +- Hx] x [Cy +- Hy]. Height = the smallest distance to the five planes (exact inside, which is where the
// foam lives); points project onto the nearest face, kept inside the box, so contact lines along the floor-wall
// edges stay on both faces.
public class BoxHost : HostSurface
{
    public readonly double Cx, Cy, Hx, Hy, Z0;
    public BoxHost(double cx, double cy, double hx, double hy, double z0 = 0) { Cx = cx; Cy = cy; Hx = hx; Hy = hy; Z0 = z0; }
    // 0 = floor, 1 = wall -x, 2 = wall +x, 3 = wall -y, 4 = wall +y
    int Face(Vec3 x, out double h)
    {
        double dx = x.X - Cx, dy = x.Y - Cy;
        int f = 0; h = x.Z - Z0;
        if (Hx + dx < h) { h = Hx + dx; f = 1; }
        if (Hx - dx < h) { h = Hx - dx; f = 2; }
        if (Hy + dy < h) { h = Hy + dy; f = 3; }
        if (Hy - dy < h) { h = Hy - dy; f = 4; }
        return f;
    }
    public override double Height(Vec3 x) { double h; Face(x, out h); return h; }
    public override Vec3 Project(Vec3 x)
    {
        double h; int f = Face(x, out h);
        double px = Math.Max(Cx - Hx, Math.Min(Cx + Hx, x.X)), py = Math.Max(Cy - Hy, Math.Min(Cy + Hy, x.Y)), pz = Math.Max(Z0, x.Z);
        switch (f)
        {
            case 0: return new Vec3(px, py, Z0);
            case 1: return new Vec3(Cx - Hx, py, pz);
            case 2: return new Vec3(Cx + Hx, py, pz);
            case 3: return new Vec3(px, Cy - Hy, pz);
            default: return new Vec3(px, Cy + Hy, pz);
        }
    }
    public override Vec3 Normal(Vec3 x)
    {
        double h; int f = Face(x, out h);
        switch (f)
        {
            case 0: return new Vec3(0, 0, 1);
            case 1: return new Vec3(1, 0, 0);
            case 2: return new Vec3(-1, 0, 0);
            case 3: return new Vec3(0, 1, 0);
            default: return new Vec3(0, -1, 0);
        }
    }
}
