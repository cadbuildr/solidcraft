//! Node handlers: each node's value from its resolved dependencies.

use std::collections::HashMap;
use std::f64::consts::{FRAC_1_SQRT_2, TAU};

use serde_json::Value;
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::{Body, BoolOp, PathSeg};

use crate::CompileResult;
use crate::dag::{Dag, Node};

/// A finished part.
pub struct Part {
    pub name: String,
    pub body: Body,
}

/// A rigid placement: position + unit quaternion (w, x, y, z).
#[derive(Clone, Copy, Debug)]
struct Place {
    p: Vec3,
    q: [f64; 4],
}

impl Place {
    const ID: Place = Place { p: Vec3 { x: 0.0, y: 0.0, z: 0.0 }, q: [1.0, 0.0, 0.0, 0.0] };

    fn rot(&self, v: Vec3) -> Vec3 {
        let [w, x, y, z] = self.q;
        let tx = 2.0 * (y * v.z - z * v.y);
        let ty = 2.0 * (z * v.x - x * v.z);
        let tz = 2.0 * (x * v.y - y * v.x);
        Vec3::new(v.x + w * tx + (y * tz - z * ty), v.y + w * ty + (z * tx - x * tz), v.z + w * tz + (x * ty - y * tx))
    }

    fn world(&self, v: Vec3) -> Vec3 {
        self.rot(v) + self.p
    }

    fn then_parent(&self, parent: &Place) -> Place {
        let [aw, ax, ay, az] = parent.q;
        let [bw, bx, by, bz] = self.q;
        Place {
            p: parent.world(self.p),
            q: [
                aw * bw - ax * bx - ay * by - az * bz,
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
            ],
        }
    }

    fn plane(&self) -> Plane {
        Plane { origin: self.p, x: self.rot(Vec3::new(1.0, 0.0, 0.0)), y: self.rot(Vec3::new(0.0, 1.0, 0.0)) }
    }

    fn normal(&self) -> Vec3 {
        self.rot(Vec3::new(0.0, 0.0, 1.0))
    }
}

#[derive(Clone)]
struct Helix {
    pitch: f64,
    height: f64,
    radius: f64,
    center: Vec3,
    dir: Vec3,
    left: bool,
}

/// A resolved node value.
#[derive(Clone)]
enum Val {
    Num(f64),
    Bool(bool),
    Str(String),
    P2(Vec2),
    P3(Vec3),
    /// An open chain of sketch segments, start to end.
    Segs(Vec<Seg2>),
    /// A closed sketch loop.
    Loop(Loop2),
    Place(Place),
    /// An axis: a line's two sketch points on a sketch placement.
    Axis(Place, Vec2, Vec2),
    Helix(Helix),
    /// A 3D polyline path (Spline3D).
    Path(Vec<Vec3>),
    Op(Body, bool),
    Part(Option<Part>),
    Parts(Vec<Part>),
    Meta,
}

impl Clone for Part {
    fn clone(&self) -> Part {
        Part { name: self.name.clone(), body: self.body.clone() }
    }
}

struct Ctx {
    store: HashMap<String, Val>,
    errors: Vec<String>,
    unsupported: Vec<String>,
}

type R<T> = Result<T, String>;

impl Ctx {
    fn get(&self, n: &Node, key: &str) -> Option<&Val> {
        self.store.get(n.dep(key)?)
    }
    fn num(&self, n: &Node, key: &str) -> R<f64> {
        match self.get(n, key) {
            Some(Val::Num(v)) => Ok(*v),
            Some(Val::Bool(b)) => Ok(f64::from(u8::from(*b))),
            _ => Err(format!("{}#{}: no number {key}", n.kind, n.id)),
        }
    }
    fn num_or(&self, n: &Node, key: &str, d: f64) -> f64 {
        self.num(n, key).unwrap_or(d)
    }
    fn flag(&self, n: &Node, key: &str) -> bool {
        matches!(self.get(n, key), Some(Val::Bool(true)))
    }
    fn p2(&self, n: &Node, key: &str) -> R<Vec2> {
        match self.get(n, key) {
            Some(Val::P2(p)) => Ok(*p),
            _ => Err(format!("{}#{}: no point {key}", n.kind, n.id)),
        }
    }
    fn p3(&self, n: &Node, key: &str) -> R<Vec3> {
        match self.get(n, key) {
            Some(Val::P3(p)) => Ok(*p),
            _ => Err(format!("{}#{}: no 3D point {key}", n.kind, n.id)),
        }
    }
    fn place(&self, n: &Node, key: &str) -> R<Place> {
        match self.get(n, key) {
            Some(Val::Place(p)) => Ok(*p),
            None => Ok(Place::ID),
            _ => Err(format!("{}#{}: {key} is not a placement", n.kind, n.id)),
        }
    }
    fn loops(&self, n: &Node, key: &str) -> R<Vec<Loop2>> {
        let mut out = vec![];
        for id in n.dep_list(key) {
            match self.store.get(id) {
                Some(Val::Loop(l)) => out.push(l.clone()),
                Some(Val::Segs(s)) => out.push(close(s.clone())?),
                Some(Val::Meta) => return Err(format!("{}#{}: shape {id} is unsupported", n.kind, n.id)),
                _ => return Err(format!("{}#{}: shape {id} is not a closed shape", n.kind, n.id)),
            }
        }
        if out.is_empty() {
            return Err(format!("{}#{}: no shape", n.kind, n.id));
        }
        Ok(out)
    }
}

// --- 2D helpers ------------------------------------------------------------------------------

fn v2(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn seg_start(s: &Seg2) -> Vec2 {
    match *s {
        Seg2::Line { a, .. } => a,
        Seg2::Arc { center, radius, start, .. } => center + v2(start.cos(), start.sin()) * radius,
        Seg2::Cubic { p0, .. } => p0,
        Seg2::Conic { a, .. } => a,
        Seg2::Bezier { p, .. } => p[0],
    }
}

fn seg_end(s: &Seg2) -> Vec2 {
    match *s {
        Seg2::Line { b, .. } => b,
        Seg2::Arc { center, radius, start, sweep } => center + v2((start + sweep).cos(), (start + sweep).sin()) * radius,
        Seg2::Cubic { p3, .. } => p3,
        Seg2::Conic { b, .. } => b,
        Seg2::Bezier { n, p } => p[n as usize],
    }
}

fn seg_rev(s: &Seg2) -> Seg2 {
    match *s {
        Seg2::Line { a, b } => Seg2::Line { a: b, b: a },
        Seg2::Arc { center, radius, start, sweep } => Seg2::Arc { center, radius, start: start + sweep, sweep: -sweep },
        Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic { p0: p3, p1: p2, p2: p1, p3: p0 },
        Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: b, apex, b: a, w },
        Seg2::Bezier { n, mut p } => {
            p[..=n as usize].reverse();
            Seg2::Bezier { n, p }
        }
    }
}

/// Points along a segment (for areas and containment).
fn seg_pts(s: &Seg2, k: usize) -> Vec<Vec2> {
    match *s {
        Seg2::Line { a, .. } => vec![a],
        Seg2::Arc { center, radius, start, sweep } => {
            (0..k).map(|i| center + v2((start + sweep * i as f64 / k as f64).cos(), (start + sweep * i as f64 / k as f64).sin()) * radius).collect()
        }
        Seg2::Conic { a, apex, b, w } => (0..k)
            .map(|i| {
                let t = i as f64 / k as f64;
                let (b0, b1, b2) = ((1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t) * w, t * t);
                (a * b0 + apex * b1 + b * b2) * (1.0 / (b0 + b1 + b2))
            })
            .collect(),
        _ => vec![seg_start(s)],
    }
}

fn loop_pts(l: &Loop2) -> Vec<Vec2> {
    l.segs.iter().flat_map(|s| seg_pts(s, 16)).collect()
}

fn signed_area(pts: &[Vec2]) -> f64 {
    let n = pts.len();
    (0..n).map(|i| pts[i].x * pts[(i + 1) % n].y - pts[(i + 1) % n].x * pts[i].y).sum::<f64>() / 2.0
}

fn contains(pts: &[Vec2], q: Vec2) -> bool {
    let mut inside = false;
    let n = pts.len();
    for i in 0..n {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) * (b.x - a.x) / (b.y - a.y) {
            inside = !inside;
        }
    }
    inside
}

fn oriented(l: Loop2, ccw: bool) -> Loop2 {
    if (signed_area(&loop_pts(&l)) > 0.0) == ccw {
        l
    } else {
        Loop2 { segs: l.segs.iter().rev().map(seg_rev).collect() }
    }
}

fn near(a: Vec2, b: Vec2) -> bool {
    (a - b).len() <= 1e-7 * (1.0 + a.len().max(b.len()))
}

/// Chain segments head to tail (flipping any drawn the other way) into a closed loop.
fn close(segs: Vec<Seg2>) -> R<Loop2> {
    let mut out: Vec<Seg2> = vec![];
    for s in segs {
        if let Some(prev) = out.last() {
            let e = seg_end(prev);
            if near(seg_start(&s), e) {
                out.push(s);
            } else if near(seg_end(&s), e) {
                out.push(seg_rev(&s));
            } else if out.len() == 1 && (near(seg_start(&s), seg_start(prev)) || near(seg_end(&s), seg_start(prev))) {
                // the first segment was drawn backwards
                let f = seg_rev(&out[0]);
                out[0] = f;
                let e = seg_end(&out[0]);
                out.push(if near(seg_start(&s), e) { s } else { seg_rev(&s) });
            } else {
                out.push(s); // a gap: the kernel will say so
            }
        } else {
            out.push(s);
        }
    }
    // drop zero-length lines
    out.retain(|s| !matches!(s, Seg2::Line { a, b } if near(*a, *b)));
    if out.is_empty() {
        return Err("empty loop".into());
    }
    Ok(Loop2 { segs: out })
}

/// Group loops into regions: an even containment depth is an outer boundary, odd a hole.
fn regions(loops: Vec<Loop2>) -> Vec<Region2> {
    let pts: Vec<Vec<Vec2>> = loops.iter().map(loop_pts).collect();
    let area: Vec<f64> = pts.iter().map(|p| signed_area(p).abs()).collect();
    let n = loops.len();
    let inside = |i: usize, j: usize| i != j && area[j] > area[i] && contains(&pts[j], pts[i][0]);
    let depth: Vec<usize> = (0..n).map(|i| (0..n).filter(|&j| inside(i, j)).count()).collect();
    let mut out = vec![];
    for o in 0..n {
        if depth[o] % 2 != 0 {
            continue;
        }
        let holes = (0..n).filter(|&h| depth[h] == depth[o] + 1 && inside(h, o)).map(|h| oriented(loops[h].clone(), false)).collect();
        out.push(Region2 { outer: oriented(loops[o].clone(), true), holes });
    }
    out
}

fn scaled(l: &Loop2, f: f64) -> Loop2 {
    let s = |p: Vec2| p * f;
    Loop2 {
        segs: l
            .segs
            .iter()
            .map(|seg| match *seg {
                Seg2::Line { a, b } => Seg2::Line { a: s(a), b: s(b) },
                Seg2::Arc { center, radius, start, sweep } => Seg2::Arc { center: s(center), radius: radius * f, start, sweep },
                Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic { p0: s(p0), p1: s(p1), p2: s(p2), p3: s(p3) },
                Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: s(a), apex: s(apex), b: s(b), w },
                Seg2::Bezier { n, mut p } => {
                    for q in &mut p {
                        *q = s(*q);
                    }
                    Seg2::Bezier { n, p }
                }
            })
            .collect(),
    }
}

fn shifted(pl: &Plane, d: f64) -> Plane {
    Plane { origin: pl.origin + pl.normal() * d, ..*pl }
}

fn arc3(p1: Vec2, p2: Vec2, p3: Vec2) -> Seg2 {
    let d = 2.0 * (p1.x * (p2.y - p3.y) + p2.x * (p3.y - p1.y) + p3.x * (p1.y - p2.y));
    if d.abs() < 1e-12 {
        return Seg2::Line { a: p1, b: p3 };
    }
    let (a2, b2, c2) = (p1.len() * p1.len(), p2.len() * p2.len(), p3.len() * p3.len());
    let c = v2(
        (a2 * (p2.y - p3.y) + b2 * (p3.y - p1.y) + c2 * (p1.y - p2.y)) / d,
        (a2 * (p3.x - p2.x) + b2 * (p1.x - p3.x) + c2 * (p2.x - p1.x)) / d,
    );
    let ang = |p: Vec2| (p.y - c.y).atan2(p.x - c.x);
    let a1 = ang(p1);
    let m = |x: f64| x.rem_euclid(TAU);
    let (d13, d12) = (m(ang(p3) - a1), m(ang(p2) - a1));
    let sweep = if d12 <= d13 { d13 } else { d13 - TAU };
    Seg2::Arc { center: c, radius: (p1 - c).len(), start: a1, sweep }
}

/// OCCT's default x direction for an axis (gp_Ax2 from a point and a normal).
fn occt_xdir(v: Vec3) -> Vec3 {
    let (a, b, c) = (v.x, v.y, v.z);
    let (aa, ba, ca) = (a.abs(), b.abs(), c.abs());
    let x = if ba <= aa && ba <= ca {
        if aa > ca { Vec3::new(-c, 0.0, a) } else { Vec3::new(c, 0.0, -a) }
    } else if aa <= ba && aa <= ca {
        if ba > ca { Vec3::new(0.0, -c, b) } else { Vec3::new(0.0, c, -b) }
    } else if aa > ba {
        Vec3::new(-b, a, 0.0)
    } else {
        Vec3::new(b, -a, 0.0)
    };
    x * (1.0 / x.len())
}

// --- handlers --------------------------------------------------------------------------------

const RESULT_NODES: &[&str] = &[
    "ArcFromTwoPointsAndRadius", "Box", "CenterArc", "Cone", "ConvexHull", "CounterBoreHole", "CounterSinkHole", "Cylinder",
    "EllipticalCenterArc", "FilletPolyline", "Helix2D", "JernArc", "Polyline", "RadiusArc", "RectangleFrom2Points",
    "RectangleFromCenterAndSides", "RectangleRounded", "RegularPolygon", "SagittaArc", "SlotCenterPoint",
    "SlotCenterToCenter", "SlotOverall", "SquareFromCenterAndSide", "TangentArc", "TappedHole", "Thread",
    "ThreePointArc", "Torus", "Trapezoid", "Triangle",
];

const META: &[&str] = &[
    "Material", "Anchor", "RigidJoint", "RevoluteJoint", "SliderJoint", "CylindricalJoint", "BallJoint", "PlanarJoint",
    "JointLimits", "Color", "BoundingBox", "FixedTranslationConstraint", "AssemblyInterface", "InterfaceGridSpec",
    "EdgeFinder", "EdgeRef", "EdgeReference",
];

fn handle(cx: &mut Ctx, n: &Node) -> R<Val> {
    let k = n.kind.as_str();
    Ok(match k {
        "FloatParameter" | "IntParameter" => Val::Num(n.params.get("value").and_then(Value::as_f64).unwrap_or(0.0)),
        "BoolParameter" => Val::Bool(n.params.get("value").and_then(Value::as_bool).unwrap_or(false)),
        "StringParameter" => Val::Str(n.params.get("value").and_then(Value::as_str).unwrap_or_default().to_string()),
        "Point" | "SketchOrigin" => Val::P2(v2(cx.num_or(n, "x", 0.0), cx.num_or(n, "y", 0.0))),
        "Point3D" => Val::P3(Vec3::new(cx.num_or(n, "x", 0.0), cx.num_or(n, "y", 0.0), cx.num_or(n, "z", 0.0))),
        "Line" => Val::Segs(vec![Seg2::Line { a: cx.p2(n, "p1")?, b: cx.p2(n, "p2")? }]),
        "Arc" => Val::Segs(vec![arc3(cx.p2(n, "p1")?, cx.p2(n, "p2")?, cx.p2(n, "p3")?)]),
        "Circle" => Val::Loop(Loop2::circle(cx.p2(n, "center")?, cx.num(n, "radius")?)),
        "Ellipse" => {
            let (c, a, b) = (cx.p2(n, "center")?, cx.num(n, "a")?, cx.num(n, "b")?);
            let q = |sx: f64, sy: f64, ax: bool| {
                let (p, q) = if ax { (c + v2(sx * a, 0.0), c + v2(0.0, sy * b)) } else { (c + v2(0.0, sy * b), c + v2(sx * a, 0.0)) };
                Seg2::Conic { a: p, apex: c + v2(sx * a, sy * b), b: q, w: FRAC_1_SQRT_2 }
            };
            Val::Loop(Loop2 { segs: vec![q(1.0, 1.0, true), q(-1.0, 1.0, false), q(-1.0, -1.0, true), q(1.0, -1.0, false)] })
        }
        "Polygon" | "Rectangle" | "Square" | "Hexagon" | "CustomClosedShape" | "CustomOpenShape" => {
            let key = ["primitives", "lines", "elements"].into_iter().find(|k| n.deps.get(*k).is_some()).unwrap_or("lines");
            let mut segs = vec![];
            for id in n.dep_list(key) {
                match cx.store.get(id) {
                    Some(Val::Segs(s)) => segs.extend(s.iter().copied()),
                    _ => return Err(format!("{k}#{}: {id} is not a segment", n.id)),
                }
            }
            Val::Loop(close(segs)?)
        }
        "Frame" => {
            let arr = |key: &str, d: &[f64]| -> Vec<f64> {
                n.params.get(key).and_then(Value::as_array).map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_else(|| d.to_vec())
            };
            let (p, q) = (arr("position", &[0.0; 3]), arr("quaternion", &[1.0, 0.0, 0.0, 0.0]));
            let qn = q.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-12);
            let local = Place { p: Vec3::new(p[0], p[1], p[2]), q: [q[0] / qn, q[1] / qn, q[2] / qn, q[3] / qn] };
            match cx.get(n, "top_frame") {
                Some(Val::Place(parent)) => Val::Place(local.then_parent(parent)),
                _ => Val::Place(local),
            }
        }
        "Plane" => Val::Place(cx.place(n, "frame")?),
        "Sketch" => Val::Place(cx.place(n, "plane")?),
        "Axis" => {
            let pl = cx.place(n, "sketch")?;
            match cx.get(n, "line") {
                Some(Val::Segs(s)) if !s.is_empty() => Val::Axis(pl, seg_start(&s[0]), seg_end(s.last().unwrap())),
                _ => return Err(format!("Axis#{}: no line", n.id)),
            }
        }
        "Helix3D" => Val::Helix(Helix {
            pitch: cx.num(n, "pitch")?,
            height: cx.num(n, "height")?,
            radius: cx.num(n, "radius")?,
            center: cx.p3(n, "center")?,
            dir: cx.p3(n, "dir")?,
            left: cx.flag(n, "lefthand"),
        }),
        "Spline3D" => {
            let pts: Vec<Vec3> = n.dep_list("points").iter().filter_map(|id| match cx.store.get(*id) { Some(Val::P3(p)) => Some(*p), _ => None }).collect();
            Val::Path(pts)
        }
        "Extrusion" => extrusion(cx, n, false)?,
        "Hole" => extrusion(cx, n, true)?,
        "Lathe" => lathe(cx, n)?,
        "Sweep" => sweep(cx, n)?,
        "Loft" | "SurfaceLoft" | "MultiSectionSweep" => loft(cx, n)?,
        "Sphere" => {
            let pl = cx.place(n, "sketch")?;
            let c = cx.p2(n, "center").unwrap_or(v2(0.0, 0.0));
            let b = solidcraft_kernel::sphere(pl.plane().to_world(c), cx.num(n, "radius")?).map_err(|e| e.to_string())?;
            Val::Op(b, cx.flag(n, "cut"))
        }
        "PartRoot" | "Part" => part(cx, n),
        "AssemblyRoot" | "Assembly" => {
            let mut parts = vec![];
            for id in n.dep_list("components") {
                match cx.store.get(id) {
                    Some(Val::Part(Some(p))) => parts.push(p.clone()),
                    Some(Val::Parts(ps)) => parts.extend(ps.iter().cloned()),
                    _ => {}
                }
            }
            Val::Parts(parts)
        }
        _ if RESULT_NODES.contains(&k) => cx.get(n, "result").cloned().unwrap_or(Val::Meta),
        _ if META.contains(&k) || k.ends_with("Rule") => Val::Meta,
        _ => {
            if !cx.unsupported.iter().any(|u| u == k) {
                cx.unsupported.push(k.to_string());
            }
            Val::Meta
        }
    })
}

fn extrusion(cx: &mut Ctx, n: &Node, hole: bool) -> R<Val> {
    let pl = cx.place(n, "sketch")?.plane();
    let (start, end) = (cx.num_or(n, "start", 0.0), cx.num(n, "end")?);
    let cut = hole || cx.flag(n, "cut");
    let taper = cx.num_or(n, "taper", 0.0);
    let regs = regions(cx.loops(n, "shape")?);
    if (end - start).abs() < 1e-12 {
        return Err(format!("Extrusion#{}: zero length", n.id));
    }
    let body = if taper.abs() > 1e-12 {
        // the profile scales about the sketch origin from 1 at `start` to 1 - taper at `end`
        let f = 1.0 - taper;
        let mut bodies = vec![];
        for r in &regs {
            let b = if f.abs() < 1e-9 {
                solidcraft_kernel::loft_to_point(&shifted(&pl, start), &r.outer, pl.origin + pl.normal() * end)
            } else {
                solidcraft_kernel::loft(&[(shifted(&pl, start), r.outer.clone()), (shifted(&pl, end), scaled(&r.outer, f))])
            };
            bodies.push(b.map_err(|e| format!("Extrusion#{} taper: {e}", n.id))?);
        }
        union(bodies)?
    } else {
        let v = solidcraft_kernel::extrude(&pl, &regs, start.min(end), start.max(end)).map_err(|e| format!("Extrusion#{}: {e}", n.id))?;
        union(v)?
    };
    Ok(Val::Op(body, cut))
}

fn union(mut v: Vec<Body>) -> R<Body> {
    match v.len() {
        0 => Err("nothing built".into()),
        1 => Ok(v.pop().unwrap()),
        _ => {
            if let Ok(Some(b)) = solidcraft_kernel::union_apart(&v) {
                return Ok(b);
            }
            let refs: Vec<&Body> = v.iter().collect();
            solidcraft_kernel::union_all(&refs).map_err(|e| e.to_string())
        }
    }
}

fn lathe(cx: &mut Ctx, n: &Node) -> R<Val> {
    let place = cx.place(n, "sketch")?;
    let pl = place.plane();
    let lp = cx.loops(n, "shape")?.remove(0);
    let Some(Val::Axis(ap, a, b)) = cx.get(n, "axis").cloned() else {
        return Err(format!("Lathe#{}: no axis", n.id));
    };
    // the axis in this sketch's coordinates
    let to2 = |w: Vec3| {
        let d = w - pl.origin;
        v2(d.dot(pl.x), d.dot(pl.y))
    };
    let (wa, wb) = (ap.plane().to_world(a), ap.plane().to_world(b));
    let (a2, b2) = (to2(wa), to2(wb));
    let dir = b2 - a2;
    let r = Region2 { outer: oriented(lp, true), holes: vec![] };
    let v = solidcraft_kernel::revolve(&pl, &[r], a2, dir * (1.0 / dir.len()), TAU).map_err(|e| format!("Lathe#{}: {e}", n.id))?;
    Ok(Val::Op(union(v)?, cx.flag(n, "cut")))
}

fn sweep(cx: &mut Ctx, n: &Node) -> R<Val> {
    let sk = cx.place(n, "sketch")?;
    let lp = oriented(cx.loops(n, "profile")?.remove(0), true);
    let region = Region2 { outer: lp, holes: vec![] };
    let cut = cx.flag(n, "cut");
    match cx.get(n, "path").cloned() {
        Some(Val::Helix(h)) => {
            let dir = h.dir * (1.0 / h.dir.len());
            let start = h.center + occt_xdir(dir) * h.radius;
            let plane = Plane { origin: start, x: sk.plane().x, y: sk.plane().y };
            let turns = h.height / h.pitch;
            let (axis, pitch) = if h.left { (dir * -1.0, -h.pitch) } else { (dir, h.pitch) };
            let b = solidcraft_kernel::sweep_helix(&plane, &region, h.center, axis, pitch, turns).map_err(|e| format!("Sweep#{} helix: {e}", n.id))?;
            Ok(Val::Op(b, cut))
        }
        Some(Val::Path(pts)) => {
            if pts.len() < 2 {
                return Err(format!("Sweep#{}: path has < 2 points", n.id));
            }
            let plane = Plane { origin: pts[0], x: sk.plane().x, y: sk.plane().y };
            let path: Vec<PathSeg> = pts.windows(2).map(|w| PathSeg::Line { a: w[0], b: w[1] }).collect();
            let b = solidcraft_kernel::sweep(&plane, &region, &path).map_err(|e| format!("Sweep#{}: {e}", n.id))?;
            Ok(Val::Op(b, cut))
        }
        _ => Err(format!("Sweep#{}: unsupported path", n.id)),
    }
}

fn loft(cx: &mut Ctx, n: &Node) -> R<Val> {
    let sk = if n.deps.get("sketchs").is_some() { "sketchs" } else { "sketches" };
    let sh = if n.deps.get("shapes").is_some() { "shapes" } else { "profiles" };
    let loops = cx.loops(n, sh)?;
    let places = n.dep_list(sk);
    let mut sections = vec![];
    for (i, l) in loops.into_iter().enumerate() {
        let pl = match places.get(i).and_then(|id| cx.store.get(*id)) {
            Some(Val::Place(p)) => p.plane(),
            _ => Plane::XY,
        };
        sections.push((pl, oriented(l, true)));
    }
    let b = solidcraft_kernel::loft(&sections).map_err(|e| format!("Loft#{}: {e}", n.id))?;
    Ok(Val::Op(b, cx.flag(n, "cut")))
}

fn part(cx: &mut Ctx, n: &Node) -> Val {
    let ops: Vec<(Body, bool)> = n
        .dep_list("operations")
        .iter()
        .filter_map(|id| match cx.store.get(*id) {
            Some(Val::Op(b, c)) => Some((b.clone(), *c)),
            _ => None,
        })
        .collect();
    let mut body: Option<Body> = None;
    let mut i = 0;
    while i < ops.len() {
        // a run of operations in one direction is one boolean with their union
        let cut = ops[i].1;
        let mut j = i;
        let mut tools = vec![];
        while j < ops.len() && ops[j].1 == cut {
            tools.push(ops[j].0.clone());
            j += 1;
        }
        let run = (i, j);
        i = j;
        let tool = match union(tools.clone()) {
            Ok(t) => t,
            Err(e) => {
                cx.errors.push(format!("{}#{} union of ops {}..{}: {e}", n.kind, n.id, run.0, run.1));
                continue;
            }
        };
        body = match (body.take(), cut) {
            (None, false) => Some(tool),
            (None, true) => None,
            (Some(b), c) => {
                let op = if c { BoolOp::Cut } else { BoolOp::Union };
                match solidcraft_kernel::boolean(&b, &tool, op) {
                    Ok(r) => r,
                    Err(e) => {
                        // one tool at a time, keeping what works
                        cx.errors.push(format!("{}#{} {:?} of ops {}..{}: {e}", n.kind, n.id, op, run.0, run.1));
                        let mut b = b;
                        for t in &tools {
                            if let Ok(Some(r)) = solidcraft_kernel::boolean(&b, t, op) {
                                b = r;
                            }
                        }
                        Some(b)
                    }
                }
            }
        };
    }
    let name = match cx.get(n, "name") {
        Some(Val::Str(s)) => s.clone(),
        _ => "part".into(),
    };
    Val::Part(body.map(|body| Part { name, body }))
}

/// Walk the DAG and collect the root's parts.
pub fn compile(dag: &Dag) -> CompileResult {
    let mut cx = Ctx { store: HashMap::new(), errors: vec![], unsupported: vec![] };
    for n in dag.order() {
        let v = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| handle(&mut cx, n))) {
            Ok(Ok(v)) => v,
            Ok(Err(e)) => {
                cx.errors.push(e);
                Val::Meta
            }
            Err(_) => {
                cx.errors.push(format!("{}#{}: panicked", n.kind, n.id));
                Val::Meta
            }
        };
        cx.store.insert(n.id.clone(), v);
    }
    let parts = match cx.store.remove(&dag.root) {
        Some(Val::Part(Some(p))) => vec![p],
        Some(Val::Parts(ps)) => ps,
        Some(Val::Op(b, _)) => vec![Part { name: "part".into(), body: b }],
        _ => vec![],
    };
    CompileResult { parts, errors: cx.errors, unsupported: cx.unsupported }
}
