//! Not upstream: the plan of a draft built from the bands between the faces and their drafted
//! places, where the drafted faces pass a corner they did not reach before.
//!
//! The local operation moves the faces and extends or trims the ones beside them, each edge and
//! vertex staying between the faces it was between. A drafted face that passes over the point
//! where three other faces of the part meet (a slanted rib's side, the ceiling above it and the
//! step beside it) changes which faces meet: two edges that lay on one line join, a vertex gives
//! way to another two. No extending and trimming of the faces as they were gives that body.
//!
//! What the draft takes off and puts on is plain, though. On each side of the neutral plane it is
//! the band between the face and its drafted place, which lies in the material where the face
//! leans in, and in the air where it leans out. Of the band only the part before the face itself
//! counts, and the faces beside it go on as they are: cut along the planes of those faces, the
//! part of the band in the material (or in the air) falls into cells, and the cells that lie on
//! the face are what comes off (or goes on). An application builds that by booleans.
//!
//! A curved face beside is not cut along where it bounds the band: it does as far as it reaches
//! itself. Where it ends at a foot and the cell goes on round it (a round boss's drafted top that
//! passes the foot of the boss), the cell is more than the draft takes off ([`walls_bound`]). One
//! that goes on into the band, as the curved ceiling over a post whose side leans in under it,
//! parts the bands as a plane does, by its own surface as far as that
//! reaches ([`Bands::through`]).
//!
//! [`plan`] gives the bands as sweeps of a triangle: its corner on the hinge, where the neutral
//! plane meets the face, and its two sides up the face and up the drafted face, to one level past
//! the part. A flat face's runs along the hinge, from the contact with a round drafted with it or
//! from well past the part; a round's turns about its axis, from wall to wall or all round.
//!
//! Deviations: none. No recursion.

use super::definition::{cone_draft, plane_draft};
use super::Draft;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::api_queries::brep_bounding_box;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p3::calc_sector_angle;
use crate::topology::face::p2::outer_faceuse;
use crate::topology::face::p4 as face4;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId};
use crate::Result;

/// The most two unit directions may be off square or parallel by to be taken as so.
const SAME_DIRECTION: f64 = 1e-9;

/// The least sine of the angle between a round's two contacts.
const LEAST_TURN: f64 = 1e-6;

/// How far past the part the bands reach, as a share of its size.
const PAST: f64 = 0.25;

/// The share of its radius on the neutral plane a round keeps at least, old and drafted, within
/// its band: a band ends short of a cone's apex.
const KEPT_RADIUS: f64 = 0.05;

/// How near a half turn, in radians, the material at an edge is taken to run smoothly past it.
const SMOOTH: f64 = 1e-4;

/// How many equal parts of an edge are read for the side of the neutral plane it lies on.
const READ_ALONG: u32 = 4;

/// How a band's triangle is swept.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BandSweep {
    /// Along the unit `direction` by `length`.
    Along {
        /// The unit direction.
        direction: Vec3,
        /// How far.
        length: f64,
    },
    /// Right-handed about the unit `axis` through `origin` by `turn` radians.
    About {
        /// A point of the axis.
        origin: Point3,
        /// Its unit direction.
        axis: Vec3,
        /// The angle, a whole turn at most.
        turn: f64,
    },
}

impl BandSweep {
    /// Where `p` of the triangle is half way along the sweep.
    #[must_use]
    pub fn half_way(&self, p: Point3) -> Point3 {
        match *self {
            Self::Along { direction, length } => p + direction * (0.5 * length),
            Self::About { origin, axis, turn } => {
                let centre = origin + axis * (p - origin).dot(axis);
                let (u, half) = (p - centre, 0.5 * turn);
                centre + u * det::cos(half) + axis.cross(u) * det::sin(half)
            }
        }
    }
}

/// The band between one face and its drafted place, on one side of the neutral plane.
#[derive(Debug, Clone, PartialEq)]
pub struct Band {
    /// The face.
    pub face: FaceId,
    /// The triangle swept: on the hinge, on the face's surface, on the drafted one.
    pub section: [Point3; 3],
    /// How it is swept.
    pub sweep: BandSweep,
}

impl Band {
    /// A point inside the band's side on the face's surface.
    #[must_use]
    pub fn on_face(&self) -> Point3 {
        let [hinge, old, _] = self.section;
        self.sweep.half_way(hinge + (old - hinge) * 0.5)
    }

    /// A point inside the band's side on the drafted face.
    #[must_use]
    pub fn on_drafted(&self) -> Point3 {
        let [hinge, _, drafted] = self.section;
        self.sweep.half_way(hinge + (drafted - hinge) * 0.5)
    }
}

/// The bands on one side of the neutral plane and what parts them.
#[derive(Debug, Clone, PartialEq)]
pub struct Bands {
    /// Whether the faces lean out there, so that the bands' cells go on; else they come off.
    pub adds: bool,
    /// The band of each drafted face, those of a round and its walls side by side.
    pub bands: Vec<Band>,
    /// The planes of the flat faces beside the drafted ones, each by its point nearest the part's
    /// middle and its unit normal: the bands are cut into cells along them.
    pub beside: Vec<[Vec3; 2]>,
    /// The curved faces beside that go on into the bands: their surfaces part the cells too.
    pub through: Vec<FaceId>,
}

/// A plan of the draft's bands ([`plan`]).
#[derive(Debug, Clone, PartialEq)]
pub struct DraftBands {
    /// Each side of the neutral plane the faces reach to.
    pub sides: Vec<Bands>,
    /// The curved faces beside the drafted ones: a cell must end at them ([`walls_bound`]).
    pub walls: Vec<FaceId>,
    /// How far past the part a plane that parts the bands must reach from its point.
    pub reach: f64,
    /// The part's tolerance.
    pub tolerance: f64,
}

/// How far off the drafted face, in tolerances, a corner of a cut cell still counts as on it.
const ON_FACE: f64 = 10.0;

impl DraftBands {
    /// Within what distance a cell's corner is on the face drafted.
    #[must_use]
    pub fn on_face(&self) -> f64 {
        ON_FACE * self.tolerance
    }
}

/// How far inside a band's side on its face, in tolerances, a point is looked for that tells
/// whether the face lies there: well inside where the side is wide enough.
const WELL_INSIDE: [f64; 4] = [1e4, 1e3, 1e2, 10.0];

impl DraftBands {
    /// The span of a plane that parts the bands, to each side of its point.
    #[must_use]
    pub fn span(&self) -> [f64; 2] {
        [-self.reach, self.reach]
    }

    /// How far inside a band's side on its face a point is looked for that tells whether the face
    /// lies there, the best first.
    #[must_use]
    pub fn well_inside(&self) -> [f64; 4] {
        WELL_INSIDE.map(|wide| wide * self.tolerance)
    }
}

/// Whether a plane cut a solid of the volume `whole` in two, given the volumes of what the cut
/// gave on each side: one that misses the solid gives all of it on both.
#[must_use]
pub fn cut_in_two(whole: f64, [one, other]: [f64; 2]) -> bool {
    one + other <= 1.5 * whole
}

/// What tells a solid from a part of it without measuring either: its corners, and how many edges
/// and faces it has.
#[derive(Debug, Clone, PartialEq)]
pub struct Outline {
    corners: Vec<Point3>,
    counts: [usize; 2],
}

impl Outline {
    /// The outline of `b`.
    ///
    /// # Errors
    /// Those of the vertices' points.
    pub fn of(b: &Brep) -> Result<Self> {
        let corners = b.vertex_list().iter().map(|&v| vertex::point(b, v));
        Ok(Self {
            corners: corners.collect::<Result<_>>()?,
            counts: [b.edge_list().len(), b.face_list().len()],
        })
    }

    /// Whether a plane or surface cut this solid in two, given what the cut gave on each side: a
    /// corner is missing from one of them, or else both are the whole solid. `None` where that
    /// does not tell.
    #[must_use]
    pub fn cut_in_two(&self, sides: [&Self; 2], tolerance: f64) -> Option<bool> {
        let has =
            |side: &Self, p: Point3| side.corners.iter().any(|&q| (q - p).length() <= tolerance);
        if self
            .corners
            .iter()
            .any(|&p| sides.iter().any(|side| !has(side, p)))
        {
            return Some(true);
        }
        sides
            .iter()
            .all(|side| side.counts == self.counts)
            .then_some(false)
    }
}

/// Two unit directions square to the unit `normal` and to each other, right-handed with it.
#[must_use]
pub fn across(normal: Vec3) -> [Vec3; 2] {
    let n = if normal.x.abs() < 0.5 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let u = n - normal * n.dot(normal);
    let u = u * (1.0 / u.length());
    [u, normal.cross(u)]
}

/// A drafted face, its hinge and how its band is swept; `at` gives where the face and the drafted
/// one are at a height above the neutral plane.
enum Hinged {
    /// A flat face: a point of its hinge, the hinge's unit direction, and the run of the face and
    /// of the drafted one for each unit of height.
    Flat {
        hinge: Point3,
        along: Vec3,
        runs: [Vec3; 2],
        outward: Vec3,
    },
    /// A round or a cone about the neutral plane's normal: the centre and the radius of its
    /// hinge, and the slopes of its radius and of the drafted one's.
    Round {
        centre: Point3,
        radius: f64,
        slopes: [f64; 2],
    },
}

impl Hinged {
    /// Whether the other is the same round: one cone about one axis, to `tolerance`.
    fn same_round(&self, other: &Self, up: Vec3, tolerance: f64) -> bool {
        match (self, other) {
            (
                Self::Round {
                    centre,
                    radius,
                    slopes: [slope, _],
                },
                Self::Round {
                    centre: c,
                    radius: r,
                    slopes: [s, _],
                },
            ) => {
                (*c - *centre).cross(up).length() <= tolerance
                    && (r - radius).abs() <= tolerance
                    && (s - slope).abs() <= SAME_DIRECTION
            }
            _ => false,
        }
    }
}

/// The part of the turn `turn` from the direction `from` that each of `pieces` of the round about
/// the axis through `centre` takes up, each to half way to the next: the piece, the unit direction
/// its part starts at and the part's angle. `None` where two pieces lie over each other.
fn parted(
    k: &Kernel,
    b: &Brep,
    pieces: &[FaceId],
    (centre, axis, radius): (Point3, Vec3, f64),
    (from, turn): (Vec3, f64),
    tolerance: f64,
) -> Result<Option<Vec<(FaceId, Vec3, f64)>>> {
    let across = axis.cross(from);
    let mut spans = Vec::with_capacity(pieces.len());
    for &f in pieces {
        let (mut first, mut last) = (turn, 0.0_f64);
        for e in face4::edges(b, f, None, false, None)? {
            let held = b.edge(e)?;
            let Some(curve) = held.curve.as_ref() else {
                continue;
            };
            let (t0, t1) = (held.interval.min(), held.interval.max());
            for i in 0..=READ_ALONG {
                let part = f64::from(i) / f64::from(READ_ALONG);
                let u = curve.evaluate_point(k, t0 + (t1 - t0) * part)? - centre;
                // (measured from half way round, where no piece is a whole turn away)
                let at = det::atan2(u.dot(across), u.dot(from));
                let at = if at < 0.5 * turn - std::f64::consts::PI {
                    at + std::f64::consts::TAU
                } else {
                    at
                };
                first = first.min(at);
                last = last.max(at);
            }
        }
        spans.push((f, first, last));
    }
    spans.sort_by(|a, b| a.1.total_cmp(&b.1));
    let mut out = Vec::with_capacity(spans.len());
    let mut start = 0.0;
    for (i, &(f, _, last)) in spans.iter().enumerate() {
        let end = match spans.get(i + 1) {
            Some(&(_, next, _)) if (next - last) * radius <= tolerance => return Ok(None),
            Some(&(_, next, _)) => 0.5 * (last + next),
            None => turn,
        };
        if end - start <= LEAST_TURN {
            return Ok(None);
        }
        out.push((
            f,
            from * det::cos(start) + across * det::sin(start),
            end - start,
        ));
        start = end;
    }
    Ok(Some(out))
}

/// What [`hinged`] finds of `f`: `None` for a face that is neither flat nor a round or cone about
/// the neutral plane's normal, and for one that cannot be drafted.
fn hinged(k: &Kernel, b: &Brep, f: FaceId, draft: &Draft) -> Result<Option<Hinged>> {
    let (Some(surface), Some(outer)) = (b.face(f)?.surface.as_ref(), outer_faceuse(b, f)?) else {
        return Ok(None);
    };
    let outward = b.faceuse(outer)?.orientation == OrientType::Same;
    let up = draft.neutral_normal();
    match surface.kind_with_nurb(k)? {
        SurfaceKind::Plane(plane) => {
            let n = plane.position().z_axis() * if outward { 1.0 } else { -1.0 };
            let Ok(d) = plane_draft(plane.position().origin(), n, draft) else {
                return Ok(None);
            };
            let run = |n: Vec3| {
                let m = up - n * n.dot(up);
                m * (1.0 / m.dot(up))
            };
            let runs = [run(n), run(d.normal)];
            // (a face turned past square to the neutral plane has no band up from it)
            if d.normal.dot(n) <= 0.0 || runs.iter().any(|r| !r.length().is_finite()) {
                return Ok(None);
            }
            Ok(Some(Hinged::Flat {
                hinge: d.hinge,
                along: d.axis,
                runs,
                outward: n,
            }))
        }
        SurfaceKind::Cone(c) => {
            let Ok(d) = cone_draft(c, outward, draft)? else {
                return Ok(None);
            };
            if up.cross(d.along).length() > SAME_DIRECTION {
                return Ok(None);
            }
            let sense = d.along.dot(up).signum();
            Ok(Some(Hinged::Round {
                centre: d.centre,
                radius: d.r0,
                slopes: [d.slope * sense, d.turned * sense],
            }))
        }
        _ => Ok(None),
    }
}

/// The edges between two different faces that have `f` on one side, each with the other face;
/// `None` where an edge of `f` has not two faces.
fn beside(b: &Brep, f: FaceId) -> Result<Option<Vec<(EdgeId, FaceId)>>> {
    let mut out = Vec::new();
    for e in face4::edges(b, f, None, false, None)? {
        match edge::faces(b, e, None)?.as_slice() {
            // (a seam)
            [g] if *g == f => {}
            [g, h] if *g == f && *h == f => {}
            [g, h] if *g == f => out.push((e, *h)),
            [g, h] if *h == f => out.push((e, *g)),
            _ => return Ok(None),
        }
    }
    Ok(Some(out))
}

/// Whether the faces `walls` bound the solid `b` all along: at each of their edges with another
/// face the material ends there or turns in behind them. Where it spreads out past one, or runs on
/// smoothly, the solid reaches round the wall.
///
/// # Errors
/// Those of the topology queries and the edges' sectors.
pub fn walls_bound(k: &Kernel, b: &mut Brep, walls: &[FaceId]) -> Result<bool> {
    for &f in walls {
        let Some(around) = beside(b, f)? else {
            return Ok(false);
        };
        for (e, g) in around {
            if walls.contains(&g) {
                continue;
            }
            let Some(eu) = edge::primary_edgeuse(b, e)? else {
                return Ok(false);
            };
            let middle = b.edge(e)?.interval.evaluate(0.5);
            let sector = calc_sector_angle(k, b, eu, middle)?;
            if (sector - std::f64::consts::PI).abs() <= SMOOTH || is_concave_edge(k, b, e)? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// How far `e` reaches below and above the neutral plane.
fn levels(k: &Kernel, b: &Brep, e: EdgeId, height: impl Fn(Point3) -> f64) -> Result<[f64; 2]> {
    let held = b.edge(e)?;
    let (t0, t1) = (held.interval.min(), held.interval.max());
    let mut out = [0.0_f64; 2];
    if let Some(curve) = held.curve.as_ref() {
        for i in 0..=READ_ALONG {
            let part = f64::from(i) / f64::from(READ_ALONG);
            let h = height(curve.evaluate_point(k, t0 + (t1 - t0) * part)?);
            let [low, high] = out;
            out = [low.min(h), high.max(h)];
        }
    }
    Ok(out)
}

/// The contacts of the round `f` about the axis through `centre` with the flat faces beside it
/// among `picked`, each with the unit direction from the axis to it.
fn contacts(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    picked: &[FaceId],
    (centre, axis, radius): (Point3, Vec3, f64),
    tolerance: f64,
) -> Result<Option<Vec<(FaceId, Vec3)>>> {
    let Some(around) = beside(b, f)? else {
        return Ok(None);
    };
    let mut out: Vec<(FaceId, Vec3)> = Vec::new();
    for (_, g) in around {
        if !picked.contains(&g) || out.iter().any(|&(h, _)| h == g) {
            continue;
        }
        let Some(SurfaceKind::Plane(plane)) = b
            .face(g)?
            .surface
            .as_ref()
            .map(|s: &Surface| s.kind_with_nurb(k))
            .transpose()?
        else {
            return Ok(None);
        };
        let n = plane.position().z_axis();
        let off = (plane.position().origin() - centre).dot(n);
        if n.dot(axis).abs() > SAME_DIRECTION || (off.abs() - radius).abs() > tolerance {
            return Ok(None);
        }
        out.push((g, n * off.signum()));
    }
    Ok(Some(out))
}

/// The bands of the draft `draft` of the faces `picked` of the solid `b`. `None` where the plan
/// does not apply: a drafted face that is neither flat nor a round about the neutral plane's
/// normal, whole or between two flat walls it touches that are drafted too, in one piece or more; two
/// drafted faces that meet in any other way; and a round that comes near its apex within the part's drafted height.
///
/// # Errors
///
/// Those of the surfaces' kinds, the curves, the boxes and the topology queries.
pub fn plan(
    k: &Kernel,
    b: &mut Brep,
    picked: &[FaceId],
    draft: &Draft,
) -> Result<Option<DraftBands>> {
    let up = draft.neutral_normal();
    let height = |p: Point3| (p - draft.neutral_origin()).dot(up);
    let bounds = brep_bounding_box(k, b, false)?;
    let size = bounds.size().length();
    if !(size > 0.0 && size.is_finite()) || draft.angle() == 0.0 {
        return Ok(None);
    }
    let tolerance = b.tolerance();
    // the part's own span of heights, a margin past it
    let centre = bounds.min + bounds.size() * 0.5;
    let middle = height(centre);
    let half = 0.5
        * (bounds.size().x * up.x.abs()
            + bounds.size().y * up.y.abs()
            + bounds.size().z * up.z.abs())
        + PAST * size;
    let mut caps = [middle - half, middle + half];

    let mut faces = Vec::with_capacity(picked.len());
    for &f in picked {
        let Some(h) = hinged(k, b, f, draft)? else {
            return Ok(None);
        };
        if let Hinged::Round { radius, slopes, .. } = h {
            for (cap, side) in caps.iter_mut().zip([-1.0, 1.0]) {
                for slope in slopes {
                    let closing = -slope * side;
                    if closing > 0.0 {
                        let most = radius * (1.0 - KEPT_RADIUS) / closing;
                        *cap = side * (*cap * side).min(most);
                    }
                }
            }
        }
        faces.push((f, h));
    }

    // what the faces reach to, and what is beside them on each side
    let mut reached = [false; 2];
    let mut planes: [Vec<[Vec3; 2]>; 2] = [Vec::new(), Vec::new()];
    let mut through: [Vec<FaceId>; 2] = [Vec::new(), Vec::new()];
    let mut walls: Vec<FaceId> = Vec::new();
    // (a positive angle leans the faces in going along the pull)
    let leans_out_above = (draft.angle() < 0.0) != (up.dot(draft.pull()) < 0.0);
    for &(f, ref face) in &faces {
        let Some(around) = beside(b, f)? else {
            return Ok(None);
        };
        for (e, g) in around {
            let [low, high] = levels(k, b, e, height)?;
            let on = [low < -tolerance, high > tolerance];
            for (r, here) in reached.iter_mut().zip(on) {
                *r |= here;
            }
            if picked.contains(&g) {
                let touch = matches!(face, Hinged::Round { .. })
                    != faces
                        .iter()
                        .any(|(h, x)| *h == g && matches!(x, Hinged::Round { .. }));
                if !touch {
                    return Ok(None);
                }
                continue;
            }
            let Some(surface) = b.face(g)?.surface.as_ref() else {
                return Ok(None);
            };
            if let SurfaceKind::Plane(plane) = surface.kind_with_nurb(k)? {
                let (at, n) = (plane.position().origin(), plane.position().z_axis());
                if let Hinged::Flat { outward, .. } = face {
                    if n.cross(*outward).length() <= SAME_DIRECTION {
                        return Ok(None);
                    }
                }
                // the neutral plane parts nothing of a side
                if n.cross(up).length() <= SAME_DIRECTION && height(at).abs() <= tolerance {
                    continue;
                }
                for (side, here) in planes.iter_mut().zip(on) {
                    let known = side.iter().any(|&[q, m]| {
                        n.cross(m).length() <= SAME_DIRECTION && (at - q).dot(m).abs() <= tolerance
                    });
                    if here && !known {
                        // (a plane's own origin may lie far from the part, past the cut's reach)
                        side.push([centre + n * (at - centre).dot(n), n]);
                    }
                }
            } else {
                // a curved face beside goes on into the band where the two meet in a hollow
                // edge and the band is in the material, or in a ridge and it is in the air
                let concave = is_concave_edge(k, b, e)?;
                let [below, above] = on;
                let out = [!leans_out_above, leans_out_above];
                let mut goes_on = false;
                for ((side, here), out) in through.iter_mut().zip([below, above]).zip(out) {
                    if here && concave != out {
                        if !side.contains(&g) {
                            side.push(g);
                        }
                        goes_on = true;
                    }
                }
                if !goes_on && !walls.contains(&g) {
                    walls.push(g);
                }
            }
        }
    }

    // where each flat face's band is bounded along its hinge, and each round's turn
    let far = (1.0 + PAST) * size;
    let mut runs = Vec::with_capacity(faces.len());
    for &(f, ref face) in &faces {
        runs.push(match *face {
            Hinged::Flat { hinge, along, .. } => {
                let at = (centre - hinge).dot(along);
                let inside = {
                    let on = face4::vertices(b, f, None, false, None)?;
                    let mut sum = 0.0;
                    for &v in &on {
                        sum += (vertex::point(b, v)? - hinge).dot(along);
                    }
                    sum / f64::from(u32::try_from(on.len().max(1)).unwrap_or(u32::MAX))
                };
                (f, [at - far, at + far], inside)
            }
            Hinged::Round { .. } => (f, [0.0, std::f64::consts::TAU], 0.0),
        });
    }
    let mut starts = Vec::new();
    let mut turned: Vec<FaceId> = Vec::new();
    for &(f, ref face) in &faces {
        let Hinged::Round {
            centre,
            radius,
            slopes: [slope, _],
        } = *face
        else {
            continue;
        };
        if turned.contains(&f) {
            continue;
        }
        // (a round that a step parts is drafted piece by piece)
        let pieces: Vec<FaceId> = faces
            .iter()
            .filter(|(_, other)| face.same_round(other, up, tolerance))
            .map(|&(g, _)| g)
            .collect();
        turned.extend(&pieces);
        let mut touching: Vec<(FaceId, Vec3)> = Vec::new();
        for &g in &pieces {
            let Some(found) = contacts(k, b, g, picked, (centre, up, radius), tolerance)? else {
                return Ok(None);
            };
            for (wall, to) in found {
                if !touching.iter().any(|&(h, _)| h == wall) {
                    touching.push((wall, to));
                }
            }
        }
        match *touching.as_slice() {
            [] if pieces.len() == 1 => {
                // a whole round: its boundary runs all round it, with no edge up its side
                for (e, _) in beside(b, f)?.unwrap_or_default() {
                    if edge::start_vertex(b, e)? != edge::end_vertex(b, e)? {
                        return Ok(None);
                    }
                }
            }
            [(g, one), (h, other)] if slope == 0.0 => {
                let turning = one.cross(other).dot(up);
                if turning.abs() <= LEAST_TURN {
                    return Ok(None);
                }
                let turn = det::atan2(turning.abs(), one.dot(other));
                let from = if turning > 0.0 { one } else { other };
                let Some(parts) =
                    parted(k, b, &pieces, (centre, up, radius), (from, turn), tolerance)?
                else {
                    return Ok(None);
                };
                starts.extend(parts);
                for (wall, to) in [(g, one), (h, other)] {
                    let along = faces.iter().find_map(|(x, y)| match y {
                        Hinged::Flat { hinge, along, .. } if *x == wall => Some((*hinge, *along)),
                        _ => None,
                    });
                    let run = runs.iter_mut().find(|(x, ..)| *x == wall);
                    let (Some((hinge, along)), Some((_, [low, high], inside))) = (along, run)
                    else {
                        return Ok(None);
                    };
                    let at = (centre + to * radius - hinge).dot(along);
                    if *inside > at {
                        *low = low.max(at);
                    } else {
                        *high = high.min(at);
                    }
                }
            }
            _ => return Ok(None),
        }
    }

    let mut sides = Vec::new();
    let parting = planes.into_iter().zip(through);
    for (i, (side, (beside, through))) in [-1.0, 1.0].into_iter().zip(parting).enumerate() {
        let (Some(&cap), Some(&here)) = (caps.get(i), reached.get(i)) else {
            return Ok(None);
        };
        if !here {
            continue;
        }
        if cap * side <= tolerance {
            return Ok(None);
        }
        let mut bands = Vec::with_capacity(faces.len());
        for (&(f, ref face), &(_, [low, high], _)) in faces.iter().zip(&runs) {
            bands.push(match *face {
                Hinged::Flat {
                    hinge, along, runs, ..
                } => {
                    if high - low <= tolerance {
                        return Ok(None);
                    }
                    let from = hinge + along * low;
                    let [old, drafted] = runs.map(|r| from + r * cap);
                    Band {
                        face: f,
                        section: [from, old, drafted],
                        sweep: BandSweep::Along {
                            direction: along,
                            length: high - low,
                        },
                    }
                }
                Hinged::Round {
                    centre,
                    radius,
                    slopes,
                } => {
                    let (radial, turn) = starts
                        .iter()
                        .find(|(x, ..)| *x == f)
                        .map_or((None, std::f64::consts::TAU), |&(_, r, t)| (Some(r), t));
                    let [any, _] = across(up);
                    let radial = radial.unwrap_or(any);
                    let at = |r: f64| centre + up * cap + radial * r;
                    let [old, drafted] = slopes.map(|s| at(radius + s * cap));
                    Band {
                        face: f,
                        section: [centre + radial * radius, old, drafted],
                        sweep: BandSweep::About {
                            origin: centre,
                            axis: up,
                            turn,
                        },
                    }
                }
            });
        }
        sides.push(Bands {
            adds: leans_out_above == (side > 0.0),
            bands,
            beside,
            through,
        });
    }
    Ok((!sides.is_empty()).then_some(DraftBands {
        sides,
        walls,
        reach: 4.0 * size + bounds.min.length() + bounds.max.length(),
        tolerance,
    }))
}
