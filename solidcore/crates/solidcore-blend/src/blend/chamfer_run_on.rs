//! The plan of a chamfer that runs on past the end of its edge. A chamfer deeper than a step
//! below its edge cuts into the wider part under the step: where the edge ends in the air, on the
//! face the step ends on, the executives end the chamfer on that face carried down into the wider
//! part, and leave a small upright wall there that nothing in the part made. The cutter that
//! takes the chamfer off has nothing to stop it at that wall: it runs out of the part.
//!
//! Not upstream (solidcore's). [`open_ends`] finds, before the chamfer, the ends of its edges
//! that lie in the air: a straight convex edge between faces that are flat or round along it,
//! with no concave edge at that end and no other chamfered edge. [`run_on`] finds, after it,
//! the chamfer's flat face and the wall: a flat face through the edge's end that meets the
//! chamfer's face in an inside corner. It lays out what the cutter takes past the wall, the
//! chamfer's section along the edge's line. An application takes the part's material within
//! that, and cuts it off where it is the wider part under the step and no more
//! ([`RunOn::only_narrows`]): where the part rises past the wall, towards the edge's line, the
//! chamfer would run into something else standing there. One of the edge's own faces must go on
//! there with the chamfer's long edge on it: where both end at the wall, as under a lip set in
//! from the sides, the chamfer ends with them. The section is laid out with straight sides, so
//! beside a round face the part must stay clear of that side.

use crate::blend::carried_face::{plane_normal, wall_support, SQUARE};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::blend::round_into_wall::edge_point;
use crate::blend::straight_wedge::{wedge_between, StraightWedge};
use crate::error::Result;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::query::face::p1::point_on_face;
use crate::surface::implicit::AnalyticSupport;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId};

/// How many equal parts of an edge are read for how near it comes to the chamfered edge's line.
const READ_ALONG: u32 = 16;

/// How far the section reaches back before the wall and on past the part, in its own reach.
const PAST: f64 = 0.125;

/// The least cosine between the edge and the normal of a wall it ends on.
const CROSSES: f64 = 0.1;

/// One of the edge's faces, in the plane square to the edge.
#[derive(Debug, Clone, Copy)]
struct Side {
    /// The unit direction from the edge into the face, at the edge.
    into: Vec3,
    /// The circle of a round face: a point of its axis, and its radius. `None` for a flat face.
    round: Option<(Point3, f64)>,
}

impl Side {
    /// From the edge at `at` to where the plane of unit normal `n`, square to the edge's direction
    /// `along` and `off` from the edge, meets the face: the nearest such point farther into the
    /// face than `zone`.
    fn foot(&self, at: Point3, along: Vec3, n: Vec3, off: f64, zone: f64) -> Option<Vec3> {
        let Some((axis, radius)) = self.round else {
            let far = off / self.into.dot(n);
            return (far.is_finite() && far > zone).then(|| self.into * far);
        };
        // the plane's line `from + t across` against the circle
        let (from, across) = (n * off, n.cross(along));
        let centre = axis - at;
        let centre = centre - along * centre.dot(along);
        let back = from - centre;
        let half = back.dot(across);
        let root = (half * half - back.dot(back) + radius * radius).sqrt();
        [-half - root, -half + root]
            .into_iter()
            .map(|t| from + across * t)
            .filter(|p| p.dot(self.into) > zone)
            .min_by(|p, q| p.length().total_cmp(&q.length()))
    }
}

/// An end of a chamfer's edge that lies in the air.
#[derive(Debug, Clone, Copy)]
pub struct OpenEnd {
    /// The edge's end.
    end: Point3,
    /// The edge's middle.
    middle: Point3,
    /// The unit direction along the edge, out of it at this end.
    out: Vec3,
    /// The edge's faces.
    sides: [Side; 2],
}

/// What a chamfer takes off past its edge's end.
#[derive(Debug, Clone, Copy)]
pub struct RunOn {
    /// The chamfer's section, a little before the wall: on the edge's line and on the chamfer's
    /// two long edges.
    pub section: [Point3; 3],
    /// The direction the section is swept along.
    pub along: Vec3,
    /// How far it is swept, past the part.
    pub length: f64,
    /// The chamfer's face.
    pub face: FaceId,
    /// Out of the chamfer's face, towards the edge's line.
    normal: Vec3,
    /// Where the chamfer's long edges meet the wall.
    feet: [Point3; 2],
    /// A point of the wall.
    wall: Point3,
    /// The wall's normal, away from the chamfer.
    wall_normal: Vec3,
    /// How far the edge's line is from the chamfer's face.
    depth: f64,
    /// For a round face of the edge, the unit normal of the section's straight side beside it.
    chords: [Option<Vec3>; 2],
    /// How near two points are one.
    zone: f64,
}

/// The part's size and how near two of its points are one.
fn measures(k: &Kernel, b: &mut Brep) -> Result<Option<[f64; 2]>> {
    let size = calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?
        .size()
        .length();
    if !(size > 0.0 && size.is_finite()) {
        return Ok(None);
    }
    let zone = brep_zone_tol_3d(k, b, SmallTopoType::default()).max((size * 1e-9).max(1e-9));
    Ok(Some([size, zone]))
}

/// The axis's point and the radius of `face` where it is a cylinder along `along`.
fn round_along(k: &Kernel, b: &Brep, face: FaceId, along: Vec3) -> Result<Option<(Point3, f64)>> {
    let Some(AnalyticSupport::Cylinder { placement, radius }) = wall_support(k, b, face)? else {
        return Ok(None);
    };
    let square = placement.z_axis().cross(along).length() <= SQUARE;
    Ok((square && radius > 0.0).then(|| (placement.origin(), radius)))
}

/// The ends in the air of the edges `edges`, which are to be chamfered together.
///
/// # Errors
/// The kernel's, reading the edges and their faces, and a cancel.
pub fn open_ends(k: &Kernel, b: &mut Brep, edges: &[EdgeId]) -> Result<Vec<OpenEnd>> {
    let Some([_, zone]) = measures(k, b)? else {
        return Ok(Vec::new());
    };
    let mut found = Vec::new();
    for &e in edges {
        k.check_cancelled("blend::chamfer_run_on::open_ends")?;
        let holds = |k: &Kernel, b: &Brep, f: FaceId, along: Vec3| {
            Ok(plane_normal(k, b, f, zone)?.is_some() || round_along(k, b, f, along)?.is_some())
        };
        let Some(w) = wedge_between(k, b, e, zone, holds)?.filter(|w| !w.concave) else {
            continue;
        };
        let mut sides = w.into.map(|into| Side { into, round: None });
        for (side, f) in sides.iter_mut().zip(w.faces) {
            if plane_normal(k, b, f, zone)?.is_none() {
                side.round = round_along(k, b, f, w.along)?;
            }
        }
        let StraightWedge { start, end, .. } = w;
        for (v, end, out) in [
            (w.vertices[0], start, -w.along),
            (w.vertices[1], end, w.along),
        ] {
            let mut open = true;
            for other in vertex::edges(b, v, None)? {
                open = open
                    && (other == e || !(edges.contains(&other) || is_concave_edge(k, b, other)?));
            }
            if open {
                found.push(OpenEnd {
                    end,
                    middle: start + (w.end - start) * 0.5,
                    out,
                    sides,
                });
            }
        }
    }
    Ok(found)
}

/// The flat face that chamfers the edge of `at` in `b`, its normal towards the edge's line, and
/// from the edge to where it meets each of the edge's faces.
fn chamfer_face(
    k: &Kernel,
    b: &mut Brep,
    at: &OpenEnd,
    zone: f64,
) -> Result<Option<(FaceId, Vec3, [Vec3; 2])>> {
    for f in b.face_list().to_vec() {
        let Some(n) = plane_normal(k, b, f, zone)? else {
            continue;
        };
        if n.dot(at.out).abs() > CROSSES {
            continue;
        }
        let Some(&e) = face_edges(b, f)?.first() else {
            continue;
        };
        let off = (edge_point(k, b, e, 0.0)? - at.middle).dot(n);
        let [Some(x), Some(y)] = at.sides.map(|s| s.foot(at.middle, at.out, n, off, zone)) else {
            continue;
        };
        // (the far side of a part lies between the lines too, and not at both)
        let mut whole = true;
        for on in [(x + y) * 0.5, x, y] {
            whole = whole && point_on_face(k, b, f, at.middle + on, zone)?.is_some();
        }
        if whole {
            let n = if off > 0.0 { -n } else { n };
            return Ok(Some((f, n, [x, y])));
        }
    }
    Ok(None)
}

/// What the chamfer of `at`'s edge takes off past the wall it was ended on in `b`, the part with
/// the chamfer. `None` where it ends on no such wall.
///
/// # Errors
/// The kernel's, reading the part, and a cancel.
pub fn run_on(k: &Kernel, b: &mut Brep, at: &OpenEnd) -> Result<Option<RunOn>> {
    k.check_cancelled("blend::chamfer_run_on::run_on")?;
    let Some([size, zone]) = measures(k, b)? else {
        return Ok(None);
    };
    let Some((face, normal, feet)) = chamfer_face(k, b, at, zone)? else {
        return Ok(None);
    };
    let mut wall_normal = None;
    for e in face_edges(b, face)? {
        for f in edge::faces(b, e, None)? {
            if f == face || wall_normal.is_some() {
                continue;
            }
            let Some(n) = plane_normal(k, b, f, zone)? else {
                continue;
            };
            let crosses = n.dot(at.out);
            if crosses.abs() < CROSSES {
                continue;
            }
            let n = if crosses < 0.0 { -n } else { n };
            let on = edge_point(k, b, e, 0.5)?;
            if (on - at.end).dot(n).abs() <= zone && is_concave_edge(k, b, e)? {
                wall_normal = Some(n);
            }
        }
    }
    let Some(wall_normal) = wall_normal else {
        return Ok(None);
    };
    // the edge's line and the chamfer's long edges, each where it meets the wall's plane
    let lines = [at.end, at.end + feet[0], at.end + feet[1]];
    let crosses = wall_normal.dot(at.out);
    let to_wall = lines.map(|p| (at.end - p).dot(wall_normal) / crosses);
    let first = to_wall.into_iter().fold(f64::INFINITY, f64::min);
    let feet_at = [
        lines[1] + at.out * to_wall[1],
        lines[2] + at.out * to_wall[2],
    ];
    let past = PAST * feet[0].length().max(feet[1].length());
    let from = at.out * (first - past);
    let [beside_a, beside_b] = feet.map(|foot| {
        let n = foot.cross(at.out);
        n * (1.0 / n.length())
    });
    let chords = [
        at.sides[0].round.map(|_| beside_a),
        at.sides[1].round.map(|_| beside_b),
    ];
    Ok(Some(RunOn {
        section: lines.map(|p| p + from),
        along: at.out,
        length: past - first + size + past,
        face,
        normal,
        feet: feet_at,
        wall: at.end,
        wall_normal,
        depth: (at.end - lines[1]).dot(normal),
        chords,
        zone,
    }))
}

impl RunOn {
    /// Whether face `f` of what is swept lies in the plane of the chamfer's face.
    ///
    /// # Errors
    /// The kernel's, reading the face.
    pub fn on_chamfer(&self, k: &Kernel, b: &Brep, f: FaceId) -> Result<bool> {
        let Some(n) = plane_normal(k, b, f, self.zone)? else {
            return Ok(false);
        };
        if n.cross(self.normal).length() > CROSSES {
            return Ok(false);
        }
        for e in face_edges(b, f)? {
            if (edge_point(k, b, e, 0.5)? - self.section[1])
                .dot(self.normal)
                .abs()
                > self.zone
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Whether `piece`, the part's material within the sweep, starts at the wall with one of the
    /// chamfer's long edges, stays clear of the edge's line there, and nowhere past the wall comes
    /// nearer to that line, nor anywhere to the section's side beside a round face.
    ///
    /// # Errors
    /// The kernel's, reading the piece.
    pub fn only_narrows(&self, k: &Kernel, piece: &Brep) -> Result<bool> {
        let mut at_wall = 0.0_f64;
        let mut anywhere = 0.0_f64;
        let mut goes_on = false;
        for &e in piece.edge_list() {
            for j in 0..=READ_ALONG {
                let p = edge_point(k, piece, e, f64::from(j) / f64::from(READ_ALONG))?;
                let past = (p - self.wall).dot(self.wall_normal);
                if past < -self.zone {
                    return Ok(false);
                }
                goes_on |= self.feet.iter().any(|&f| (p - f).length() <= self.zone);
                let beside = |n: Vec3| (p - self.wall).dot(n).abs() <= self.zone;
                if self.chords.iter().flatten().any(|&n| beside(n)) {
                    return Ok(false);
                }
                let height = (p - self.section[1]).dot(self.normal);
                anywhere = anywhere.max(height);
                if past <= self.zone {
                    at_wall = at_wall.max(height);
                }
            }
        }
        Ok(goes_on
            && at_wall > self.zone
            && anywhere <= at_wall + self.zone
            && at_wall < self.depth - self.zone)
    }
}
