//! The plan of a chamfer or a round of a straight edge between two flat faces whose end crosses
//! more than one wall: the edge runs up against a rib standing on one of its faces, and the rib's
//! foot turns within the blend's band (a slanted end wall that goes over into a rounded corner).
//! The blend executives end a blend on one face and refuse it there. The blend itself is plain:
//! it stops on each wall carried on into the part.
//!
//! So does an edge that ends in a corner of more than one wall ([`corner_faces`]): an overhanging
//! rib's edge runs down to the wall the rib stands out from, and there another face of the part
//! cuts the rib off from below, on the side of the edge's other face. That face cuts the blend
//! too, and the wall carried on ends it above.
//!
//! Not upstream (solidcore's). The walls are ruled square to the face they stand on, so carried
//! on they are the foot swept into the face's material: the blend takes off what lies within its
//! section along the edge and under the part of the face between the feet at the edge's two ends
//! ([`EndsOnWalls::outline`]). An application sweeps both and takes their common part off.
//! Only the walls within the band and the edge's own faces may bound that
//! ([`EndsOnWalls::faces`]).
//!
//! Deviations: none. No recursion.

use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::blend::round_into_wall::{edge_point, moved, piece, wall_of, Wall, WallPiece};
use crate::blend::run_out::{one, RunOut, RunOutKind};
use crate::blend::straight_wedge::{flat_wedge, StraightWedge};
use crate::error::Result;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

/// How many equal parts of a foot are read for where it runs.
const READ_ALONG: u32 = 16;

/// How far the outline and the section reach past the part, in the blend's reach.
const PAST: f64 = 0.125;

/// One edge's blend that ends on walls.
#[derive(Debug, Clone)]
pub struct EndsOnWalls {
    /// The blend's section, at the start of its sweep.
    pub section: RunOut,
    /// The edge's unit direction, along which the section is swept.
    pub along: Vec3,
    /// How far it is swept.
    pub length: f64,
    /// The outline between the walls, above the face they stand on, each piece's end the next
    /// one's start.
    pub outline: Vec<WallPiece>,
    /// Into the part from that face: the direction the outline is swept in.
    pub down: Vec3,
    /// How far it is swept.
    pub depth: f64,
    /// How many faces the part taken off has: one on each face of the edge, the blend's, one on
    /// each wall within the band, and one on each other face that cuts it at the edge's ends.
    pub faces: usize,
}

/// The foot of the walls at one end of the edge.
struct Foot {
    /// Its edges from the edge's end into the face, each with whether it is run backwards.
    edges: Vec<(EdgeId, bool)>,
    /// Where it leaves the band.
    end: Point3,
    /// How far along the edge it reaches back and on.
    span: [f64; 2],
    /// Whether a wall stands up from the face there.
    stands: bool,
    /// How many faces beside the walls cut the blend at the edge's end ([`corner_faces`]).
    corner: usize,
}

/// The foot at `v` on face `i` of `w`: the face's edges from there, each under a wall ruled square
/// to the face, until they are farther than `reach` from the edge. `None` where there is none,
/// where one ends within `zone` of the band's side, which would leave a sliver, and where one turns
/// back along the edge, inside the wall ahead of it carried on: past a wall that narrows the face
/// so, the blend is the executives' to build as if the face went on, or to refuse (#27668).
fn foot(
    k: &Kernel,
    b: &mut Brep,
    w: &StraightWedge,
    i: usize,
    v: VertexId,
    [reach, zone]: [f64; 2],
) -> Result<Option<Foot>> {
    let (Some(&face), Some(&up), Some(&into)) = (w.faces.get(i), w.normals.get(i), w.into.get(i))
    else {
        return Ok(None);
    };
    let boundary = face_edges(b, face)?;
    let mut found = Foot {
        edges: Vec::new(),
        end: w.start,
        span: [f64::INFINITY, f64::NEG_INFINITY],
        stands: false,
        corner: 0,
    };
    let outward = if w.vertices.first() == Some(&v) {
        -1.0
    } else {
        1.0
    };
    // the wall ahead: its last point and one just before, each along the edge and into the face
    let mut ahead: Option<[[f64; 2]; 2]> = None;
    let (mut at, mut last) = (v, w.edge);
    for _ in 0..boundary.len() {
        k.check_cancelled("blend::ends_on_walls::plan")?;
        let mut next = None;
        for &e in &boundary {
            if e == last {
                continue;
            }
            let (Some(s), Some(t)) = edge::start_end_vertices(b, e)? else {
                continue;
            };
            let step = match (s == at, t == at) {
                (true, false) => (e, false, t),
                (false, true) => (e, true, s),
                (false, false) => continue,
                (true, true) => return Ok(None),
            };
            if next.replace(step).is_some() {
                return Ok(None);
            }
        }
        let Some((e, backwards, on)) = next else {
            return Ok(None);
        };
        let mut depth = 0.0;
        let mut ends = [[0.0; 2]; 2];
        for j in 0..=READ_ALONG {
            let part = f64::from(j) / f64::from(READ_ALONG);
            let p = edge_point(k, b, e, if backwards { 1.0 - part } else { part })?;
            let along = (p - w.start).dot(w.along);
            depth = (p - w.start).dot(into);
            // (the foot runs into the face, and never back over the edge)
            if depth < -zone || (j > 0 && depth <= zone) {
                return Ok(None);
            }
            if let Some([[a0, d0], [a1, d1]]) = ahead {
                // (the wall ahead runs into the face at its end, or it is no wall of a foot)
                let run = d1 - d0;
                let past = outward * (along - a1);
                let inside = past * run < outward * (a1 - a0) * (depth - d1) - zone * run;
                if run <= 0.0 || (inside && past < -zone) {
                    return Ok(None);
                }
            }
            ends = [ends[1], [along, depth]];
            let [low, high] = found.span;
            found.span = [low.min(along), high.max(along)];
            found.end = p;
        }
        let mut walls = edge::faces(b, e, None)?;
        walls.retain(|&f| f != face);
        let &[wall] = walls.as_slice() else {
            return Ok(None);
        };
        if wall_of(k, b, wall, up)?.is_none() {
            return Ok(None);
        }
        found.stands |= is_concave_edge(k, b, e)?;
        found.edges.push((e, backwards));
        if (depth - reach).abs() <= zone {
            return Ok(None);
        }
        if depth > reach {
            found.corner = corner_faces(k, b, w, i, v, &found, [reach, zone])?;
            return Ok(Some(found));
        }
        ahead = Some(ends);
        (at, last) = (on, e);
    }
    Ok(None)
}

/// How many faces other than `foot`'s first wall cut the blend at the edge's end `v`: one where
/// the boundary of the edge's other face leaves `v` under another face than that wall, and runs
/// on the blend's side of the wall until it is out of the band. None where the two faces end on
/// the same wall, where the wall is not flat, and where that boundary runs past the wall, ends
/// within the band or keeps within `zone` of the wall: the blend's pieces are then counted
/// without it, and one that has more is not taken.
fn corner_faces(
    k: &Kernel,
    b: &mut Brep,
    w: &StraightWedge,
    i: usize,
    v: VertexId,
    foot: &Foot,
    [reach, zone]: [f64; 2],
) -> Result<usize> {
    let (Some(&face), Some(&up), Some(&(first, backwards))) =
        (w.faces.get(i), w.normals.get(i), foot.edges.first())
    else {
        return Ok(0);
    };
    let (Some(&other), Some(&into)) = (w.faces.get(1 - i.min(1)), w.into.get(1 - i.min(1))) else {
        return Ok(0);
    };
    let mut walls = edge::faces(b, first, None)?;
    walls.retain(|&f| f != face);
    let &[wall] = walls.as_slice() else {
        return Ok(0);
    };
    if !matches!(wall_of(k, b, wall, up)?, Some(Wall::Plane)) {
        return Ok(0);
    }
    let mut next = Vec::new();
    for e in face_edges(b, other)? {
        let (s, t) = edge::start_end_vertices(b, e)?;
        if e != w.edge && (s == Some(v)) != (t == Some(v)) {
            next.push((e, t == Some(v)));
        }
    }
    let &[(e, turned)] = next.as_slice() else {
        return Ok(0);
    };
    if edge::faces(b, e, None)?.contains(&wall) {
        return Ok(0);
    }
    // the wall's normal, towards the blend
    let start = edge_point(k, b, first, if backwards { 1.0 } else { 0.0 })?;
    let end = edge_point(k, b, first, if backwards { 0.0 } else { 1.0 })?;
    let side = (end - start).cross(up);
    let length = side.length();
    if length.is_nan() || length <= zone {
        return Ok(0);
    }
    let inward = if w.vertices.first() == Some(&v) {
        w.along
    } else {
        w.along * -1.0
    };
    let side = side
        / if side.dot(inward) < 0.0 {
            -length
        } else {
            length
        };
    for j in 1..=READ_ALONG {
        let part = f64::from(j) / f64::from(READ_ALONG);
        let p = edge_point(k, b, e, if turned { 1.0 - part } else { part })?;
        let ahead = (p - start).dot(side);
        if ahead < -zone {
            return Ok(0);
        }
        if (p - start).dot(into) > reach + zone {
            return Ok(usize::from(ahead > zone));
        }
    }
    Ok(0)
}

/// The pieces of `foot`'s edges on the face of outward normal `up`, from the edge into the face,
/// or back out of it.
fn pieces(
    k: &Kernel,
    b: &Brep,
    face: FaceId,
    up: Vec3,
    foot: &Foot,
    back: bool,
) -> Result<Option<Vec<WallPiece>>> {
    let mut out = Vec::new();
    for &(e, backwards) in &foot.edges {
        let mut walls = edge::faces(b, e, None)?;
        walls.retain(|&f| f != face);
        let Some(&wall) = walls.first() else {
            return Ok(None);
        };
        let Some(kind) = wall_of(k, b, wall, up)? else {
            return Ok(None);
        };
        let Some(p) = piece(k, b, e, backwards != back, kind, up)? else {
            return Ok(None);
        };
        out.push(p);
    }
    if back {
        out.reverse();
    }
    Ok(Some(out))
}

/// The blend of `w` with section `section` between the feet on its face `i`; `None` where the
/// walls there are not as [`plan`] takes them.
fn between_feet(
    k: &Kernel,
    b: &mut Brep,
    w: &StraightWedge,
    section: &RunOut,
    i: usize,
    zone: f64,
) -> Result<Option<EndsOnWalls>> {
    let (Some(&face), Some(&up), Some(&into)) = (w.faces.get(i), w.normals.get(i), w.into.get(i))
    else {
        return Ok(None);
    };
    let [first, last] = w.vertices;
    let within = [section.reach, zone];
    let Some(first) = foot(k, b, w, i, first, within)? else {
        return Ok(None);
    };
    let Some(last) = foot(k, b, w, i, last, within)? else {
        return Ok(None);
    };
    let ([low, near], [far, high]) = (first.span, last.span);
    // (a plain end is the executives' to settle, and so is a foot of one wall both faces end on)
    let turns = |f: &Foot| f.stands && f.edges.len() + f.corner > 1;
    if !(turns(&first) || turns(&last)) || near + zone >= far {
        return Ok(None);
    }
    let (Some(there), Some(back)) = (
        pieces(k, b, face, up, &last, false)?,
        pieces(k, b, face, up, &first, true)?,
    ) else {
        return Ok(None);
    };
    let past = PAST * section.reach;
    // (behind the edge there is material where the faces make more than a right angle: there too
    // the blend ends on the walls, carried on that way)
    let behind = match w.into.get(1 - i.min(1)) {
        Some(&other) => section.reach * (-into.dot(other)).max(0.0),
        None => return Ok(None),
    };
    let on_behind = |wall: Option<&WallPiece>, backwards: bool| match wall {
        Some(&WallPiece::Line { a, b }) if behind > zone => {
            let run = if backwards { a - b } else { b - a };
            let deep = run.dot(into);
            (deep > zone).then(|| run * (-(behind + past) / deep))
        }
        _ => Some(into * -(behind + past)),
    };
    let (Some(from), Some(to)) = (
        on_behind(back.last(), true),
        on_behind(there.first(), false),
    ) else {
        return Ok(None);
    };
    let (from, to) = (w.start + from, w.end + to);
    let (from_along, to_along) = ((from - w.start).dot(w.along), (to - w.start).dot(w.along));
    if from_along + zone >= to_along {
        return Ok(None);
    }
    let (low, high) = (low.min(from_along), high.max(to_along));
    let line = |a: Point3, z: Point3| WallPiece::Line { a, b: z };
    let over = up * past;
    let mut outline = vec![line(from, to), line(to, w.end)];
    let faces = 3 + there.len() + back.len() + first.corner + last.corner;
    outline.extend(there);
    outline.push(line(last.end, first.end));
    outline.extend(back);
    outline.push(line(w.start, from));
    let mut section = *section;
    section.origin += w.along * (low - past);
    Ok(Some(EndsOnWalls {
        section,
        along: w.along,
        length: high - low + 2.0 * past,
        outline: outline.into_iter().map(|p| moved(p, over)).collect(),
        down: up * -1.0,
        depth: section.reach + 2.0 * past,
        faces,
    }))
}

/// The blend of `kind` and size `each` of each of the convex `edges`: straight between flat faces,
/// with walls square to one of its faces at both ends, at one of them one that stands up from the
/// face and more than one wall within the band, or another face that cuts the blend there
/// ([`corner_faces`]). `None` for any other edges, and for more than
/// one (their blends could meet).
///
/// # Errors
/// The kernel's errors reading the edges and their faces, and a cancel.
pub fn plan(
    k: &Kernel,
    b: &mut Brep,
    edges: &[EdgeId],
    kind: RunOutKind,
    each: &[f64],
) -> Result<Option<EndsOnWalls>> {
    let (&[e], &[size]) = (edges, each) else {
        return Ok(None);
    };
    let box_size = calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?
        .size()
        .length();
    if !(box_size > 0.0 && box_size.is_finite()) {
        return Ok(None);
    }
    let tolerance = (box_size * 1e-9).max(1e-9);
    let zone = brep_zone_tol_3d(k, b, SmallTopoType::default()).max(tolerance);
    let Some(w) = flat_wedge(k, b, e, tolerance)? else {
        return Ok(None);
    };
    if w.concave {
        return Ok(None);
    }
    let Some(section) = one(&w, kind, size, box_size, tolerance) else {
        return Ok(None);
    };
    if section.reach <= zone {
        return Ok(None);
    }
    for i in 0..w.faces.len() {
        if let Some(planned) = between_feet(k, b, &w, &section, i, zone)? {
            return Ok(Some(planned));
        }
    }
    Ok(None)
}
