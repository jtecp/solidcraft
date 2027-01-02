//! A convex round whose end on a flat face runs along a narrow round beside that face: the part
//! carried on past the flat face, rounded, and cut back to it.
//!
//! Not upstream (solidcore's). A convex round along the edge where a wall meets a slanted face
//! ends on a flat end face. Just before that end the wall can run on, across smooth edges, into
//! the faces beyond (a narrow round, then a flat): near the end the ball then leaves the wall
//! and rolls on those, while the edge it blends still lies on the wall. Its contacts with the two
//! sides are not level: with the slanted face leaning on the end face, one contact passes the end
//! face before the other, so the section where the ball crosses a smooth edge can cross the end
//! face. The executive ends each piece of a round on its own and has no end across two pieces.
//!
//! The end face only cuts the round off, so the round is the one on the part carried on past it.
//! [`plan`] decides where that applies and measures the solid to add, in the terms of
//! [`crate::blend::past_opening`], whose steps then build it: a column standing on the end face
//! ([`PastOpening::profile`]: along the wall and the faces beyond it, back along the slanted
//! face's side), within the slanted face's material ([`PastOpening::supports`]), so all the
//! round's faces run on past the end; the round on that part; and the column taken away again.
//!
//! The wall and the faces beyond it are planes and cylinders ruled square to the end face, read
//! from the surfaces exactly, and the slanted face is a plane, so what is added carries each face
//! on exactly.

use crate::blend::fill_past_rim::{exact_ruling, frame_square_to, piece, seen, Piece, Ruling};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::blend::past_opening::{support, PastOpening, FIND};
use crate::math::det;
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::topology::face::p4::edges as face_edges;
use crate::topology::{edge, vertex, EdgeId, FaceId, VertexId};
use crate::{Brep, Kernel, Point3, Result, SolidError};

const OP: &str = "blend::past_flat_end::plan";

/// The least sine of the angle the slanted face leans from square to the end face: below it the
/// ball's two contacts are level, and the round ends as on any flat face.
const LEAN: f64 = 1e-3;

/// How far past the round's own end the part is carried on, in radii: the end made there stands
/// clear of the one asked for. Where the round does not build on the part carried on by the
/// first, the application takes the next: the added end is only where the round is cut off
/// again, so any of them gives the same round.
pub const PAST: [f64; 2] = [0.6, 0.85];

/// The room the added faces leave past the ball's last contact with them, in radii.
const ROOM: f64 = 0.1;

/// How far back along the slanted face the part is carried on, in radii: past the ball's contact
/// with that face.
const WIDE: f64 = 3.0;

/// The sine between two sides' directions below which they run on smoothly into each other: the
/// ends of a round's arc are its vertices, each off the tangent point by up to its tolerance.
const SMOOTH: f64 = 1e-3;

/// The most faces the wall is followed over.
const FACES: usize = 16;

fn invalid(why: &'static str) -> SolidError {
    SolidError::invalid_input(OP, why)
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn along(p: [f64; 2], d: [f64; 2], by: f64) -> [f64; 2] {
    [p[0] + d[0] * by, p[1] + d[1] * by]
}

/// `v` at unit length; `None` for one of no length.
fn unit(v: [f64; 2]) -> Option<[f64; 2]> {
    let l = det::hypot(v[0], v[1]);
    (l > 0.0 && l.is_finite()).then(|| [v[0] / l, v[1] / l])
}

/// The unit directions a piece leaves its start and reaches its end in.
fn directions(piece: &Piece) -> Option<[[f64; 2]; 2]> {
    match *piece {
        Piece::Line { a, b } => unit([b[0] - a[0], b[1] - a[1]]).map(|d| [d, d]),
        Piece::Arc { start, sweep, .. } => {
            let turn = sweep.signum();
            let at = |t: f64| [-det::sin(t) * turn, det::cos(t) * turn];
            Some([at(start), at(start + sweep)])
        }
    }
}

/// A round's end on a flat face, seen along that face's outward normal: the slanted face and the
/// side the wall lies on.
struct End {
    /// The slanted face's unit outward normal: its part in the frame and along the direction.
    lean: [f64; 2],
    /// Its part along the direction the end face faces.
    rise: f64,
    /// 1 where the material lies left of the wall's pieces, walked away from the end, else -1.
    left: f64,
    radius: f64,
}

impl End {
    /// How far past the end face the ball's centre is where it touches the slanted face and the
    /// wall's side at `p`, which runs in the direction `d` there (the end is the frame's origin).
    fn level(&self, p: [f64; 2], d: [f64; 2]) -> f64 {
        let inward = [-d[1] * self.left, d[0] * self.left];
        let centre = along(p, inward, self.radius);
        (-self.radius - dot(self.lean, centre)) / self.rise
    }
}

/// The edge of `face` at `v` other than `but`; `None` unless there is just one.
fn next_edge(b: &mut Brep, face: FaceId, v: VertexId, but: EdgeId) -> Result<Option<EdgeId>> {
    let mut found = None;
    for e in face_edges(b, face, None, false, None)? {
        let at = edge::start_vertex(b, e)? == Some(v) || edge::end_vertex(b, e)? == Some(v);
        if e == but || !at {
            continue;
        }
        if found.is_some_and(|f| f != e) {
            return Ok(None);
        }
        found = Some(e);
    }
    Ok(found)
}

/// The face beside `e` other than `f`.
fn beside(b: &Brep, e: EdgeId, f: FaceId) -> Result<Option<FaceId>> {
    Ok(match *edge::faces(b, e, None)?.as_slice() {
        [x, y] if x == f && y != f => Some(y),
        [x, y] if y == f && x != f => Some(x),
        _ => None,
    })
}

/// The end of `e` other than `v`.
fn far_end(b: &Brep, e: EdgeId, v: VertexId) -> Result<Option<VertexId>> {
    Ok(match (edge::start_vertex(b, e)?, edge::end_vertex(b, e)?) {
        (Some(s), Some(t)) if s == v && t != v => Some(t),
        (Some(s), Some(t)) if t == v && s != v => Some(s),
        _ => None,
    })
}

/// The plan of one end `v` of the round along `e` (the module docs). `None` where it does not
/// apply.
fn plan_at(
    k: &Kernel,
    b: &mut Brep,
    (e, v): (EdgeId, VertexId),
    (radius, past): (f64, f64),
    tol: f64,
    near: f64,
) -> Result<Option<PastOpening>> {
    let &[s0, s1] = edge::faces(b, e, None)?.as_slice() else {
        return Ok(None);
    };
    let around = vertex::faces(b, v)?;
    let &[flat] = around
        .iter()
        .copied()
        .filter(|f| *f != s0 && *f != s1)
        .collect::<Vec<_>>()
        .as_slice()
    else {
        return Ok(None);
    };
    if around.len() != 3 || vertex::edges(b, v, None)?.len() != 3 {
        return Ok(None);
    }
    let (Some(Ruling::Plane { normal, .. }), Some(far)) =
        (exact_ruling(k, b, flat)?, far_end(b, e, v)?)
    else {
        return Ok(None);
    };
    let end = vertex::point(b, v)?;
    let d = if normal.dot(vertex::point(b, far)? - end) > 0.0 {
        normal * -1.0
    } else {
        normal
    };
    let (Some(r0), Some(r1)) = (exact_ruling(k, b, s0)?, exact_ruling(k, b, s1)?) else {
        return Ok(None);
    };
    let (wall, wall_ruling, slant, slant_ruling) = match (r0.holds(d), r1.holds(d)) {
        (true, false) => (s0, r0, s1, r1),
        (false, true) => (s1, r1, s0, r0),
        _ => return Ok(None),
    };
    let Ruling::Plane { normal: lean, .. } = slant_ruling else {
        return Ok(None);
    };
    let (mut first, mut back) = (None, None);
    for x in vertex::edges(b, v, None)? {
        let faces = edge::faces(b, x, None)?;
        if faces.contains(&flat) && faces.contains(&wall) {
            first = Some(x);
        } else if faces.contains(&flat) && faces.contains(&slant) {
            back = Some(x);
        }
    }
    let (Some(first), Some(back)) = (first, back) else {
        return Ok(None);
    };
    if is_concave_edge(k, b, first)? || is_concave_edge(k, b, back)? {
        return Ok(None);
    }
    let frame = frame_square_to(end, d)?;
    let Some(back_end) = far_end(b, back, v)? else {
        return Ok(None);
    };
    let foot = seen(&frame, vertex::point(b, back_end)?);
    let Some(foot_way) = unit(foot) else {
        return Ok(None);
    };
    let oriented = |p: Piece| {
        let (a, z) = p.ends();
        if det::hypot(a[0], a[1]) <= det::hypot(z[0], z[1]) {
            p
        } else {
            p.reversed()
        }
    };
    let Some((p0, _)) = piece(k, b, first, flat, wall_ruling, &frame, tol)? else {
        return Ok(None);
    };
    let p0 = oriented(p0);
    let Some([start_way, mut way]) = directions(&p0) else {
        return Ok(None);
    };
    // the slanted face's outward normal looks away from the wall's side, which leaves it into
    // the material
    let mut lean = lean;
    let mut flat_lean = [lean.dot(frame[1]), lean.dot(frame[2])];
    if dot(flat_lean, start_way) > 0.0 {
        lean *= -1.0;
        flat_lean = [-flat_lean[0], -flat_lean[1]];
    }
    let rise = lean.dot(d);
    let turn = cross(start_way, foot_way);
    if rise.abs() <= LEAN || turn.abs() <= LEAN {
        return Ok(None);
    }
    let ball = End {
        lean: flat_lean,
        rise,
        left: turn.signum(),
        radius,
    };
    // the ball leaves the wall before its later contact passes the end face
    let (_, leaves) = p0.ends();
    if ball.level(leaves, way) + (radius * rise).min(0.0) >= 0.0 {
        return Ok(None);
    }
    // along the faces beyond the wall, to the one the ball is on at the end face
    let sense = rise.signum();
    let mut profile = vec![p0];
    let (mut at_edge, mut at) = (first, far_end(b, first, v)?);
    let mut seam = leaves;
    let mut there = false;
    for _ in 0..FACES {
        let Some(w) = at else { break };
        let Some(next) = next_edge(b, flat, w, at_edge)? else {
            break;
        };
        let Some(face) = beside(b, next, flat)? else {
            break;
        };
        let Some(ruling) = exact_ruling(k, b, face)?.filter(|r| r.holds(d)) else {
            break;
        };
        let Some((p, allow)) = piece(k, b, next, flat, ruling, &frame, tol)? else {
            break;
        };
        let Some(from) = profile.last().map(|p| p.ends().1) else {
            break;
        };
        let gap = |q: [f64; 2]| det::hypot(q[0] - from[0], q[1] - from[1]);
        let p = if gap(p.ends().0) <= gap(p.ends().1) {
            p
        } else {
            p.reversed()
        };
        let Some([leaving, arriving]) = directions(&p) else {
            break;
        };
        if gap(p.ends().0) > 2.0 * allow
            || cross(way, leaving).abs() > SMOOTH
            || dot(way, leaving) <= 0.0
        {
            break;
        }
        // (the ends are the vertices, so the sides carry the part's own edges on)
        seam = from;
        way = arriving;
        profile.push(p);
        if sense * ball.level(p.ends().1, arriving) >= 0.0 {
            there = true;
            break;
        }
        (at_edge, at) = (next, far_end(b, next, w)?);
    }
    if !there {
        return Ok(None);
    }
    // what is added past the end face is only the faces carried on, so the last of them runs on
    // as far as it takes: a flat in its plane, a round into the flat tangent to it
    let (from, beyond_round) = match profile.last() {
        Some(Piece::Line { a, .. }) => (*a, false),
        Some(p @ Piece::Arc { .. }) => (p.ends().1, true),
        None => return Ok(None),
    };
    if beyond_round {
        seam = from;
    }
    // where the slanted face rises past the end face the round's edge runs on over the smooth
    // edges too, and the part goes on until it has; where it falls away the edge stays on the
    // wall
    let apart = radius * rise.abs();
    let past = apart + past * radius;
    let height = if sense > 0.0 {
        past + (-dot(flat_lean, seam) / rise).max(0.0)
    } else {
        past
    };
    let goal = ROOM * radius + if sense > 0.0 { height } else { 0.0 };
    let gains = -dot(flat_lean, way) / rise.abs();
    if gains <= LEAN {
        return Ok(None);
    }
    let run = (goal - sense * ball.level(from, way)) / gains;
    if run <= near {
        return Ok(None);
    }
    let top = along(from, way, run);
    if !beyond_round {
        profile.pop();
    }
    profile.push(Piece::Line { a: from, b: top });
    // where the slanted face falls away past the end face, the wall runs on with it, past that
    // face by the room, which its material then bounds
    let low = if sense < 0.0 {
        let Some(&Piece::Line { b: z, .. }) = profile.first() else {
            return Ok(None);
        };
        let by = rise * height / -dot(flat_lean, start_way) - ROOM * radius;
        let low = along([0.0; 2], start_way, by);
        if let Some(p) = profile.first_mut() {
            *p = Piece::Line { a: low, b: z };
        }
        low
    } else {
        [0.0; 2]
    };
    // back along the slanted face: clear of the end of another round on its other side at the
    // end face, wider where the ball is when the part ends
    let wide = WIDE * radius;
    let corner = along(low, foot_way, wide.min(0.5 * det::hypot(foot[0], foot[1])));
    let top_corner = along(top, foot_way, wide);
    // every side leads away from the slanted face, so the profile does not cross itself
    for p in &profile {
        let Some(ways) = directions(p) else {
            return Ok(None);
        };
        if ways.iter().any(|w| ball.left * cross(*w, foot_way) <= LEAN) {
            return Ok(None);
        }
    }
    profile.push(Piece::Line {
        a: top,
        b: top_corner,
    });
    profile.push(Piece::Line {
        a: top_corner,
        b: corner,
    });
    profile.push(Piece::Line { a: corner, b: low });
    if profile.iter().map(Piece::twice_area).sum::<f64>() < 0.0 {
        profile = profile.iter().rev().map(Piece::reversed).collect();
    }
    let place = |q: [f64; 2], h: f64| end + frame[1] * q[0] + frame[2] * q[1] + d * h;
    let corners: Vec<Point3> = [low, top, top_corner, corner]
        .iter()
        .flat_map(|q| [place(*q, 0.0), place(*q, height)])
        .collect();
    let reach = corners
        .iter()
        .map(|c| (*c - end).length())
        .fold(radius, f64::max)
        * 4.0;
    let Some(u) = edge::edgeuse_of_face(b, back, Some(slant))? else {
        return Ok(None);
    };
    let middle = b.edge(back)?.interval.evaluate(0.5);
    let Some(material) = support(k, b, slant, u, middle, &corners, reach)? else {
        return Ok(None);
    };
    let inside = [
        0.25 * (low[0] + top[0] + top_corner[0] + corner[0]),
        0.25 * (low[1] + top[1] + top_corner[1] + corner[1]),
    ];
    Ok(Some(PastOpening {
        wall: flat,
        floor: None,
        direction: d,
        frame,
        profile: vec![profile],
        levels: [0.0, height],
        floor_bound: None,
        supports: vec![material],
        lids: Vec::new(),
        end,
        beyond: place(inside, 0.5 * height),
        tolerance: near,
    }))
}

/// Where a convex round of `radius` along `edges` ends on a flat face past a smooth edge of its
/// wall, and is made on the part carried on past that face (`past` of [`PAST`]): one plan per such end, `None` where
/// there is none (the module docs).
///
/// # Errors
/// [`SolidError::InvalidInput`] for no edges or a radius not finite and positive; the kernel's
/// errors reading the faces, edges and surfaces.
pub fn plan(
    k: &Kernel,
    b: &mut Brep,
    edges: &[EdgeId],
    radius: f64,
    past: f64,
) -> Result<Option<Vec<PastOpening>>> {
    if edges.is_empty() {
        return Err(invalid("there is an edge"));
    }
    if !(radius.is_finite() && radius > 0.0) {
        return Err(invalid("the radius is finite and positive"));
    }
    let size = calculate_bounding_box(k, &mut *b, BoundingBoxOptions::default())?
        .size()
        .length();
    if !(size > 0.0 && size.is_finite()) {
        return Ok(None);
    }
    let tol = (size * crate::blend::fill_past_rim::SQUARE).max(1e-9);
    let mut ends: Vec<(VertexId, EdgeId, usize)> = Vec::new();
    for &e in edges {
        for v in [edge::start_vertex(b, e)?, edge::end_vertex(b, e)?]
            .into_iter()
            .flatten()
        {
            match ends.iter_mut().find(|(w, _, _)| *w == v) {
                Some((_, _, n)) => *n += 1,
                None => ends.push((v, e, 1)),
            }
        }
    }
    let mut plans = Vec::new();
    for (v, e, n) in ends {
        if n != 1 || is_concave_edge(k, b, e)? {
            continue;
        }
        plans.extend(plan_at(k, b, (e, v), (radius, past), tol, size * FIND)?);
    }
    Ok((!plans.is_empty()).then_some(plans))
}
