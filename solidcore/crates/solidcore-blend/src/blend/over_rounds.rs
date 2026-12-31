//! The plan of a round on the upright edge of a corner that runs on over a smaller round at the
//! edge's end: two walls that meet in a straight edge, each rounded over into the same flat top,
//! the edge going on as the arris where the two small rounds meet. A ball larger than the small
//! rounds does not fit into the arris, so the rolling ball refuses there. What is meant is the
//! corner as it is made in the other order, the upright edge rounded first and the small round
//! run on round it: every level of the small round has the corner rounded at the large radius
//! less the round's inset there. That is a cylinder about the large round's axis along the walls
//! and a ring about the same axis, with the small round's radius for its tube, along the arris.
//!
//! Not upstream (solidcore's). A small round that is itself a fillet is blended again after the
//! large one from its record; this is for the shapes that have none, a wall drawn with its
//! rounded top and extruded, an imported part.
//!
//! The plan lays out the solid that lies between the corner and those two surfaces
//! ([`OverRounds::section`], turned about the axis from one wall's normal to the other's) for an
//! application that takes it off the part. The two surfaces touch the walls, the small rounds and
//! the top along the section's ends, so nothing else of the part may be in that solid
//! ([`OverRounds::holds_only_its_corner`]).
//!
//! Deviations: none. No recursion.

use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::blend::rim_round::{recognised_side as side, Side};
use crate::error::Result;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

/// The most two unit directions may differ by to be taken as one.
const SAME_DIRECTION: f64 = 1e-9;

/// The walls' normals turn at least and at most this far from one to the other, as a cosine: an
/// edge that is nearly flat has no corner to round, and a nearly closed one reaches far out.
const TURNS: [f64; 2] = [-0.95, 0.9999];

/// One end of the upright edge.
#[derive(Clone, Copy, Debug)]
struct Cap {
    /// Where the edge ends, along the axis.
    at: f64,
    /// The small rounds there (`None` for an edge that ends on a flat face square to it).
    small: Option<[(Point3, Vec3); 2]>,
    /// The small rounds' radius, 0 without them.
    radius: f64,
}

/// A corner's upright edge, rounded over the small rounds at its ends.
#[derive(Clone, Copy, Debug)]
pub struct OverRounds {
    /// The point of the large round's axis level with the edge's middle.
    pub centre: Point3,
    /// The axis, about which the first wall's normal turns right-handed to the second's.
    pub axis: Vec3,
    /// The first wall's normal, out of the material.
    pub first: Vec3,
    /// The angle between the walls' normals.
    pub angle: f64,
    /// The large radius.
    pub radius: f64,
    /// A point and the outward normal of each wall.
    walls: [(Point3, Vec3); 2],
    /// The edge's ends, against the axis and along it.
    caps: [Cap; 2],
    zone: f64,
}

/// A piece of the outline [`OverRounds::section`] gives.
#[derive(Clone, Copy, Debug)]
pub enum Piece {
    /// A straight one, between two points.
    Line(Point3, Point3),
    /// A quarter circle about a centre from the first direction to the second, square to it,
    /// counter-clockwise about the normal.
    Quarter {
        /// The centre.
        centre: Point3,
        /// The normal the circle turns about.
        normal: Vec3,
        /// The direction it starts in.
        from: Vec3,
        /// Its radius.
        radius: f64,
    },
}

fn same(a: Vec3, b: Vec3) -> bool {
    (a - b).length() <= SAME_DIRECTION
}

/// Of the faces at `v`, whether one is flat, square to `out`, at the height `at` of `v` along it.
fn ends_flat(k: &Kernel, b: &Brep, v: VertexId, out: Vec3) -> Result<bool> {
    for f in vertex::faces(b, v)? {
        if matches!(side(k, b, f)?, Some(Side::Plane(_, normal)) if same(normal, out)) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The corner the edges `picked` of `b` round at `radius`: one straight convex edge between two
/// flat walls, and at one end of it or both the arris of two round faces of one smaller radius
/// that touch the walls and a flat face square to the edge. `None` for any other edges.
///
/// # Errors
/// The kernel's errors reading the edges and their faces.
pub fn plan(
    k: &Kernel,
    b: &mut Brep,
    picked: &[EdgeId],
    radius: f64,
) -> Result<Option<OverRounds>> {
    if !(2..=3).contains(&picked.len()) || !(radius.is_finite() && radius > 0.0) {
        return Ok(None);
    }
    let zone = b.tolerance();
    let mut upright = None;
    let mut arrises = Vec::new();
    for &e in picked {
        if is_concave_edge(k, b, e)? {
            return Ok(None);
        }
        let faces = edge::faces(b, e, None)?;
        let &[f, g] = faces.as_slice() else {
            return Ok(None);
        };
        match (side(k, b, f)?, side(k, b, g)?) {
            (Some(Side::Plane(p, n)), Some(Side::Plane(q, m))) => {
                if upright.replace((e, [(p, n), (q, m)])).is_some() {
                    return Ok(None);
                }
            }
            (
                Some(Side::Wall(p, along, r, false)),
                Some(Side::Wall(q, other_along, other_r, false)),
            ) if (r - other_r).abs() <= zone && r + zone < radius => {
                arrises.push((e, [(p, along), (q, other_along)], r));
            }
            _ => return Ok(None),
        }
    }
    let Some((e, walls)) = upright else {
        return Ok(None);
    };
    let [(p, n), (q, m)] = walls;
    let cos = n.dot(m);
    let [least, most] = TURNS;
    if !(least < cos && cos < most) {
        return Ok(None);
    }
    let Ok(axis) = n.cross(m).unitize() else {
        return Ok(None);
    };
    let (Some(start), Some(end)) = edge::start_end_vertices(b, e)? else {
        return Ok(None);
    };
    let (from, to) = (vertex::point(b, start)?, vertex::point(b, end)?);
    let middle = (from + to) * 0.5;
    let height = |x: Point3| (x - middle).dot(axis);
    let ends = if height(from) < height(to) {
        [start, end]
    } else {
        [end, start]
    };
    let mut caps = [Cap {
        at: 0.0,
        small: None,
        radius: 0.0,
    }; 2];
    for ((cap, v), up) in caps.iter_mut().zip(ends).zip([-1.0, 1.0]) {
        cap.at = height(vertex::point(b, v)?);
        let mut top = v;
        for &(arris, small, r) in &arrises {
            let (Some(a), Some(z)) = edge::start_end_vertices(b, arris)? else {
                return Ok(None);
            };
            let far = if a == v {
                z
            } else if z == v {
                a
            } else {
                continue;
            };
            let small = {
                let [one, other] = small;
                let on = |(p, n): (Point3, Vec3), (c, along): (Point3, Vec3)| {
                    along.dot(axis).abs() <= SAME_DIRECTION
                        && along.dot(n).abs() <= SAME_DIRECTION
                        && ((c - p).dot(n) + r).abs() <= zone
                        && (height(c) - cap.at).abs() <= zone
                };
                if on((p, n), one) && on((q, m), other) {
                    [one, other]
                } else if on((p, n), other) && on((q, m), one) {
                    [other, one]
                } else {
                    return Ok(None);
                }
            };
            // the whole quarter, to the flat top the two small rounds touch
            if (height(vertex::point(b, far)?) - cap.at - up * r).abs() > zone {
                return Ok(None);
            }
            (cap.small, cap.radius, top) = (Some(small), r, far);
        }
        if !ends_flat(k, b, top, axis * up)? {
            return Ok(None);
        }
    }
    if caps.iter().filter(|c| c.small.is_some()).count() != arrises.len() {
        return Ok(None);
    }
    Ok(Some(OverRounds {
        centre: middle - (n + m) * (radius / (1.0 + cos)),
        axis,
        first: n,
        angle: det::atan2(n.cross(m).length(), cos),
        radius,
        walls,
        caps,
        zone,
    }))
}

impl OverRounds {
    /// How far the solid taken off stands out past the part.
    fn past(&self) -> f64 {
        0.125 * self.radius
    }

    /// The outline, in the half plane through the axis and the first wall's normal, of what is
    /// taken off: from the round and the rings out past the corner, and past both ends.
    #[must_use]
    pub fn section(&self) -> Vec<Piece> {
        let at = |out: f64, up: f64| self.centre + self.first * out + self.axis * up;
        let half = det::cos(0.5 * self.angle);
        let outer = self.radius / half + self.past();
        let [low, high] = self.caps;
        let (bottom, top) = (
            low.at - low.radius - self.past(),
            high.at + high.radius + self.past(),
        );
        // about which the axis turns to the outward direction, as the outline runs
        let normal = self.axis.cross(self.first);
        let mut outline = Vec::new();
        let mut line = |a: Point3, z: Point3| outline.push(Piece::Line(a, z));
        line(at(self.radius - low.radius, bottom), at(outer, bottom));
        line(at(outer, bottom), at(outer, top));
        line(at(outer, top), at(self.radius - high.radius, top));
        line(
            at(self.radius - high.radius, top),
            at(self.radius - high.radius, high.at + high.radius),
        );
        if high.radius > 0.0 {
            outline.push(Piece::Quarter {
                centre: at(self.radius - high.radius, high.at),
                normal,
                from: self.axis,
                radius: high.radius,
            });
        }
        outline.push(Piece::Line(
            at(self.radius, high.at),
            at(self.radius, low.at),
        ));
        if low.radius > 0.0 {
            outline.push(Piece::Quarter {
                centre: at(self.radius - low.radius, low.at),
                normal,
                from: self.first,
                radius: low.radius,
            });
        }
        outline.push(Piece::Line(
            at(self.radius - low.radius, low.at - low.radius),
            at(self.radius - low.radius, bottom),
        ));
        outline
    }

    /// Whether face `f` of `b` is one the round makes: on its cylinder or one of its rings (the
    /// only curved faces of the solid taken off and of the part's corner that turn about its axis
    /// and are no small round).
    ///
    /// # Errors
    /// The kernel's errors reading the face.
    pub fn made(&self, k: &Kernel, b: &Brep, f: FaceId) -> Result<bool> {
        Ok(match side(k, b, f)? {
            Some(Side::Wall(origin, along, radius, _)) => {
                along.cross(self.axis).length() <= SAME_DIRECTION
                    && (origin - self.centre).cross(self.axis).length() <= self.zone
                    && (radius - self.radius).abs() <= self.zone
            }
            Some(Side::Plane(..)) => false,
            Some(Side::Ring(centre, along)) => {
                along.cross(self.axis).length() <= SAME_DIRECTION
                    && (centre - self.centre).cross(self.axis).length() <= self.zone
            }
            None => false,
        })
    }

    /// Whether every face of `within`, what the part has of the solid taken off, is one the round
    /// makes or lies on the corner's own walls, small rounds and flat ends. Another face is one of
    /// something else in the round's way, a hole or a wall too narrow for the round.
    ///
    /// # Errors
    /// The kernel's errors reading the faces.
    pub fn holds_only_its_corner(&self, k: &Kernel, within: &Brep) -> Result<bool> {
        for &f in within.face_list() {
            if self.made(k, within, f)? {
                continue;
            }
            let own = match side(k, within, f)? {
                Some(Side::Plane(p, n)) => {
                    let wall = self
                        .walls
                        .iter()
                        .any(|&(q, m)| same(n, m) && (p - q).dot(m).abs() <= self.zone);
                    let end = self.caps.iter().zip([-1.0, 1.0]).any(|(cap, up)| {
                        let end = cap.at + up * cap.radius;
                        same(n, self.axis * up)
                            && ((p - self.centre).dot(self.axis) - end).abs() <= self.zone
                    });
                    wall || end
                }
                Some(Side::Wall(p, along, radius, false)) => self.caps.iter().any(|cap| {
                    (cap.radius - radius).abs() <= self.zone
                        && cap.small.iter().flatten().any(|&(q, other)| {
                            along.cross(other).length() <= SAME_DIRECTION
                                && (p - q).cross(other).length() <= self.zone
                        })
                }),
                _ => false,
            };
            if !own {
                return Ok(false);
            }
        }
        Ok(true)
    }
}
