//! Not upstream: a chamfer or a round whose end crosses more than one wall of a rib standing on
//! one of its faces, which the executives end on one face and refuse. The kernel lays the blend
//! out ([`solidcore::blend::ends_on_walls`]: its section along the edge, and the outline between
//! the walls); this sweeps both and takes their common part off the part.

use solidcore::blend::ends_on_walls::{plan, EndsOnWalls};
use solidcore::blend::run_out::{RunOutKind, SectionPiece};
use solidcore::query::face::p1::point_on_face;

use super::round_into_wall::{a3, curve, swept};
use super::take_off::{mark_made, take_off};
use crate::body::{Body, Contract, FinishJudge};
use crate::boolean::boolean;
use crate::sweep::Curve;
use crate::{BooleanOp, Result};

/// What the blend `p` takes off, its own face marked.
///
/// # Errors
/// The kernel's errors from the sweeps and the boolean.
fn taken(p: &EndsOnWalls) -> Result<Option<Body>> {
    let section: Vec<Curve> = p
        .section
        .section_pieces()
        .into_iter()
        .map(|piece| match piece {
            SectionPiece::Line { start, end } => Curve::Line {
                start: a3(start),
                end: a3(end),
            },
            SectionPiece::Arc {
                centre,
                axis,
                reference,
                radius,
                start,
                end,
            } => Curve::Arc {
                center: a3(centre),
                axis: a3(axis),
                reference: a3(reference),
                radius,
                start,
                end,
            },
        })
        .collect();
    let blend = swept(&section, p.along, p.length)?;
    mark_made(&blend, |k, b, f| {
        Ok(point_on_face(k, b, f, p.section.face_point, p.section.tolerance)?.is_some())
    })?;
    let outline: Vec<Curve> = p.outline.iter().map(curve).collect();
    let between = swept(&outline, p.down, p.depth)?;
    boolean(blend, between, BooleanOp::Intersect)
}

/// The blend of `kind` and sizes `each` on `body`'s edges `edges` (through `order`, or the body's
/// own edge order), stopping on the walls at the edge's ends ([`plan`]). `None`, `body` untouched,
/// where it is no such blend or something else of the part is in its way; else as [`take_off`].
///
/// # Errors
/// As [`take_off`].
pub(super) fn blend_onto_walls(
    body: &Body,
    order: Option<&crate::Order>,
    edges: &[usize],
    (kind, each): (RunOutKind, &[f64]),
    contract: Contract,
    judge: Option<FinishJudge>,
) -> Result<Option<Vec<usize>>> {
    take_off(
        body,
        (order, edges),
        (contract, judge),
        |k, b, picked| plan(k, b, picked, kind, each),
        taken,
        |p, _, b| Ok(b.face_list().len() == p.faces),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blend::{blend, Blend, Corners};
    use crate::body::{make_box, make_cylinder};

    /// A 20 x 40 x 10 block with a 7 high rib ([`rib`]) on it, flush with its side at x = 0.
    fn part() -> Body {
        let block = make_box([0.0, 0.0, 0.0], [20.0, 40.0, 10.0]).unwrap();
        boolean(block, rib(), BooleanOp::Union).unwrap().unwrap()
    }

    /// The arc's centre and the slanted wall's end: the wall runs from (0, 15) along
    /// (4, 3)/5 for 1.5 to (1.2, 15.9), where the arc of radius 1 starts square to it, about
    /// (0.6, 16.7), and turns to (1.6, 16.7).
    const CENTRE: [f64; 2] = [0.6, 16.7];
    const CORNER: [f64; 2] = [1.2, 15.9];

    /// The rib from y = 15, where its foot is the slanted wall and the arc, to y = 30.
    fn rib() -> Body {
        let line = |[a, b]: [f64; 2], [c, d]: [f64; 2]| Curve::Line {
            start: [a, b, 10.0],
            end: [c, d, 10.0],
        };
        let [x, y] = CENTRE;
        let start = f64::atan2(CORNER[1] - y, CORNER[0] - x);
        let profile = [
            line([0.0, 15.0], CORNER),
            Curve::Arc {
                center: [x, y, 10.0],
                axis: [0.0, 0.0, 1.0],
                reference: [1.0, 0.0, 0.0],
                radius: 1.0,
                start,
                end: 0.0,
            },
            line([x + 1.0, y], [x + 1.0, 30.0]),
            line([x + 1.0, 30.0], [0.0, 30.0]),
            line([0.0, 30.0], [0.0, 15.0]),
        ];
        swept(&profile, solidcore::Vec3::new(0.0, 0.0, 1.0), 7.0).unwrap()
    }

    fn picked(body: &Body) -> Vec<usize> {
        crate::pick::edges(body, &[[0.0, 7.0, 10.0]], 1e-3)
            .unwrap()
            .unwrap()
    }

    /// Where the rib's foot is at `x`.
    fn foot(x: f64) -> f64 {
        if x <= CORNER[0] {
            15.0 + 0.75 * x
        } else {
            CENTRE[1] - (1.0 - (x - CENTRE[0]).powi(2)).sqrt()
        }
    }

    /// The blend's depth at x times the foot there, over the band, by Gauss's 5-point rule on
    /// 200 parts each side of the corner in
    /// the square root of x (the integrand is smooth in that, a round's depth starting as one).
    fn volume(reach: f64, depth: impl Fn(f64) -> f64) -> f64 {
        let nodes = [
            (0.0, 0.568_888_888_888_888_9),
            (0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
            (-0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
            (0.906_179_845_938_664, 0.236_926_885_056_189_1),
            (-0.906_179_845_938_664, 0.236_926_885_056_189_1),
        ];
        let part = |a: f64, z: f64| {
            let half = (z - a) / 400.0;
            (0..200)
                .flat_map(|i| {
                    let middle = a + half * f64::from(2 * i + 1);
                    nodes.map(|(t, w)| (middle + half * t, w * half))
                })
                .map(|(u, w)| 2.0 * u * w * depth(u * u) * foot(u * u))
                .sum::<f64>()
        };
        let corner = CORNER[0].sqrt();
        part(0.0, corner) + part(corner, reach.sqrt())
    }

    /// The blend stops on the slanted wall and on the arc past it: at every x it takes its own
    /// depth from the block's end to the rib's foot, by hand 1.5 - x for the chamfer and
    /// r - sqrt(r^2 - (r - x)^2) for the round.
    #[test]
    fn a_blend_ends_on_a_slanted_wall_and_the_arc_past_it() {
        for kind in [Blend::Chamfer, Blend::Round] {
            let body = part();
            let before = body.volume(1e-10).unwrap();
            let each = [1.5];
            let [size] = each;
            let edges = picked(&body);
            let made = blend_onto_walls(
                &body,
                None,
                &edges,
                match kind {
                    Blend::Chamfer => (RunOutKind::Chamfer, &each),
                    _ => (RunOutKind::Round, &each),
                },
                Contract::Closed,
                None,
            )
            .unwrap();
            assert_eq!(made.map(|m| m.len()), Some(1), "{kind:?}");
            let want = match kind {
                Blend::Chamfer => volume(size, |x| size - x),
                _ => volume(size, |x| size - (size * size - (size - x).powi(2)).sqrt()),
            };
            let took = before - body.volume(1e-10).unwrap();
            assert!((took - want).abs() < 1e-6, "{kind:?}: {took}, not {want}");
        }
        // the refusal it stands in for: the executives end a chamfer on one wall
        let body = part();
        let edges = picked(&body);
        blend(&body, Blend::Chamfer, &edges, &[1.5], &[], Corners::Filled).unwrap();
    }

    /// A hole in the band, a rib with one wall there, and an edge with no rib are not taken.
    #[test]
    fn a_band_with_something_else_in_it_is_left() {
        let hole = make_cylinder([0.8, 8.0, -1.0], 0.3, 20.0).unwrap();
        let holed = boolean(part(), hole, BooleanOp::Subtract).unwrap().unwrap();
        let block = make_box([0.0, 0.0, 0.0], [20.0, 40.0, 10.0]).unwrap();
        for (what, body, at, size) in [
            ("hole", holed, [0.0, 7.0, 10.0], 1.5),
            ("one wall", part(), [0.0, 7.0, 10.0], 1.0),
            ("no rib", block, [0.0, 20.0, 10.0], 1.5),
        ] {
            let edges = crate::pick::edges(&body, &[at], 1e-3).unwrap().unwrap();
            let kind = (RunOutKind::Chamfer, &[size][..]);
            let made = blend_onto_walls(&body, None, &edges, kind, Contract::Closed, None).unwrap();
            assert!(made.is_none(), "{what}");
        }
    }
}
