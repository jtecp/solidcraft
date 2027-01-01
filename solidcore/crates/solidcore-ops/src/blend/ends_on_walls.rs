//! Not upstream: a chamfer or a round whose end crosses more than one wall of a rib standing on
//! one of its faces, which the executives end on one face and refuse. The kernel lays the blend
//! out ([`solidcore::blend::ends_on_walls`]: its section along the edge, and the outline between
//! the walls); this sweeps both and takes their common part off the part.

use solidcore::blend::ends_on_walls::{plan, EndsOnWalls};
use solidcore::blend::fillet_solver::p5::is_concave_edge;
use solidcore::blend::run_out::{all_apart, RunOutKind, SectionPiece};
use solidcore::query::face::p1::point_on_face;
use solidcore::topology::{edge, vertex, EdgeId};
use solidcore::{Brep, Kernel};

use super::round_into_wall::{a3, curve, swept};
use super::separate_runs::blend_a_run_at_a_time;
use super::take_off::{mark_made, take_off};
use super::{
    in_turns, native_places, Asked, Blend, BlendOptions, Caps, LaterContact, OntoEarlier,
    TurnBuild, TurnFeet, Turned, PICKED_ID,
};
use crate::body::{Body, Contract, FinishJudge};
use crate::boolean::boolean;
use crate::session::measure_body;
use crate::sweep::Curve;
use crate::{BooleanOp, Error, Result};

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

/// The blend of `kind` on several edges of which some end on more than one wall each ([`plan`],
/// one edge at a time): the other edges first, together, then each of those, every one a blend
/// of its own on what the earlier ones left ([`in_turns`]). The faces made. `None`, `body`
/// untouched, where no edge ends so, where a turn is refused or takes away part of a later
/// turn's edge, and where the blends meet: together they take less than each does alone. Rounds
/// that meet at corners of three are taken the other way round ([`corners_of_three`]).
///
/// # Errors
/// The kernel's errors from the plans, the turns and the volumes; [`Error::ChangedMeanwhile`]
/// where another call changed `body` while the blends were built.
pub(super) fn in_turns_onto_walls(
    body: &Body,
    asked: Asked<'_>,
    kind: Blend,
    options: BlendOptions,
) -> Result<Option<Vec<usize>>> {
    let run_out = match kind {
        Blend::Round => RunOutKind::Round,
        Blend::Chamfer => RunOutKind::Chamfer,
        _ => return Ok(None),
    };
    let Asked {
        order,
        edges,
        each,
        edge_turns,
        split,
    } = asked;
    if edges.len() < 2 {
        return Ok(None);
    }
    let Some(places) = native_places(body, order, edges)? else {
        return Ok(None);
    };
    let onto_walls = measure_body("ends_on_walls", body, |k, b| {
        let native = b.edge_list().to_vec();
        let mut found = Vec::with_capacity(places.len());
        for (place, size) in places.iter().zip(each) {
            let Some(&e) = native.get(*place) else {
                return Ok(Ok::<_, Error>(Vec::new()));
            };
            found.push(plan(k, b, &[e], run_out, &[*size])?.is_some());
        }
        Ok(Ok(found))
    })??;
    if !onto_walls.contains(&true) {
        return Ok(None);
    }
    let mut last = 0;
    let turn_of: Vec<Option<usize>> = onto_walls
        .iter()
        .map(|&walls| {
            last += usize::from(walls);
            Some(if walls { last } else { 0 })
        })
        .collect();
    let first = usize::from(!onto_walls.contains(&false));
    let turned = Turned {
        places: &places,
        turn_of: &turn_of,
        build: TurnBuild::Blend {
            kind,
            each,
            edge_turns,
            options,
            split,
        },
        caps: None,
        whole: true,
        strips: 0,
        measured: false,
        tag: PICKED_ID,
        alone: true,
        later_contact: LaterContact::Allow,
        onto_earlier: OntoEarlier::Allowed,
        feet: TurnFeet::AsMade,
    };
    let corners = match (kind, each.first()) {
        (Blend::Round, Some(&radius)) if each.iter().all(|&r| r == radius) => {
            measure_body("ends_on_walls", body, |k, b| {
                Ok(Ok::<_, Error>(corners_of_three(
                    k,
                    b,
                    &places,
                    &onto_walls,
                )?))
            })??
            .map(|corners| Caps::Between { radius, corners })
        }
        _ => None,
    };
    if corners.is_some() {
        let sequence: Vec<usize> = (1..=last + 1).collect();
        let turn_of: Vec<Option<usize>> = turn_of
            .iter()
            .map(|turn| turn.map(|t| if t == 0 { last + 1 } else { t }))
            .collect();
        let turned = Turned {
            turn_of: &turn_of,
            caps: corners,
            whole: false,
            alone: false,
            ..turned
        };
        let Some((out, made, seen)) = in_turns(body, turned, &sequence)? else {
            // several such corners apart from each other: one at a time
            return blend_a_run_at_a_time(body, asked, kind, options);
        };
        if !body.take_from_unchanged(&out, seen) {
            return Err(Error::ChangedMeanwhile);
        }
        return Ok(Some(made));
    }
    let sequence: Vec<usize> = (first..=last).collect();
    let Some((out, made, seen)) = in_turns(body, turned, &sequence)? else {
        return Ok(None);
    };
    let whole = body.volume(VOLUME_ACCURACY)?;
    let mut alone = Vec::with_capacity(sequence.len());
    for turn in sequence {
        let Some((one, ..)) = in_turns(body, turned, &[turn])? else {
            return Ok(None);
        };
        alone.push(one.volume(VOLUME_ACCURACY)?);
    }
    if !all_apart(whole, &alone, out.volume(VOLUME_ACCURACY)?) {
        return Ok(None);
    }
    if !body.take_from_unchanged(&out, seen) {
        return Err(Error::ChangedMeanwhile);
    }
    Ok(Some(made))
}

/// How many corners the edges of `b` at `places` that end on walls (`onto_walls`) share with the
/// others, each a corner of three edges, all asked for and all convex or all concave, where one
/// of them ends on walls. There rounds of one radius are the same solid in either order: the ball
/// that touches the corner's three faces is the end of each round. The round onto the walls comes
/// first, alone, as it has to be built, and leaves an arc between the corner's other two edges;
/// those are rounded together with it. `None` where no corner is shared or one is not so.
///
/// # Errors
/// The kernel's, reading the edges.
fn corners_of_three(
    k: &Kernel,
    b: &mut Brep,
    places: &[usize],
    onto_walls: &[bool],
) -> solidcore::Result<Option<usize>> {
    let native = b.edge_list().to_vec();
    let mut asked: Vec<(EdgeId, bool)> = Vec::with_capacity(places.len());
    for (place, &walls) in places.iter().zip(onto_walls) {
        let Some(&e) = native.get(*place) else {
            return Ok(None);
        };
        asked.push((e, walls));
    }
    let mut corners = 0;
    for &(e, walls) in &asked {
        if !walls {
            continue;
        }
        let ends = [edge::start_vertex(b, e)?, edge::end_vertex(b, e)?];
        for v in ends.into_iter().flatten() {
            let at = vertex::edges(b, v, None)?;
            let here: Vec<(EdgeId, bool)> = asked
                .iter()
                .copied()
                .filter(|(a, _)| at.contains(a))
                .collect();
            if here.len() == 1 {
                continue;
            }
            if here.len() != 3 || at.len() != 3 || here.iter().filter(|(_, w)| *w).count() != 1 {
                return Ok(None);
            }
            let concave = is_concave_edge(k, b, e)?;
            for &(other, _) in &here {
                if is_concave_edge(k, b, other)? != concave {
                    return Ok(None);
                }
            }
            corners += 1;
        }
    }
    Ok((corners > 0).then_some(corners))
}

/// The accuracy [`in_turns_onto_walls`] measures the parts it compares to.
const VOLUME_ACCURACY: f64 = 1e-12;

#[cfg(test)]
// the expected volumes are worked out here by hand
#[allow(clippy::disallowed_methods)]
mod tests {
    use super::*;
    use crate::blend::{blend, Corners};
    use crate::body::{make_box, make_cylinder};

    /// A 20 x 40 x 10 block with a 7 high rib ([`rib`]) on it, flush with its side at x = 0.
    fn part() -> Body {
        let block = make_box([0.0, 0.0, 0.0], [20.0, 40.0, 10.0]).unwrap();
        boolean(block, rib(), BooleanOp::Union).unwrap().unwrap()
    }

    /// The arc's centre and the slanted wall's end: the wall runs from (0, 14.94) by 0.8 in y to
    /// 1 in x to (1.2, 15.9), where the arc of radius 1 about (0.6, 16.7) starts by 0.75 to 1,
    /// so not smoothly, and turns to (1.6, 16.7).
    const CENTRE: [f64; 2] = [0.6, 16.7];
    const CORNER: [f64; 2] = [1.2, 15.9];
    const FOOT: f64 = 14.94;

    /// The rib from its [`FOOT`], where its foot is the slanted wall and the arc, to y = 30.
    fn rib() -> Body {
        rib_placed(|p| p, 0.0)
    }

    /// [`rib`] turned half a turn about the upright line through (10, 20).
    fn turned_rib() -> Body {
        rib_placed(|[x, y]| [20.0 - x, 40.0 - y], std::f64::consts::PI)
    }

    /// [`rib`] with every point of its profile moved by `to`, which turns it by `turn`.
    fn rib_placed(to: impl Fn([f64; 2]) -> [f64; 2], turn: f64) -> Body {
        let at = |p: [f64; 2]| {
            let [x, y] = to(p);
            [x, y, 10.0]
        };
        let line = |a: [f64; 2], b: [f64; 2]| Curve::Line {
            start: at(a),
            end: at(b),
        };
        let [x, y] = CENTRE;
        let start = f64::atan2(CORNER[1] - y, CORNER[0] - x);
        let profile = [
            line([0.0, FOOT], CORNER),
            Curve::Arc {
                center: at(CENTRE),
                axis: [0.0, 0.0, 1.0],
                reference: [turn.cos(), turn.sin(), 0.0],
                radius: 1.0,
                start,
                end: 0.0,
            },
            line([x + 1.0, y], [x + 1.0, 30.0]),
            line([x + 1.0, 30.0], [0.0, 30.0]),
            line([0.0, 30.0], [0.0, FOOT]),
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
            FOOT + 0.8 * x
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
    }

    /// A hole in the band, a rib with one wall there, an edge with no rib, and a rib whose second
    /// wall turns back into the band (from (1, 16) to (2, 15)) are not taken.
    #[test]
    fn a_band_with_something_else_in_it_is_left() {
        let hole = make_cylinder([0.8, 8.0, -1.0], 0.3, 20.0).unwrap();
        let holed = boolean(part(), hole, BooleanOp::Subtract).unwrap().unwrap();
        let block = make_box([0.0, 0.0, 0.0], [20.0, 40.0, 10.0]).unwrap();
        let line = |[a, b]: [f64; 2], [c, d]: [f64; 2]| Curve::Line {
            start: [a, b, 10.0],
            end: [c, d, 10.0],
        };
        let foot = [
            [0.0, 15.0],
            [1.0, 16.0],
            [2.0, 15.0],
            [2.0, 30.0],
            [0.0, 30.0],
        ];
        let sides: Vec<Curve> = (0..5).map(|i| line(foot[i], foot[(i + 1) % 5])).collect();
        let rib = swept(&sides, solidcore::Vec3::new(0.0, 0.0, 1.0), 7.0).unwrap();
        let back = boolean(block.copy().unwrap(), rib, BooleanOp::Union)
            .unwrap()
            .unwrap();
        for (what, body, at, size) in [
            ("turned back", back, [0.0, 7.0, 10.0], 1.5),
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

    /// The rib's edge alone through [`blend`], whose executives end a chamfer on one wall and
    /// refuse this one, and with the block's far edge, x = 20, in the same call: that takes its
    /// own bar, 40 long and 1.5 square halved, 45, beside what the edge at the rib takes. Each
    /// makes one face.
    #[test]
    fn a_blend_onto_two_walls_goes_alone_and_with_one_that_has_none() {
        let rib = volume(1.5, |x| 1.5 - x);
        let at = [[0.0, 7.0, 10.0], [20.0, 20.0, 10.0]];
        for (at, want) in [(&at[..1], rib), (&at[..], rib + 45.0)] {
            let body = part();
            let before = body.volume(1e-10).unwrap();
            let edges = crate::pick::edges(&body, at, 1e-3).unwrap().unwrap();
            let kind = Blend::Chamfer;
            let made = blend(&body, kind, &edges, &[1.5], &[], Corners::Filled)
                .unwrap()
                .made;
            assert_eq!(made.len(), at.len());
            let took = before - body.volume(1e-10).unwrap();
            assert!((took - want).abs() < 1e-6, "{took}, not {want}");
        }
    }

    /// The same edge with the two others of its corner at (0, 0, 10), all three rounded at 1.5: the
    /// rounds meet in the ball about (1.5, 1.5, 8.5). In the corner's cube of side 1.5 that takes
    /// all but an eighth of the ball, 1.5^3 (1 - pi/6); past it each edge has its own bar of
    /// section 1.5^2 (1 - pi/4), 20 and 10 long less the cube, and the edge at the rib what it
    /// takes alone, less the bar it had in the cube. One face a round and one for the ball.
    #[test]
    fn a_round_onto_two_walls_meets_the_two_others_of_its_corner() {
        use std::f64::consts::PI;
        let size = 1.5_f64;
        let bar = size.powi(2) * (1.0 - PI / 4.0);
        let rib = volume(size, |x| size - (size * size - (size - x).powi(2)).sqrt());
        let want =
            rib - bar * size + bar * (20.0 + 10.0 - 2.0 * size) + size.powi(3) * (1.0 - PI / 6.0);
        let body = part();
        let before = body.volume(1e-10).unwrap();
        let at = [[0.0, 7.0, 10.0], [10.0, 0.0, 10.0], [0.0, 0.0, 5.0]];
        let edges = crate::pick::edges(&body, &at, 1e-3).unwrap().unwrap();
        let made = blend(&body, Blend::Round, &edges, &[size], &[], Corners::Filled)
            .unwrap()
            .made;
        assert_eq!(made.len(), 4);
        let took = before - body.volume(1e-10).unwrap();
        assert!((took - want).abs() < 1e-6, "{took}, not {want}");
    }

    /// That corner and, in the same call, its like at (20, 40, 10), where a second rib stands, the
    /// first turned half a turn about the block's middle: two runs of edges that share no corner,
    /// each taking what the first does alone.
    #[test]
    fn two_corners_of_rounds_that_each_end_on_two_walls_build_in_one_call() {
        use std::f64::consts::PI;
        let size = 1.5_f64;
        let bar = size.powi(2) * (1.0 - PI / 4.0);
        let rib_edge = volume(size, |x| size - (size * size - (size - x).powi(2)).sqrt());
        let corner = rib_edge - bar * size
            + bar * (20.0 + 10.0 - 2.0 * size)
            + size.powi(3) * (1.0 - PI / 6.0);
        let body = boolean(part(), turned_rib(), BooleanOp::Union)
            .unwrap()
            .unwrap();
        let before = body.volume(1e-10).unwrap();
        let first = [[0.0, 7.0, 10.0], [10.0, 0.0, 10.0], [0.0, 0.0, 5.0]];
        let at: Vec<[f64; 3]> = first
            .iter()
            .copied()
            .chain(first.iter().map(|[x, y, z]| [20.0 - x, 40.0 - y, *z]))
            .collect();
        let edges = crate::pick::edges(&body, &at, 1e-3).unwrap().unwrap();
        let made = blend(&body, Blend::Round, &edges, &[size], &[], Corners::Filled)
            .unwrap()
            .made;
        assert_eq!(made.len(), 8);
        let took = before - body.volume(1e-10).unwrap();
        assert!(
            (took - 2.0 * corner).abs() < 1e-6,
            "{took}, not {}",
            2.0 * corner
        );
    }

    /// Those two corners on a plate under the block that reaches past it all round: the upright
    /// round of each run ends on the plate's top, one flat face, which both runs so carry on
    /// into the foot they open. Flat ground between two rounds does not make them meet.
    #[test]
    fn two_runs_of_rounds_that_stand_on_one_flat_face_build_in_one_call() {
        use std::f64::consts::PI;
        let size = 1.5_f64;
        let bar = size.powi(2) * (1.0 - PI / 4.0);
        let rib_edge = volume(size, |x| size - (size * size - (size - x).powi(2)).sqrt());
        let corner = rib_edge - bar * size
            + bar * (20.0 + 10.0 - 2.0 * size)
            + size.powi(3) * (1.0 - PI / 6.0);
        let plate = crate::body::make_box([-5.0, -5.0, -2.0], [30.0, 50.0, 2.0]).unwrap();
        let body = boolean(part(), turned_rib(), BooleanOp::Union)
            .unwrap()
            .unwrap();
        let body = boolean(body, plate, BooleanOp::Union).unwrap().unwrap();
        let before = body.volume(1e-10).unwrap();
        let first = [[0.0, 7.0, 10.0], [10.0, 0.0, 10.0], [0.0, 0.0, 5.0]];
        let at: Vec<[f64; 3]> = first
            .iter()
            .copied()
            .chain(first.iter().map(|[x, y, z]| [20.0 - x, 40.0 - y, *z]))
            .collect();
        let edges = crate::pick::edges(&body, &at, 1e-3).unwrap().unwrap();
        blend(&body, Blend::Round, &edges, &[size], &[], Corners::Filled).unwrap();
        let took = before - body.volume(1e-10).unwrap();
        assert!(
            (took - 2.0 * corner).abs() < 1e-6,
            "{took}, not {}",
            2.0 * corner
        );
    }

    /// A block 20 x 10 x 10 behind y = 0 whose underside is z = 0 from x = 6 on and slants up as
    /// z = (6 - x) / 2 before it, and a rib that carries it on to y = 8 for x up to 6, cut from
    /// below by the plane z = y + lean (x - 6). At (6, 0, 0) five faces meet: the rib's side and the cut, whose
    /// edge runs up from there, the slant, the block's underside and its front.
    fn overhanging_rib(lean: f64) -> Body {
        let prism = |points: &[[f64; 3]], along: solidcore::Vec3, length: f64| {
            let sides: Vec<Curve> = (0..points.len())
                .map(|i| Curve::Line {
                    start: points[i],
                    end: points[(i + 1) % points.len()],
                })
                .collect();
            swept(&sides, along, length).unwrap()
        };
        let block = prism(
            &[
                [0.0, -10.0, 3.0],
                [6.0, -10.0, 0.0],
                [20.0, -10.0, 0.0],
                [20.0, -10.0, 10.0],
                [0.0, -10.0, 10.0],
            ],
            solidcore::Vec3::new(0.0, 1.0, 0.0),
            10.0,
        );
        let rib = prism(
            &[
                [0.0, -5.0, 3.0],
                [6.0, -5.0, 0.0],
                [6.0, -5.0, 10.0],
                [0.0, -5.0, 10.0],
            ],
            solidcore::Vec3::new(0.0, 1.0, 0.0),
            13.0,
        );
        let below = prism(
            &[
                [-1.0, 0.0, -7.0 * lean],
                [-1.0, 9.0, 9.0 - 7.0 * lean],
                [-1.0, 9.0, -7.0 * lean],
            ],
            solidcore::Vec3::new(1.0, 0.0, lean) / lean.hypot(1.0),
            9.0 * lean.hypot(1.0),
        );
        let rib = boolean(rib, below, BooleanOp::Subtract).unwrap().unwrap();
        boolean(block, rib, BooleanOp::Union).unwrap().unwrap()
    }

    /// The rib's lower edge, from (6, 0, 0) to (6, 8, 8), blended down into the corner. With a
    /// from the rib's side, b square to it and to the edge and t along the edge, the part has
    /// y = (t - b) / q and z = (t + b) / q, q the root of 2, and the cut is b = -m a, m = lean / q.
    /// The blend takes b from there up to g(a), where both y >= 0 and z >= a / 2 hold,
    /// t >= max(b, a / q - b), to y = 8, t <= 8 q + b: a length of 8 q - max(0, a / q - 2 b).
    /// Over b that is 8 q (g + m a) - f(min(g, c / 2)) + f(-m a) with c = a / q and
    /// f(b) = c b - b^2, below the part's top, z = 10, for a size up to 2 / q. With s the root of
    /// 1 + m^2, the chamfer's line runs from b = size on the side to a = size / s on the cut, and
    /// the ball's circle touches the side at b = size (s - m) and the cut at a = size (1 - m / s).
    #[test]
    fn a_blend_runs_down_into_a_corner_of_five_faces() {
        let q = 2.0_f64.sqrt();
        for (kind, size, lean) in [
            (Blend::Chamfer, 0.5, 0.0),
            (Blend::Round, 0.5, 0.0),
            (Blend::Round, 1.0, 0.0),
            (Blend::Chamfer, 0.5, 0.4),
            (Blend::Round, 0.5, 0.4),
            (Blend::Round, 1.0, 0.4),
        ] {
            let m = lean / q;
            let s = m.hypot(1.0);
            let (reach, height) = match kind {
                Blend::Chamfer => (size / s, size),
                _ => (size * (1.0 - m / s), size * (s - m)),
            };
            let depth = |a: f64| match kind {
                Blend::Chamfer => height - a * (m + s),
                _ => height - (size * size - (size - a).powi(2)).sqrt(),
            };
            let slice = |a: f64| {
                let (g, c) = (depth(a), a / q);
                let f = |b: f64| c * b - b * b;
                8.0 * q * (g + m * a) - f(g.min(c / 2.0)) + f(-m * a)
            };
            // the midpoint rule in the root of a, in which a round's depth is smooth
            let parts = 200_000;
            let step = reach.sqrt() / f64::from(parts);
            let want: f64 = (0..parts)
                .map(|i| (f64::from(i) + 0.5) * step)
                .map(|u| 2.0 * u * slice(u * u) * step)
                .sum();
            let body = overhanging_rib(lean);
            let before = body.volume(1e-10).unwrap();
            let edges = crate::pick::edges(&body, &[[6.0, 4.0, 4.0]], 1e-3)
                .unwrap()
                .unwrap();
            let made = blend(&body, kind, &edges, &[size], &[], Corners::Filled)
                .unwrap_or_else(|e| panic!("{kind:?} {size} {lean}: {e:?}"))
                .made;
            assert!(!made.is_empty(), "{kind:?} {size} {lean}");
            let took = before - body.volume(1e-10).unwrap();
            assert!(
                (took - want).abs() < 1e-6,
                "{kind:?} {size} {lean}: {took}, not {want}"
            );
        }
    }
}
