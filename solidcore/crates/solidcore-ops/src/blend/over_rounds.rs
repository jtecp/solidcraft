//! Not upstream: a round on an upright edge that runs on over smaller rounds at the edge's ends,
//! which no blend made (a wall drawn with its rounded top and extruded, an imported part). The
//! rolling ball does not fit into the arris where two smaller rounds meet, so the executives
//! refuse it; what is meant is the corner as the other order makes it, the small round run on
//! round the large one. The kernel decides where a corner is one and lays out what the round
//! takes off ([`solidcore::blend::over_rounds`]); this turns that solid and takes it off the part.

use solidcore::blend::over_rounds::{plan, OverRounds, Piece};
use solidcore::geom::attribute::{Attribute, Behavior};
use solidcore::EntityRef;

use super::{
    blend_expect, done, run_out_mark, solids_and_shells, without_run_out_marks, RunOutMade,
    RUN_OUT_MADE_ID,
};
use crate::body::{Body, Contract, FinishJudge};
use crate::boolean::boolean;
use crate::session::with_body;
use crate::sweep::{revolve, Curve};
use crate::{BooleanOp, Error, Result};

/// What the round of `corner` takes off, its own faces marked ([`RunOutMade`]).
///
/// # Errors
/// The kernel's errors from the turn.
fn taken(corner: &OverRounds) -> Result<Body> {
    let outline: Vec<Curve> = corner
        .section()
        .into_iter()
        .map(|piece| match piece {
            Piece::Line(a, z) => Curve::Line {
                start: [a.x, a.y, a.z],
                end: [z.x, z.y, z.z],
            },
            Piece::Quarter {
                centre,
                normal,
                from,
                radius,
            } => Curve::Arc {
                center: [centre.x, centre.y, centre.z],
                axis: [normal.x, normal.y, normal.z],
                reference: [from.x, from.y, from.z],
                radius,
                start: 0.0,
                end: std::f64::consts::FRAC_PI_2,
            },
        })
        .collect();
    let (o, a) = (corner.centre, corner.axis);
    let taken = revolve(
        &outline,
        [o.x, o.y, o.z],
        [a.x, a.y, a.z],
        corner.angle,
        true,
    )?;
    with_body("over_rounds", &taken, |k, b| {
        for f in b.face_list().to_vec() {
            if corner.made(k, b, f)? {
                b.add_attribute(
                    EntityRef::Face(f),
                    Attribute::application(RUN_OUT_MADE_ID, Behavior::Copy, RunOutMade),
                )?;
            }
        }
        Ok(Ok::<_, Error>(()))
    })??;
    Ok(taken)
}

/// The round of `radius` on `body`'s edges `edges` (through `order`, or the body's own edge
/// order), an upright edge and the arrises of the smaller rounds at its ends ([`plan`]). The faces
/// made are returned by index in `body`'s native face list. `None`, `body` untouched, where the
/// edges are no such corner, where anything but the corner lies in what the round takes off
/// ([`OverRounds::holds_only_its_corner`]), and where the part comes apart or a hollow in it opens.
///
/// # Errors
/// The kernel's errors from the reads, the turn and the booleans; the contract's refusals;
/// [`Error::ChangedMeanwhile`] where another call changed `body` while the round was built.
pub(super) fn round_over_rounds(
    body: &Body,
    order: Option<&crate::Order>,
    edges: &[usize],
    radius: f64,
    contract: Contract,
    judge: Option<FinishJudge>,
) -> Result<Option<Vec<usize>>> {
    let (snapshot, copied_order, seen) = if let Some(o) = order {
        let (copy, mapped, seen) = body.copy_counted_with_order(o)?;
        (copy, Some(mapped), seen)
    } else {
        let (copy, seen) = body.copy_counted()?;
        (copy, None, seen)
    };
    let planned = with_body("over_rounds", &snapshot, |k, b| {
        let edge_order = copied_order
            .as_ref()
            .map_or_else(|| b.edge_list().to_vec(), |o| o.edges.clone());
        let mut picked = Vec::with_capacity(edges.len());
        for &i in edges {
            match edge_order.get(i) {
                Some(&e) if b.edge_list().contains(&e) => picked.push(e),
                _ => return Ok(Ok(None)),
            }
        }
        let Some(corner) = plan(k, b, &picked, radius)? else {
            return Ok(Ok(None));
        };
        let expect = blend_expect(k, b, contract)?.judged_by(judge);
        Ok(Ok::<_, Error>(Some((corner, expect))))
    })??;
    let Some((corner, expect)) = planned else {
        return Ok(None);
    };
    let taken = taken(&corner)?;
    match boolean(snapshot.copy()?, taken.copy()?, BooleanOp::Intersect)? {
        Some(within) if solids_and_shells(&within)?.0 == 1 => {
            let alone = with_body("over_rounds", &within, |k, b| {
                Ok(Ok::<_, Error>(corner.holds_only_its_corner(k, b)?))
            })??;
            if !alone {
                return Ok(None);
            }
        }
        _ => return Ok(None),
    }
    let whole = solids_and_shells(&snapshot)?;
    let Some(out) = boolean(snapshot, taken, BooleanOp::Subtract)? else {
        return Ok(None);
    };
    if solids_and_shells(&out)? != whole {
        return Ok(None);
    }
    let made = with_body("over_rounds", &out, |k, b| {
        if let Err(e) = done(k, b, expect, contract)? {
            return Ok(Err(e));
        }
        let faces = b.face_list().iter().copied().enumerate();
        let made: Vec<usize> = faces
            .filter(|&(_, f)| run_out_mark(b, f).is_some())
            .map(|(i, _)| i)
            .collect();
        without_run_out_marks(b)?;
        Ok(Ok::<_, Error>(made))
    })??;
    if made.is_empty() {
        return Ok(None);
    }
    if !body.take_from_unchanged(&out, seen) {
        return Err(Error::ChangedMeanwhile);
    }
    Ok(Some(made))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blend::{blend, Blend, Corners};
    use crate::sweep::{extrude, DraftCorner};

    /// The block's side, its height and the small round's radius.
    const SIDE: f64 = 40.0;
    const HEIGHT: f64 = 30.0;
    const SMALL: f64 = 4.75;
    const HALF: f64 = std::f64::consts::FRAC_1_SQRT_2;

    /// A wall `SIDE` long and deep whose outer top edge is drawn round, extruded along y, or
    /// along x with the round on the other side.
    fn wall(along_y: bool) -> Body {
        let at = |out: f64, up: f64| {
            if along_y {
                [out, 0.0, up]
            } else {
                [0.0, out, up]
            }
        };
        let line = |start, end| Curve::Line { start, end };
        let flat = SIDE - SMALL;
        let profile = [
            line(at(0.0, 0.0), at(SIDE, 0.0)),
            line(at(SIDE, 0.0), at(SIDE, HEIGHT - SMALL)),
            Curve::Arc {
                center: at(flat, HEIGHT - SMALL),
                axis: if along_y {
                    [0.0, -1.0, 0.0]
                } else {
                    [1.0, 0.0, 0.0]
                },
                reference: at(1.0, 0.0),
                radius: SMALL,
                start: 0.0,
                end: std::f64::consts::FRAC_PI_2,
            },
            line(at(flat, HEIGHT), at(0.0, HEIGHT)),
            line(at(0.0, HEIGHT), at(0.0, 0.0)),
        ];
        let along = if along_y {
            [0.0, 1.0, 0.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        extrude(&profile, along, SIDE, 0.0, DraftCorner::default(), true).unwrap()
    }

    /// The corner of two such walls: every face drawn, none of them a blend.
    fn corner() -> Body {
        boolean(wall(true), wall(false), BooleanOp::Intersect)
            .unwrap()
            .unwrap()
    }

    /// The upright edge and the arris of the two small rounds.
    fn picked(body: &Body) -> Vec<usize> {
        let out = SIDE - SMALL * (1.0 - HALF);
        let arris = [out, out, HEIGHT - SMALL * (1.0 - HALF)];
        crate::pick::edges(body, &[arris, [SIDE, SIDE, 12.0]], 1e-3)
            .unwrap()
            .unwrap()
    }

    /// The volume by hand, from the level sections. The corner of a level inset by s is rounded
    /// at R - s, which takes (1 - pi/4) (R - s)^2 off the square corner; s = 0 up to the small
    /// round, and s = r - r cos t at the height r sin t of it, over which (R - s)^2 dz integrates
    /// to r (q^2 + q r pi/2 + 2 r^2 / 3), q = R - r.
    #[test]
    fn a_round_runs_on_over_the_drawn_rounds_above_it() {
        let quarter = std::f64::consts::FRAC_PI_4;
        for radius in [5.5, 8.0, 12.0] {
            let body = corner();
            let before = body.volume(1e-9).unwrap();
            blend(
                &body,
                Blend::Round,
                &picked(&body),
                &[radius],
                &[],
                Corners::Filled,
            )
            .unwrap();
            let q = radius - SMALL;
            let round = SMALL * (q * q + q * SMALL * 2.0 * quarter + 2.0 * SMALL * SMALL / 3.0);
            let want = (1.0 - quarter) * (radius * radius * (HEIGHT - SMALL) + round);
            let took = before - body.volume(1e-9).unwrap();
            assert!(
                (took - want).abs() < 1e-6,
                "radius {radius}: {took}, not {want}"
            );
            // the block's six flats and two drawn rounds, the cylinder and the ring
            let (record, _) = body.to_record().unwrap();
            assert_eq!(record.faces.len(), 10, "radius {radius}");
        }
    }

    /// With something else in the round's way, a hole through it or a wall that ends inside it,
    /// the corner is left as it is.
    #[test]
    fn a_corner_with_something_in_the_rounds_way_is_left() {
        let cut = |a: Body, b: Body| boolean(a, b, BooleanOp::Subtract).unwrap().unwrap();
        let hole = crate::body::make_cylinder([SIDE - 0.5, SIDE - 4.0, -1.0], 0.3, 40.0).unwrap();
        let slot = crate::body::make_box([SIDE - 5.0, SIDE - 1.0, -1.0], [2.0, 5.0, 40.0]).unwrap();
        for (what, body, left) in [
            ("nothing", corner(), false),
            ("hole", cut(corner(), hole), true),
            ("slot", cut(corner(), slot), true),
        ] {
            let edges = picked(&body);
            let made = round_over_rounds(&body, None, &edges, 8.0, Contract::Closed, None).unwrap();
            assert_eq!(made.is_none(), left, "{what}");
        }
    }
}
