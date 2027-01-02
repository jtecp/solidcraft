//! Not upstream: a chamfer deeper than a step below its edge runs on past the edge's end, out of
//! the wider part under the step, where the executives end it on the step's end face carried down
//! into that part. The kernel finds the ends and lays out what is taken off there
//! ([`solidcore::blend::chamfer_run_on`]); this sweeps it and cuts it off the chamfered part.

use solidcore::blend::chamfer_run_on::{open_ends, run_on, OpenEnd, RunOn};
use solidcore::geom::attribute::{Attribute, Behavior};
use solidcore::EntityRef;

use super::round_into_wall::{a3, swept};
use super::take_off::mark_made;
use super::{
    blend_expect, done, run_out_mark, solids_and_shells, without_run_out_marks, RunOutMade,
    RUN_OUT_MADE_ID,
};
use crate::body::{Body, Contract};
use crate::boolean::boolean;
use crate::session::{ask_body, with_body};
use crate::sweep::Curve;
use crate::{BooleanOp, Error, Result};

thread_local! {
    /// This thread's chamfers run on past their edges' ends ([`chamfers_run_on`]).
    static RUN_ON: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Whether a chamfer is being built that runs its ends on once it is whole.
    static WITHIN: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// What [`chamfers_run_on`] holds: this thread's chamfers are made so until it is dropped, when
/// the setting before it comes back.
#[derive(Debug)]
#[must_use = "the setting holds only while the scope is kept"]
pub struct ChamfersRunOnScope {
    before: bool,
}

impl Drop for ChamfersRunOnScope {
    fn drop(&mut self) {
        RUN_ON.with(|c| c.set(self.before));
    }
}

/// Every chamfer this thread makes until the returned scope is dropped runs on past the ends of its
/// edges, out of the wider part under a step, where `run_on`. With none held, or `false`, it ends
/// on the step's end face carried down into that part.
pub fn chamfers_run_on(run_on: bool) -> ChamfersRunOnScope {
    ChamfersRunOnScope {
        before: RUN_ON.with(|c| c.replace(run_on)),
    }
}

/// Puts [`WITHIN`] back.
struct Within;

impl Drop for Within {
    fn drop(&mut self) {
        WITHIN.with(|c| c.set(false));
    }
}

/// `build`, the chamfer of `body`'s edges `edges` (through `order`, or the body's own edge order),
/// with its ends run on past their edges where that is asked ([`chamfers_run_on`]). `made_of` gives the faces it made, where its answer
/// names them, by index in `body`'s native face list; they are named anew after a cut.
/// A chamfer built within another is a step of it: only the whole one's ends are run on.
///
/// # Errors
/// Those of `build`; a cancel, a spent budget and [`Error::ChangedMeanwhile`] while the ends are
/// run on. An end that cannot be run on for another reason stays as it was built.
pub(super) fn with_ends_run_on<T>(
    body: &Body,
    order: Option<&crate::Order>,
    edges: &[usize],
    contract: Contract,
    build: impl FnOnce() -> Result<T>,
    made_of: impl Fn(&mut T) -> Option<&mut Vec<usize>>,
) -> Result<T> {
    if !RUN_ON.with(std::cell::Cell::get) || WITHIN.with(|c| c.replace(true)) {
        return build();
    }
    let _within = Within;
    // (a body the chamfer refuses is the chamfer's to refuse)
    let ends = ask_body("chamfer_run_on", body, |k, b| {
        let list = order.map_or_else(|| b.edge_list().to_vec(), |o| o.edges.clone());
        let asked: Option<Vec<_>> = edges.iter().map(|&i| list.get(i).copied()).collect();
        let asked = asked.filter(|asked| asked.iter().all(|e| b.edge_list().contains(e)));
        Ok(Ok::<_, Error>(match asked {
            Some(asked) => open_ends(k, b, &asked)?,
            None => Vec::new(),
        }))
    });
    let ends = match ends {
        Ok(Ok(ends)) => ends,
        Ok(Err(e)) | Err(e) if stops(&e) => return Err(e),
        _ => Vec::new(),
    };
    let mut out = build()?;
    for end in &ends {
        let none = &mut Vec::new();
        let made = made_of(&mut out).unwrap_or(none);
        match run_end_on(body, end, made, contract) {
            Err(e) if stops(&e) => return Err(e),
            _ => {}
        }
    }
    Ok(out)
}

/// Whether `e` ends the work and not only the try.
fn stops(e: &Error) -> bool {
    matches!(e, Error::ChangedMeanwhile) || super::ends_the_work(e)
}

/// The chamfer of `body` run on past `end`, the faces it made, `made`, named anew. `body`
/// untouched where it is not ended on a wall of its own there, and where more than the wider part
/// under the step lies past that wall.
///
/// # Errors
/// The kernel's errors from the reads and the booleans; the contract's refusals;
/// [`Error::ChangedMeanwhile`] where another call changed `body` meanwhile.
fn run_end_on(body: &Body, end: &OpenEnd, made: &mut Vec<usize>, contract: Contract) -> Result<()> {
    let Some(plan) = ask_body("chamfer_run_on", body, |k, b| {
        Ok(Ok::<_, Error>(run_on(k, b, end)?))
    })??
    else {
        return Ok(());
    };
    let (snapshot, seen) = body.copy_counted()?;
    let expect = with_body("chamfer_run_on", &snapshot, |k, b| {
        let faces = b.face_list().to_vec();
        for f in made.iter().filter_map(|&i| faces.get(i)) {
            b.add_attribute(
                EntityRef::Face(*f),
                Attribute::application(RUN_OUT_MADE_ID, Behavior::Copy, RunOutMade(None)),
            )?;
        }
        Ok(Ok::<_, Error>(blend_expect(k, b, contract)?))
    })??;
    let tool = tool(&plan)?;
    let Some(piece) = boolean(snapshot.copy()?, tool.copy()?, BooleanOp::Intersect)? else {
        return Ok(());
    };
    let narrows = ask_body("chamfer_run_on", &piece, |k, b| {
        Ok(Ok::<_, Error>(plan.only_narrows(k, b)?))
    })??;
    if !narrows || solids_and_shells(&piece)?.0 != 1 {
        return Ok(());
    }
    let whole = solids_and_shells(&snapshot)?;
    let Some(out) = boolean(snapshot, tool, BooleanOp::Subtract)? else {
        return Ok(());
    };
    if solids_and_shells(&out)? != whole {
        return Ok(());
    }
    let named = with_body("chamfer_run_on", &out, |k, b| {
        if let Err(e) = done(k, b, expect, contract)? {
            return Ok(Err(e));
        }
        let faces = b.face_list().iter().copied().enumerate();
        let named: Vec<usize> = faces
            .filter(|&(_, f)| run_out_mark(b, f).is_some())
            .map(|(i, _)| i)
            .collect();
        without_run_out_marks(b)?;
        Ok(Ok::<_, Error>(named))
    })??;
    if !body.take_from_unchanged(&out, seen) {
        return Err(Error::ChangedMeanwhile);
    }
    *made = named;
    Ok(())
}

/// What `plan` takes off, the chamfer's own face marked.
///
/// # Errors
/// The kernel's errors from the sweep and the marks.
fn tool(plan: &RunOn) -> Result<Body> {
    let [a, b, c] = plan.section.map(a3);
    let profile = [(a, b), (b, c), (c, a)].map(|(start, end)| Curve::Line { start, end });
    let tool = swept(&profile, plan.along, plan.length)?;
    mark_made(&tool, |k, b, f| plan.on_chamfer(k, b, f))?;
    Ok(tool)
}

#[cfg(test)]
// the expected volumes are worked out here by hand
#[allow(clippy::disallowed_methods)]
mod tests {
    use super::*;
    use crate::blend::{blend, chamfer_sides_facing, Blend, ChamferSecond, Corners};
    use crate::body::make_box;

    /// A 40 x 20 x 4 plate with a block 30 x 20 x 10 on it, flush with it on three sides: the
    /// plate runs on past the block's end face at x = 30.
    fn part() -> Body {
        let plate = make_box([0.0; 3], [40.0, 20.0, 4.0]).unwrap();
        let block = make_box([0.0, 0.0, 4.0], [30.0, 20.0, 10.0]).unwrap();
        boolean(plate, block, BooleanOp::Union).unwrap().unwrap()
    }

    /// The edge of `body` through `at`, by index in its edge list.
    fn edge_at(body: &Body, at: [f64; 3]) -> usize {
        ask_body("edge_at", body, |k, b| {
            let at = solidcore::Point3::new(at[0], at[1], at[2]);
            for (i, &e) in b.edge_list().to_vec().iter().enumerate() {
                let near = solidcore::query::api_queries::edge_closest_point(k, b, e, at)?;
                if near.closest.distance < 1e-9 {
                    return Ok(Ok::<_, Error>(Some(i)));
                }
            }
            Ok(Ok(None))
        })
        .unwrap()
        .unwrap()
        .unwrap()
    }

    fn close(body: &Body, expected: f64) {
        let volume = body.volume(1e-10).unwrap();
        assert!(
            (volume - expected).abs() < 1e-6,
            "{volume} against {expected}"
        );
    }

    const PART: f64 = 40.0 * 20.0 * 4.0 + 30.0 * 20.0 * 10.0;

    /// The block's upper front edge, chamfered 11 deep: 1 into the plate. Above the plate's top
    /// the section is cut off at x = 30, where the block ends; the corner of it in the plate, 1
    /// high and 1 wide, runs to the plate's end at x = 40.
    #[test]
    fn a_chamfer_runs_on_out_of_the_plate_under_its_block() {
        let _on = chamfers_run_on(true);
        let body = part();
        let edge = edge_at(&body, [15.0, 0.0, 14.0]);
        let out = blend(
            &body,
            Blend::Chamfer,
            &[edge],
            &[11.0],
            &[],
            Corners::Filled,
        )
        .unwrap();
        close(&body, PART - 30.0 * 11.0 * 11.0 / 2.0 - 10.0 / 2.0);
        assert_eq!(out.made.len(), 1, "one face, the chamfer's");
        assert_eq!(body.to_record().unwrap().0.faces.len(), 9);
    }

    /// 12 down and 6 back: 2 into the plate, so 1 wide there.
    #[test]
    fn a_chamfer_of_two_distances_runs_on_as_far() {
        let _on = chamfers_run_on(true);
        let body = part();
        let edge = edge_at(&body, [15.0, 0.0, 14.0]);
        let second = ChamferSecond::Distance(12.0);
        chamfer_sides_facing(&body, &[edge], 6.0, second, [0.0, 0.0, 1.0]).unwrap();
        close(&body, PART - 30.0 * 12.0 * 6.0 / 2.0 - 10.0 * 2.0 / 2.0);
    }

    /// The block with a top of radius 50 about a line 40 below the plate's, level at its front edge.
    /// That edge is chamfered from 11 down the front, 1 into the plate, to the point of the round 14
    /// back and 2 down (14² + 48² = 50²): what touches both there is 11.375 from the front and
    /// 9.375 from the round, 39 / 48 of the way out to it. What is taken beside the block is a triangle and the
    /// circle's segment beyond it; past the block, the triangle's corner in the plate: 1 high, and
    /// 14 wide over the line's 9 of height.
    #[test]
    fn a_chamfer_beside_a_round_face_runs_on_too() {
        let _on = chamfers_run_on(true);
        let plate = make_box([0.0; 3], [40.0, 20.0, 4.0]).unwrap();
        let (root, turn) = (2100.0_f64.sqrt(), 0.4_f64.asin());
        let corners = [
            [0.0, 20.0, root - 36.0],
            [0.0, 20.0, 4.0],
            [0.0, 0.0, 4.0],
            [0.0, 0.0, 14.0],
        ];
        let mut profile = vec![Curve::Arc {
            center: [0.0, 0.0, -36.0],
            axis: [-1.0, 0.0, 0.0],
            reference: [0.0, 0.0, 1.0],
            radius: 50.0,
            start: 0.0,
            end: turn,
        }];
        profile.extend(corners.windows(2).map(|w| Curve::Line {
            start: w[0],
            end: w[1],
        }));
        let block = swept(&profile, solidcore::Vec3::new(1.0, 0.0, 0.0), 30.0).unwrap();
        let body = boolean(plate, block, BooleanOp::Union).unwrap().unwrap();
        let whole = 3200.0 + 30.0 * (10.0 * root + 1250.0 * turn - 800.0);
        close(&body, whole);
        let edge = edge_at(&body, [15.0, 0.0, 14.0]);
        let second = ChamferSecond::Distance(9.375);
        chamfer_sides_facing(&body, &[edge], 11.375, second, [0.0, 0.0, 1.0]).unwrap();
        let segment = 1250.0 * (0.28_f64.asin() - 0.28);
        let past = 10.0 * (14.0 / 9.0) / 2.0;
        close(&body, whole - 30.0 * (77.0 + segment) - past);
    }

    /// A post on the plate past the block is not the plate: the chamfer would cut into it.
    #[test]
    fn a_chamfer_ends_where_the_part_rises_again() {
        let _on = chamfers_run_on(true);
        let post = make_box([35.0, 0.0, 4.0], [5.0, 20.0, 10.0]).unwrap();
        let body = boolean(part(), post, BooleanOp::Union).unwrap().unwrap();
        let edge = edge_at(&body, [15.0, 0.0, 14.0]);
        blend(
            &body,
            Blend::Chamfer,
            &[edge],
            &[11.0],
            &[],
            Corners::Filled,
        )
        .unwrap();
        close(&body, PART + 1000.0 - 30.0 * 11.0 * 11.0 / 2.0);
    }

    /// A lip set in by 1 from the sides of the block under it: both faces of the block's upright
    /// edge end at the block's top, and its chamfer with them, though it is deeper than the lip is
    /// set in.
    #[test]
    fn a_chamfer_under_a_lip_ends_with_its_faces() {
        let _on = chamfers_run_on(true);
        let block = make_box([0.0; 3], [20.0, 20.0, 10.0]).unwrap();
        let lip = make_box([1.0, 1.0, 10.0], [18.0, 18.0, 3.0]).unwrap();
        let body = boolean(block, lip, BooleanOp::Union).unwrap().unwrap();
        let edge = edge_at(&body, [0.0, 0.0, 5.0]);
        blend(&body, Blend::Chamfer, &[edge], &[5.0], &[], Corners::Filled).unwrap();
        close(&body, 4000.0 + 972.0 - 10.0 * 25.0 / 2.0);
    }

    /// A chamfer that stays above the plate ends on the block's own end face.
    #[test]
    fn a_chamfer_above_the_plate_is_as_it_was() {
        let _on = chamfers_run_on(true);
        let body = part();
        let edge = edge_at(&body, [15.0, 0.0, 14.0]);
        blend(&body, Blend::Chamfer, &[edge], &[6.0], &[], Corners::Filled).unwrap();
        close(&body, PART - 30.0 * 18.0);
    }

    /// Not asked for, it ends on the block's end face carried down into the plate.
    #[test]
    fn a_chamfer_ends_at_the_step_unless_asked_to_run_on() {
        let body = part();
        let edge = edge_at(&body, [15.0, 0.0, 14.0]);
        drop(chamfers_run_on(true));
        blend(
            &body,
            Blend::Chamfer,
            &[edge],
            &[11.0],
            &[],
            Corners::Filled,
        )
        .unwrap();
        close(&body, PART - 30.0 * 11.0 * 11.0 / 2.0);
    }
}
