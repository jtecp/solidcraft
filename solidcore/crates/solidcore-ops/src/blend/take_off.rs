//! Not upstream: a convex blend built by taking a solid off the part, for a blend the executives
//! refuse whose shape the kernel knows ([`super::over_rounds`], [`super::ends_on_walls`]). This
//! module holds the order of the steps; it computes no geometry of its own.

use solidcore::geom::attribute::{Attribute, Behavior};
use solidcore::{Brep, EdgeId, EntityRef, FaceId, Kernel};

use super::{
    blend_expect, done, run_out_mark, solids_and_shells, without_run_out_marks, RunOutMade,
    RUN_OUT_MADE_ID,
};
use crate::body::{Body, Contract, FinishJudge};
use crate::boolean::boolean;
use crate::session::with_body;
use crate::{BooleanOp, Error, Result};

/// Marks the faces of `solid` that `made` holds for as the blend's own ([`RunOutMade`]).
///
/// # Errors
/// The kernel's errors from `made`.
pub(super) fn mark_made(
    solid: &Body,
    made: impl Fn(&Kernel, &mut Brep, FaceId) -> solidcore::Result<bool>,
) -> Result<()> {
    with_body("take_off", solid, |k, b| {
        for f in b.face_list().to_vec() {
            if made(k, b, f)? {
                b.add_attribute(
                    EntityRef::Face(f),
                    Attribute::application(RUN_OUT_MADE_ID, Behavior::Copy, RunOutMade(None)),
                )?;
            }
        }
        Ok(Ok::<_, Error>(()))
    })?
}

/// The blend of `body`'s edges `edges` (through `order`, or the body's own edge order) as `plan`
/// lays it out: `taken` builds the solid it takes off, its own faces marked ([`mark_made`]), and
/// that is cut from the part. The faces made are returned by index in `body`'s native face list.
/// `None`, `body` untouched, where there is no plan, where what the part has within the solid is
/// not one piece that `alone` holds for (something else of the part is in the blend's way), and
/// where the part comes apart or a hollow in it opens.
///
/// # Errors
/// The kernel's errors from the reads, the solid and the booleans; the contract's refusals;
/// [`Error::ChangedMeanwhile`] where another call changed `body` while the blend was built.
pub(super) fn take_off<P>(
    body: &Body,
    (order, edges): (Option<&crate::Order>, &[usize]),
    (contract, judge): (Contract, Option<FinishJudge>),
    plan: impl FnOnce(&Kernel, &mut Brep, &[EdgeId]) -> solidcore::Result<Option<P>>,
    taken: impl FnOnce(&P) -> Result<Option<Body>>,
    alone: impl FnOnce(&P, &Kernel, &Brep) -> solidcore::Result<bool>,
) -> Result<Option<Vec<usize>>> {
    let (snapshot, copied_order, seen) = if let Some(o) = order {
        let (copy, mapped, seen) = body.copy_counted_with_order(o)?;
        (copy, Some(mapped), seen)
    } else {
        let (copy, seen) = body.copy_counted()?;
        (copy, None, seen)
    };
    let planned = with_body("take_off", &snapshot, |k, b| {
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
        let Some(planned) = plan(k, b, &picked)? else {
            return Ok(Ok(None));
        };
        let expect = blend_expect(k, b, contract)?.judged_by(judge);
        Ok(Ok::<_, Error>(Some((planned, expect))))
    })??;
    let Some((planned, expect)) = planned else {
        return Ok(None);
    };
    let Some(taken) = taken(&planned)? else {
        return Ok(None);
    };
    match boolean(snapshot.copy()?, taken.copy()?, BooleanOp::Intersect)? {
        Some(within) if solids_and_shells(&within)?.0 == 1 => {
            let alone = with_body("take_off", &within, |k, b| {
                Ok(Ok::<_, Error>(alone(&planned, k, b)?))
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
    let made = with_body("take_off", &out, |k, b| {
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
