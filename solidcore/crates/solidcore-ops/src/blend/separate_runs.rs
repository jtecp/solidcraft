//! Not upstream: a blend of edges in several runs that share no corner, refused together because
//! one of them runs into a wall ([`super::round_into_wall`]) or ends on several
//! ([`super::ends_on_walls`]), built one run at a time. Each run is
//! a blend of its own on what the ones before it left, with every route a blend asked alone has,
//! so the result is that of a feature per run.

use solidcore::blend::run_out::same_volume;
use solidcore::geom::attribute::{ids, Attribute, AttributeHandle, Behavior};
use solidcore::topology::{edge, EdgeId, FaceId, VertexId};
use solidcore::{Brep, EntityRef, Vec3};

use super::{
    blend_impl_in, edge_end_points, is_round, native_places, picked_under, same_ends,
    untagged_under, Asked, Blend, BlendOptions, Corners, EdgeTurn, InTurn, Picked, SplitEnds,
    TurnMade,
};
use crate::body::Body;
use crate::session::{measure_body, with_body};
use crate::{Error, Result};

/// The accuracy the volumes of the two orders are measured to.
const VOLUME_ACCURACY: f64 = 1e-12;

/// The attribute id of a picked edge's place in the pick ([`Picked`]): its own, since a run may
/// itself be built in turns, which mark their edges and take their marks off all of them.
const RUN_EDGE_ID: u64 = ids::USER_1 - 15;

/// The attribute id of a face a run made ([`TurnMade`]), its own for the same reason.
const RUN_MADE_ID: u64 = ids::USER_1 - 16;

/// The blend of `kind` on `body`, a run of `asked` at a time, in the order the runs were picked
/// in. The faces made; `body` takes the result. `None`, `body` untouched, where all the edges are
/// one run, where a run is refused, where a run's edges are no longer whole after the runs before
/// it, where its rounds meet theirs, and where the runs in the other order do not build or give
/// another volume: one then rolls on what another leaves or takes away, as the rounds at the top
/// and the foot of a step lower than both (#40031), and no order is the blend asked for.
///
/// # Errors
/// The kernel's errors from the edges and the turns; [`Error::ChangedMeanwhile`] where another
/// call changed `body` while the blends were built.
pub(super) fn blend_a_run_at_a_time(
    body: &Body,
    asked: Asked<'_>,
    kind: Blend,
    options: BlendOptions,
) -> Result<Option<Vec<usize>>> {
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
    let run_of = measure_body("separate_runs", body, |_, b| {
        let native = b.edge_list().to_vec();
        let picked: Option<Vec<EdgeId>> = places
            .iter()
            .map(|&place| native.get(place).copied())
            .collect();
        Ok(Ok::<_, Error>(match picked {
            Some(picked) => runs(b, &picked)?,
            None => Vec::new(),
        }))
    })??;
    let Some(last) = run_of.iter().copied().max().filter(|&last| last > 0) else {
        return Ok(None);
    };
    let in_order = |sequence: &[usize]| {
        in_sequence(
            body,
            (&places, &run_of),
            (each, edge_turns, split),
            kind,
            options,
            sequence,
        )
    };
    let forwards: Vec<usize> = (0..=last).collect();
    let Some((out, seen)) = in_order(&forwards)? else {
        return Ok(None);
    };
    let backwards: Vec<usize> = (0..=last).rev().collect();
    let Some((other, _)) = in_order(&backwards)? else {
        return Ok(None);
    };
    if !same_volume(out.volume(VOLUME_ACCURACY)?, other.volume(VOLUME_ACCURACY)?) {
        return Ok(None);
    }
    let made = with_body("separate_runs", &out, |_, b| {
        untagged_under(b, RUN_EDGE_ID)?;
        let mut made = Vec::new();
        for (i, f) in b.face_list().to_vec().into_iter().enumerate() {
            let marks: Vec<AttributeHandle> = b
                .entity_attributes(EntityRef::Face(f))
                .iter()
                .filter(|(_, a)| a.attribute_id() == RUN_MADE_ID)
                .map(|&(h, _)| h)
                .collect();
            if !marks.is_empty() {
                made.push(i);
            }
            for h in marks {
                b.remove_attribute(EntityRef::Face(f), h)?;
            }
        }
        Ok(Ok::<_, Error>(made))
    })??;
    if !body.take_from_unchanged(&out, seen) {
        return Err(Error::ChangedMeanwhile);
    }
    Ok(Some(made))
}

/// The blends of the runs `run_of` the edges of `body` at the native `places`, one after the other
/// in the order of `sequence`, on a copy: the copy, its faces marked ([`RUN_MADE_ID`]), and what
/// `body` was when it was taken. `None` as [`blend_a_run_at_a_time`].
///
/// # Errors
/// As [`blend_a_run_at_a_time`].
fn in_sequence(
    body: &Body,
    (places, run_of): (&[usize], &[usize]),
    (each, edge_turns, split): (&[f64], &[EdgeTurn], SplitEnds),
    kind: Blend,
    options: BlendOptions,
    sequence: &[usize],
) -> Result<Option<(Body, u64)>> {
    let (out, seen) = body.copy_counted()?;
    let was = with_body("separate_runs", &out, |_, b| {
        let native = b.edge_list().to_vec();
        let mut was = Vec::with_capacity(places.len());
        for (i, place) in places.iter().enumerate() {
            let Some(&e) = native.get(*place) else {
                return Ok(Err(Error::Exception));
            };
            was.push(edge_end_points(b, e)?);
            b.add_attribute(
                EntityRef::Edge(e),
                Attribute::application(RUN_EDGE_ID, Behavior::Copy, Picked(i)),
            )?;
        }
        Ok(Ok(was))
    })??;
    for run in sequence {
        let mine: Vec<usize> = (0..places.len())
            .filter(|&i| run_of.get(i) == Some(run))
            .collect();
        let Some(at) = whole_edges(&out, &mine, &was)? else {
            return Ok(None);
        };
        let of = |i: &usize| each.get(*i).copied().unwrap_or_default();
        let sizes: Vec<f64> = mine.iter().map(of).collect();
        let turns: Vec<EdgeTurn> = mine
            .iter()
            .filter_map(|&i| edge_turns.get(i).copied())
            .collect();
        let made = match blend_impl_in(
            &out,
            None,
            kind,
            &at,
            &sizes,
            &turns,
            &[],
            Corners::Filled,
            options,
            InTurn::No,
            split,
        ) {
            // (an edge a run takes away whole is the joint blend's to report)
            Ok(blended) if blended.dropped.contains(&true) => return Ok(None),
            Ok(blended) => blended.made,
            Err(e @ (Error::Cancelled | Error::OutOfFuel { .. } | Error::ChangedMeanwhile)) => {
                return Err(e)
            }
            Err(_) => return Ok(None),
        };
        if !mark_apart(&out, &made, kind)? {
            return Ok(None);
        }
    }
    Ok(Some((out, seen)))
}

/// Where the edges marked for `mine` are in `out`'s edge list now. `None` where one is not there
/// with the ends it had (`was`).
///
/// # Errors
/// The kernel's, reading the edges.
fn whole_edges(
    out: &Body,
    mine: &[usize],
    was: &[Option<[Vec3; 2]>],
) -> Result<Option<Vec<usize>>> {
    with_body("separate_runs", out, |_, b| {
        let edges = b.edge_list().to_vec();
        let mut at = Vec::with_capacity(mine.len());
        for &i in mine {
            let mut found = None;
            for (place, &e) in edges.iter().enumerate() {
                if picked_under(b, e, RUN_EDGE_ID).is_some_and(|(_, p)| p == i)
                    && same_ends(
                        edge_end_points(b, e)?,
                        was.get(i).copied().flatten(),
                        edge::tolerance(b, e)?,
                    )?
                {
                    found = Some(place);
                }
            }
            match found {
                Some(place) => at.push(place),
                None => return Ok(Ok(None)),
            }
        }
        Ok(Ok(Some(at)))
    })?
}

/// Marks the faces `made` of `out` as a run's. `false` where one of them shares an edge with a
/// face an earlier run made, or is one. A flat face is no round ([`is_round`]): it is ground a
/// round's end was carried on into, which several runs may stand on.
///
/// # Errors
/// The kernel's, reading and marking the faces.
fn mark_apart(out: &Body, made: &[usize], kind: Blend) -> Result<bool> {
    with_body("separate_runs", out, |_, b| {
        let faces = b.face_list().to_vec();
        let new: Vec<FaceId> = made.iter().filter_map(|&i| faces.get(i).copied()).collect();
        let blends = |b: &Brep, f: FaceId| matches!(kind, Blend::Chamfer) || is_round(b, f);
        let earlier = |b: &Brep, f: FaceId| {
            b.entity_attributes(EntityRef::Face(f))
                .iter()
                .any(|(_, a)| a.attribute_id() == RUN_MADE_ID)
        };
        for &e in b.edge_list() {
            let beside = edge::faces(b, e, None)?;
            let beside: Vec<FaceId> = beside.into_iter().filter(|&f| blends(b, f)).collect();
            let met = |&f: &FaceId| earlier(b, f) && (!new.contains(&f) || is_round(b, f));
            if beside.iter().any(|f| new.contains(f)) && beside.iter().any(met) {
                return Ok(Ok::<_, Error>(false));
            }
        }
        for f in new {
            b.add_attribute(
                EntityRef::Face(f),
                Attribute::application(RUN_MADE_ID, Behavior::Copy, TurnMade),
            )?;
        }
        Ok(Ok(true))
    })?
}

/// The run each of `picked` is in, from 0 in the order the runs are first met: edges that share a
/// vertex are in one.
///
/// # Errors
/// The kernel's, reading the edges.
fn runs(b: &Brep, picked: &[EdgeId]) -> solidcore::Result<Vec<usize>> {
    let mut ends: Vec<[Option<VertexId>; 2]> = Vec::with_capacity(picked.len());
    for &e in picked {
        ends.push([edge::start_vertex(b, e)?, edge::end_vertex(b, e)?]);
    }
    let meet = |a: &[Option<VertexId>; 2], b: &[Option<VertexId>; 2]| {
        a.iter().flatten().any(|v| b.contains(&Some(*v)))
    };
    let mut run_of: Vec<Option<usize>> = vec![None; picked.len()];
    let mut next = 0;
    for first in 0..picked.len() {
        if run_of.get(first).copied().flatten().is_some() {
            continue;
        }
        let mut reached = vec![first];
        while let Some(at) = reached.pop() {
            let Some(here) = ends.get(at) else { continue };
            if let Some(run) = run_of.get_mut(at) {
                *run = Some(next);
            }
            for (i, there) in ends.iter().enumerate() {
                if run_of.get(i) == Some(&None) && meet(here, there) {
                    reached.push(i);
                }
            }
        }
        next += 1;
    }
    Ok(run_of.into_iter().flatten().collect())
}
