//! Not upstream (tangency-labs/solidcraft#20515): a concave round refused because its end on
//! the wall of an opening cut beside it overflows the edge where one of its faces meets that
//! wall ([`RoomReason::EndOverflowsSideEdge`]), built as the part is drawn: the round on the
//! part before the opening was cut, the opening then cut through it.
//!
//! The kernel plans it ([`solidcore::blend::past_opening`]: the opening's column, the
//! material of the round's two faces carried on across it, and of the faces the opening's walls
//! rise to); here the steps are built with the booleans: the part filled with that material
//! within the column, below those faces (the part's own outline), the part's curves the fill
//! cut at the column's sides joined again ([`join_run_on`]), the round on the filled part (the
//! picked edges and their run-on inside the column), and the column less the part as it was cut
//! away again. The column's sides are the opening's own walls, so nothing of the fill is left
//! outside the opening, and the round outside the column is the one on the part before the
//! opening was cut.
//!
//! A convex round that runs off its wall just before a flat end is built the same way on the part
//! carried on past that end ([`solidcore::blend::past_flat_end`], [`Past::FlatEnd`]).

use solidcore::blend::fill_past_rim::Piece;
use solidcore::blend::past_flat_end;
use solidcore::blend::past_opening::{edges_through, join_run_on, plan, PastOpening, Support};
use solidcore::blend::round_into_wall::{end_points, is_an_end};
use solidcore::geom::attribute::{ids, Attribute, AttributeHandle, AttributeHandlers, Behavior};
use solidcore::topology::brep::p5::remove_splits_of_one_surface;
use solidcore::{EntityRef, Vec3};
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2};

use super::{
    blend_expect, blend_impl_in, done, edge_point, Blend, BlendOptions, Corners, InTurn, SplitEnds,
    TURN_OVER_ANGLE,
};
use crate::measure::PointClass;
use crate::session::with_body;
use crate::sweep::Curve;
use crate::{Body, BooleanOp, Error, Result};

/// The attribute id of the faces the round on the filled part made, carried through the cut
/// that takes the fill away again; below [`super::FIRST_PASS_FACE_ID`].
const PAST_MADE_ID: u64 = ids::USER_1 - 8;

/// The mark of [`PAST_MADE_ID`].
#[derive(Debug, Clone, PartialEq)]
struct PastMade;

impl AttributeHandlers for PastMade {}

fn a3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn r3(v: Vec3) -> solidcore_record::Vec3 {
    solidcore_record::Vec3::new(v.x, v.y, v.z)
}

fn v2(q: [f64; 2]) -> Vec2 {
    Vec2::new(q[0], q[1])
}

/// The opening's column: its floor's outline extruded along the walls' direction, trimmed to the
/// void side of the floor when [`PastOpening::floor_bound`] is set.
fn column(p: &PastOpening) -> Result<Option<Body>> {
    let seg = |piece: &Piece| match *piece {
        Piece::Line { a, b } => Seg2::Line { a: v2(a), b: v2(b) },
        Piece::Arc {
            center,
            radius,
            start,
            sweep,
        } => Seg2::Arc {
            center: v2(center),
            radius,
            start,
            sweep,
        },
    };
    let mut loops = p.profile.iter().map(|l| Loop2 {
        segs: l.iter().map(seg).collect(),
    });
    let Some(outer) = loops.next() else {
        return Err(Error::Exception);
    };
    let region = Region2 {
        outer,
        holes: loops.collect(),
    };
    let [origin, x, y] = p.frame;
    let col = crate::prism::extrude_planar_regions(
        &Plane {
            origin: r3(origin),
            x: r3(x),
            y: r3(y),
        },
        &[region],
        p.levels[0],
        p.levels[1],
    )?;
    match p.floor_bound {
        Some(bound) => within(&col, bound),
        None => Ok(Some(col)),
    }
}

/// The connected solid of `tool` that holds `beyond`, when `tool` has more than one lump: an
/// opening's cut-back never removes a disconnected pocket of space on the far side of a thin
/// wall or past another flange of the part.
fn opening_lump(tool: Body, beyond: [f64; 3]) -> Result<Option<Body>> {
    if tool.solid_count()? <= 1 {
        return Ok(Some(tool));
    }
    let (record, _) = tool.to_record()?;
    for r in record.material_regions() {
        let part = record.part(&[r]).map_err(|_| Error::Exception)?;
        let (lump, _) = Body::from_record(&part.brep, false)?;
        if lump.classify_point(beyond)? == PointClass::Inside {
            return Ok(Some(lump));
        }
    }
    Ok(None)
}

/// The material of one of the round's faces carried on, within `column`: `None` where a
/// boolean gives nothing.
fn within(column: &Body, s: Support) -> Result<Option<Body>> {
    match s {
        Support::Behind {
            origin,
            x,
            y,
            outline,
            from,
            to,
        } => {
            let behind = crate::prism::extrude_planar_regions(
                &Plane {
                    origin: r3(origin),
                    x: r3(x),
                    y: r3(y),
                },
                &[Region2 {
                    outer: Loop2::polygon(&outline.map(v2)),
                    holes: Vec::new(),
                }],
                from,
                to,
            )?;
            crate::boolean::boolean(column.copy()?, behind, BooleanOp::Intersect)
        }
        Support::Turned {
            axis_from,
            rim_from,
            rim_to,
            axis_to,
            axis,
            inside,
        } => {
            let line = |p: Vec3, q: Vec3| Curve::Line {
                start: a3(p),
                end: a3(q),
            };
            // a rim at the axis (a cone's apex, given as the axis point itself) closes the
            // profile there
            let corners = [axis_from, rim_from, rim_to, axis_to];
            let mut points: Vec<Vec3> = Vec::with_capacity(4);
            for p in corners {
                if points.last().is_none_or(|q| *q != p) {
                    points.push(p);
                }
            }
            let profile: Vec<Curve> = (0..points.len())
                .filter_map(|i| {
                    let (p, q) = (points.get(i)?, points.get((i + 1) % points.len())?);
                    (p != q).then(|| line(*p, *q))
                })
                .collect();
            let turned = crate::sweep::revolve(
                &profile,
                a3(axis_from),
                a3(axis),
                std::f64::consts::TAU,
                true,
            )?;
            let op = if inside {
                BooleanOp::Intersect
            } else {
                BooleanOp::Subtract
            };
            crate::boolean::boolean(column.copy()?, turned, op)
        }
    }
}

/// Merges the faces carried on into `columns` with the part's own in `filled`: the union keeps
/// the edge between two pieces of a cylinder where one is held as a spline, and a round's wall is
/// not to end there. Only edges and vertices on the columns are taken out; the part's own stay.
///
/// # Errors
/// The kernel's, reading the edges and merging the faces.
fn faces_run_on(filled: &Body, columns: &[Body]) -> Result<()> {
    let (mids, points) = with_body("round_past_opening", filled, |k, b| {
        let mut mids = Vec::new();
        for e in b.edge_list().to_vec() {
            mids.push(edge_point(k, b, e)?);
        }
        let mut points = Vec::new();
        for v in b.vertex_list().to_vec() {
            points.push(Some(a3(solidcore::topology::vertex::point(b, v)?)));
        }
        Ok(Ok::<_, Error>((mids, points)))
    })??;
    let off = |q: &Option<[f64; 3]>| -> Result<bool> {
        let Some(q) = *q else { return Ok(true) };
        for col in columns {
            if col.classify_point(q)? != PointClass::Outside {
                return Ok(false);
            }
        }
        Ok(true)
    };
    let edges_off = mids.iter().map(off).collect::<Result<Vec<_>>>()?;
    let points_off = points.iter().map(off).collect::<Result<Vec<_>>>()?;
    with_body("round_past_opening", filled, |k, b| {
        let kept: Vec<_> = b
            .edge_list()
            .iter()
            .zip(&edges_off)
            .filter_map(|(&e, &off)| off.then_some(e))
            .collect();
        let fixed: Vec<_> = b
            .vertex_list()
            .iter()
            .zip(&points_off)
            .filter_map(|(&v, &off)| off.then_some(v))
            .collect();
        remove_splits_of_one_surface(k, b, Some(&kept), Some(&fixed))?;
        b.refresh_cached_topology();
        Ok(Ok::<_, Error>(()))
    })?
}

/// What the round is carried on past.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Past {
    /// A concave round, past the opening its end lies on the wall of.
    Opening,
    /// A convex round, past the flat face it ends on beside a smooth edge of its wall
    /// ([`solidcore::blend::past_flat_end`]), by this many radii.
    FlatEnd(f64),
}

/// The concave round of `each` (one radius) on the edges at `edges` of `body` (through
/// `order`), refused as overflowing its end on an opening's wall, built as the module says (or a convex one
/// past its flat end: `past`).
/// `body` takes the result; the faces the round made, by index in its face list. `None`,
/// `body` untouched, where the kernel plans no such end, a boolean gives nothing, the edges are
/// not found again on the filled part, one of them runs on past the openings there into an edge
/// that was not picked, or the round there is refused.
///
/// # Errors
/// The round's cancellation, the session running out of fuel, and [`Error::ChangedMeanwhile`]
/// where `body` changed while this was built.
pub(super) fn round_past_opening(
    body: &Body,
    order: Option<&crate::Order>,
    edges: &[usize],
    each: &[f64],
    options: BlendOptions,
    split: SplitEnds,
    past: Past,
) -> Result<Option<Vec<usize>>> {
    let Some(&radius) = each.first() else {
        return Ok(None);
    };
    if each.iter().any(|&r| r != radius) {
        return Ok(None);
    }
    let (snapshot, copied_order, seen) = if let Some(o) = order {
        let (copy, mapped, seen) = body.copy_counted_with_order(o)?;
        (copy, Some(mapped), seen)
    } else {
        let (copy, seen) = body.copy_counted()?;
        (copy, None, seen)
    };
    let planned = with_body("round_past_opening", &snapshot, |k, b| {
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
        let plans = match past {
            Past::Opening => plan(k, b, &picked, radius)?,
            Past::FlatEnd(by) => past_flat_end::plan(k, b, &picked, radius, by)?,
        };
        let Some(plans) = plans else {
            return Ok(Ok(None));
        };
        let mut mids = Vec::with_capacity(picked.len());
        for &e in &picked {
            match edge_point(k, b, e)? {
                Some(p) => mids.push(p),
                None => return Ok(Ok(None)),
            }
        }
        let expect = blend_expect(k, b, options.contract)?.judged_by(options.judge);
        let ends = end_points(b, &picked)?;
        Ok(Ok::<_, Error>(Some((plans, mids, ends, expect))))
    })??;
    let Some((plans, mids, ends, expect)) = planned else {
        return Ok(None);
    };
    // the part filled within each column with its round's two faces' material, and the
    // column less the part (what the opening took), cut away again at the end
    let mut filled = snapshot.copy()?;
    let mut columns = Vec::with_capacity(plans.len());
    let mut tools = Vec::with_capacity(plans.len());
    for p in &plans {
        let Some(col) = column(p)? else {
            return Ok(None);
        };
        // the end lies on the opening's wall: a step past it is in the opening; (T-7369) an end
        // the plan reads as an opening's that is none (a closed corner of the part, the step
        // past it in the part) is left to the round as it is
        if snapshot.classify_point(a3(p.beyond))? != PointClass::Outside
            || col.classify_point(a3(p.beyond))? != PointClass::Inside
        {
            continue;
        }
        'support: for &s in &p.supports {
            // (T-7369) a face whose material the column does not reach (the wall a pocket's
            // rim only touches) fills nothing
            let Some(mut fill) = within(&col, s)? else {
                continue;
            };
            // below the part's top over the opening
            for &lid in &p.lids {
                let Some(under) = within(&fill, lid)? else {
                    continue 'support;
                };
                fill = under;
            }
            let Some(joined) = crate::boolean::boolean(filled, fill, BooleanOp::Union)? else {
                return Ok(None);
            };
            filled = joined;
        }
        let Some(tool) =
            crate::boolean::boolean(col.copy()?, snapshot.copy()?, BooleanOp::Subtract)?
        else {
            return Ok(None);
        };
        let Some(tool) = opening_lump(tool, a3(p.beyond))? else {
            return Ok(None);
        };
        columns.push(col);
        tools.push(tool);
    }
    if columns.is_empty() {
        return Ok(None);
    }
    if matches!(past, Past::FlatEnd(_)) {
        faces_run_on(&filled, &columns)?;
    }
    // the part's curves the fill cut at the columns' sides, joined again
    let points = with_body("round_past_opening", &filled, |_, b| {
        let mut out = Vec::new();
        for v in b.vertex_list().to_vec() {
            out.push(a3(solidcore::topology::vertex::point(b, v)?));
        }
        Ok(Ok::<_, Error>(out))
    })??;
    let mut on_column = Vec::new();
    for (i, q) in points.into_iter().enumerate() {
        for col in &columns {
            if col.classify_point(q)? != PointClass::Outside {
                on_column.push(i);
                break;
            }
        }
    }
    with_body("round_past_opening", &filled, |k, b| {
        let list = b.vertex_list().to_vec();
        let at: Vec<_> = on_column
            .iter()
            .filter_map(|&i| list.get(i).copied())
            .collect();
        join_run_on(k, b, &at)?;
        Ok(Ok::<_, Error>(()))
    })??;
    // the picked edges on the filled part, and their run-on within the columns
    let tolerance = plans.iter().map(|p| p.tolerance).fold(0.0_f64, f64::max);
    let found = with_body("round_past_opening", &filled, |k, b| {
        let native = b.edge_list().to_vec();
        let mut at = Vec::new();
        let mut on = Vec::new();
        for m in &mids {
            let through = edges_through(k, b, Vec3::new(m[0], m[1], m[2]), tolerance)?;
            if through.is_empty() {
                return Ok(Ok::<_, Error>(None));
            }
            for e in through {
                if let Some(i) = native.iter().position(|&n| n == e) {
                    if !at.contains(&i) {
                        at.push(i);
                        on.push(e);
                    }
                }
            }
        }
        Ok(Ok(Some((at, end_points(b, &on)?))))
    })??;
    let Some((mapped, run_to)) = found else {
        return Ok(None);
    };
    // (#38092) an opening across an edge parts it in two, and the fill joins them again: a piece
    // that was not picked stays sharp, so where a picked edge now runs on past the opening into
    // one, the round is not built here
    for q in run_to {
        if is_an_end(q, &ends, tolerance) {
            continue;
        }
        let mut within = false;
        for col in &columns {
            within = within || col.classify_point(a3(q))? != PointClass::Outside;
        }
        if !within {
            return Ok(None);
        }
    }
    let chain = crate::blend::tangent_chain(&filled, None, &mapped, &[], TURN_OVER_ANGLE)?;
    let mut at = mapped.clone();
    for &i in &chain.members {
        if at.contains(&i) {
            continue;
        }
        let mid = with_body("round_past_opening", &filled, |k, b| {
            let Some(&e) = b.edge_list().get(i) else {
                return Ok(Ok::<_, Error>(None));
            };
            Ok(Ok(edge_point(k, b, e)?))
        })??;
        let Some(mid) = mid else {
            continue;
        };
        let mut inside = false;
        for col in &columns {
            // the edges past a flat end lie on the column's sides, which carry the wall on
            let at = col.classify_point(mid)?;
            if at == PointClass::Inside
                || (matches!(past, Past::FlatEnd(_)) && at != PointClass::Outside)
            {
                inside = true;
                break;
            }
        }
        if inside {
            at.push(i);
        }
    }
    let sizes = vec![radius; at.len()];
    // the caller's judge is asked of the body it keeps, the openings cut again ([`done`]
    // below), not of the filled part the round is built on
    let inner = BlendOptions {
        judge: None,
        ..options
    };
    let rounded = match blend_impl_in(
        &filled,
        None,
        Blend::Round,
        &at,
        &sizes,
        &[],
        &[],
        Corners::Filled,
        inner,
        InTurn::Yes,
        split,
    ) {
        Ok(made) => made.made,
        Err(e @ (Error::Cancelled | Error::OutOfFuel { .. })) => return Err(e),
        Err(_) => return Ok(None),
    };
    with_body("round_past_opening", &filled, |_, b| {
        let faces = b.face_list().to_vec();
        for i in &rounded {
            if let Some(&f) = faces.get(*i) {
                b.add_attribute(
                    EntityRef::Face(f),
                    Attribute::application(PAST_MADE_ID, Behavior::Copy, PastMade),
                )?;
            }
        }
        Ok(Ok::<_, Error>(()))
    })??;
    // the openings cut again
    let mut out = filled;
    for tool in tools {
        let Some(cut) = crate::boolean::boolean(out, tool, BooleanOp::Subtract)? else {
            return Ok(None);
        };
        out = cut;
    }
    // (T-7369) where the opening's rim touches the chain, its wall and the round both run
    // tangent to the round's other face at the touch, and the curve they meet in turns sharply
    // there: the edge is split at that turn, exactly ([`crate::heal::heal_curve_cusps`], which
    // keeps the body where it passes the check or nothing is better). The heal only ever helps:
    // where it fails, the unhealed body goes on to the same finish check as before it was added
    // (a stop still stops)
    let note = crate::session::note();
    let healed = out
        .to_record()
        .and_then(|(_, cut_order)| crate::heal::heal_curve_cusps(&out, &cut_order));
    match healed {
        Ok((Some(healed), _)) => out = healed.body,
        Ok((None, _)) => {}
        Err(e @ (Error::Cancelled | Error::OutOfFuel { .. } | Error::ChangedMeanwhile)) => {
            return Err(e)
        }
        Err(_) => crate::session::note_back(note),
    }
    let made = with_body("round_past_opening", &out, |k, b| {
        if let Err(e) = done(k, b, expect, options.contract)? {
            return Ok(Err(e));
        }
        let mut made = Vec::new();
        for (i, f) in b.face_list().to_vec().into_iter().enumerate() {
            let marks: Vec<AttributeHandle> = b
                .entity_attributes(EntityRef::Face(f))
                .iter()
                .filter(|(_, a)| a.attribute_id() == PAST_MADE_ID)
                .map(|&(h, _)| h)
                .collect();
            if !marks.is_empty() {
                made.push(i);
            }
            for h in marks {
                b.remove_attribute(EntityRef::Face(f), h)?;
            }
        }
        if made.is_empty() {
            return Ok(Ok(None));
        }
        Ok(Ok(Some(made)))
    })??;
    let Some(made) = made else {
        return Ok(None);
    };
    if !body.take_from_unchanged(&out, seen) {
        return Err(Error::ChangedMeanwhile);
    }
    Ok(Some(made))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use solidcore::blend::past_opening::runs_on_through;

    /// The foot of an upright 10 x 10 x 5 block standing on a 20 x 20 x 2 plate, two of its
    /// edges picked as an L. At their common vertex V = (5, 5, 2) three faces meet, the plate's
    /// top and the block's two walls, but there is no opening: the chain turns there from one
    /// wall to the other. Only a vertex where the chain runs on between the same two faces, the
    /// third face an opening's wall (T-7369), is planned like an end: V is not, and no plan ends
    /// there.
    #[test]
    #[allow(clippy::disallowed_methods)] // the test's own point matching, not ops geometry
    fn an_l_turn_of_a_wall_foot_is_not_planned_as_an_opening() {
        crate::session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())
            .unwrap();
        let plate = crate::make_box([0.0; 3], [20.0, 20.0, 2.0]).unwrap();
        let upright = crate::make_box([5.0, 5.0, 2.0], [10.0, 10.0, 5.0]).unwrap();
        let body = boolean(plate, upright, BooleanOp::Union).unwrap().unwrap();
        let ends = with_body("an_l_turn", &body, |k, b| {
            let near = |p: Vec3, q: [f64; 3]| p.distance(Vec3::new(q[0], q[1], q[2])) < 1e-9;
            let (v, x, y) = ([5.0, 5.0, 2.0], [15.0, 5.0, 2.0], [5.0, 15.0, 2.0]);
            let mut chain = Vec::new();
            let mut turn = None;
            for e in b.edge_list().to_vec() {
                let (Some(s), Some(t)) = (
                    solidcore::topology::edge::start_vertex(b, e)?,
                    solidcore::topology::edge::end_vertex(b, e)?,
                ) else {
                    continue;
                };
                let (p, q) = (b.vertex(s)?.point, b.vertex(t)?.point);
                let along = |a: [f64; 3], c: [f64; 3]| {
                    (near(p, a) && near(q, c)) || (near(p, c) && near(q, a))
                };
                if along(v, x) || along(v, y) {
                    chain.push(e);
                    turn = Some(if near(p, v) { s } else { t });
                }
            }
            assert_eq!(chain.len(), 2);
            let turn = turn.unwrap();
            assert_eq!(solidcore::topology::vertex::faces(b, turn)?.len(), 3);
            assert!(
                !runs_on_through(b, turn, &chain)?,
                "the L's turn read as a run-on"
            );
            let plans = plan(k, b, &chain, 1.0)?.unwrap_or_default();
            Ok(vec![plans
                .iter()
                .map(|p| [p.end.x, p.end.y, p.end.z])
                .collect::<Vec<[f64; 3]>>()])
        })
        .unwrap();
        for end in &ends[0] {
            let at_v = Vec3::new(end[0], end[1], end[2]).distance(Vec3::new(5.0, 5.0, 2.0)) < 1e-6;
            assert!(!at_v, "a plan ends at the L's turn: {ends:?}");
        }
    }
    /// The valley of two slopes z = x/2 and z = y/2, of a plate cut off at x + y = 4, runs up to
    /// an opening, symmetric about the valley's plane x = y. Its corner at (6, 6) is broken by
    /// 0.2, and the walls x = 6 and y = 6 beside that break end at 6.6, where the opening widens
    /// by 1.5. The round along the valley is wider than all of these: it ends on the break, on the
    /// walls beside it and on the next ones, five walls in all.
    ///
    /// With u along and w across the valley seen from above, a vertical section across it is the
    /// V of slope k = 1/(2 q) each way, q the root of 2, at every u, and the ball's cylinder an
    /// ellipse of half axes r across and m = r (1 + k^2)^(1/2) up. They touch at w = r sin t,
    /// tan t = k r / m, so the fill is (k r sin t + m cos t) - m (1 - w^2/r^2)^(1/2) - k |w| high.
    /// It runs from u = 4 / q to 12.2 / q before the break, |w| <= 0.2 / q, to 6 q + |w| before
    /// the walls beside it, |w| <= 0.6 / q, and to 6.6 q - |w| before the next ones.
    #[test]
    fn a_round_ends_on_a_narrow_break_and_the_short_walls_beside_it() {
        use crate::blend::blend;
        use crate::blend::round_into_wall::swept;
        use crate::sweep::Curve;
        let prism = |points: &[[f64; 3]], along: solidcore::Vec3, length: f64| {
            let sides: Vec<Curve> = (0..points.len())
                .map(|i| Curve::Line {
                    start: points[i],
                    end: points[(i + 1) % points.len()],
                })
                .collect();
            swept(&sides, along, length).unwrap()
        };
        let slope = |turn: bool| {
            let at = |[a, z]: [f64; 2]| if turn { [12.0, a, z] } else { [a, 0.0, z] };
            let section = [[0.0, -2.0], [12.0, -2.0], [12.0, 6.0], [0.0, 0.0]].map(at);
            let along = if turn {
                solidcore::Vec3::new(-1.0, 0.0, 0.0)
            } else {
                solidcore::Vec3::new(0.0, 1.0, 0.0)
            };
            prism(&section, along, 12.0)
        };
        let up = solidcore::Vec3::new(0.0, 0.0, 1.0);
        let start = [[-1.0, -1.0, -3.0], [5.0, -1.0, -3.0], [-1.0, 5.0, -3.0]];
        let opening = [
            [6.2, 6.0],
            [6.6, 6.0],
            [6.6, 4.5],
            [13.0, 4.5],
            [13.0, 13.0],
            [4.5, 13.0],
            [4.5, 6.6],
            [6.0, 6.6],
            [6.0, 6.2],
        ]
        .map(|[x, y]| [x, y, -3.0]);
        let mut part = boolean(slope(false), slope(true), BooleanOp::Union)
            .unwrap()
            .unwrap();
        for cut in [&start[..], &opening[..]] {
            part = boolean(part, prism(cut, up, 12.0), BooleanOp::Subtract)
                .unwrap()
                .unwrap();
        }
        let q = 2.0_f64.sqrt();
        let k = 0.5 / q;
        for r in [1.5, 2.0] {
            let body = part.copy().unwrap();
            let before = body.volume(1e-10).unwrap();
            let edges = crate::pick::edges(&body, &[[4.0, 4.0, 2.0]], 1e-3)
                .unwrap()
                .unwrap();
            let made = blend(&body, Blend::Round, &edges, &[r], &[], Corners::Filled)
                .unwrap_or_else(|e| panic!("radius {r}: {e:?}"))
                .made;
            assert!(!made.is_empty(), "radius {r}");
            let m = r * (1.0 + k * k).sqrt();
            let t = (k * r / m).atan();
            let high =
                |w: f64| k * r * t.sin() + m * t.cos() - m * (1.0 - (w / r).powi(2)).sqrt() - k * w;
            let long = |w: f64| (12.2 / q).max(6.0 * q + w).min(6.6 * q - w) - 4.0 / q;
            // by Simpson's rule between the walls' corners
            let part = |a: f64, z: f64| {
                let h = (z - a) / 2000.0;
                (0..=2000)
                    .map(|i| {
                        let w = a + h * f64::from(i);
                        let weight = match i {
                            0 | 2000 => 1.0,
                            i if i % 2 == 1 => 4.0,
                            _ => 2.0,
                        };
                        weight * high(w) * long(w) * h / 3.0
                    })
                    .sum::<f64>()
            };
            let ends = [0.0, 0.2 / q, 0.6 / q, r * t.sin()];
            let want = 2.0 * ends.windows(2).map(|e| part(e[0], e[1])).sum::<f64>();
            let filled = body.volume(1e-10).unwrap() - before;
            assert!(
                (filled - want).abs() < 1e-6,
                "radius {r}: {filled}, not {want}"
            );
        }
    }
}
