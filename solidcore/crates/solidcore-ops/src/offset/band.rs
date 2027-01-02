//! Not upstream: a draft the local operation refuses, built from the kernel's plan
//! ([`solidcore::offset::draft::band`]): the bands between the faces and their drafted places,
//! cut into cells along the faces beside them, and the cells that lie on the faces taken off the
//! part or put on it. This module holds the order of the steps; it computes no geometry of its
//! own.

use solidcore::geom::attribute::{ids, Attribute, Behavior};
use solidcore::offset::draft::band::{
    cut_in_two, plan, walls_bound, Band, BandSweep, Bands, DraftBands, Outline,
};
use solidcore::offset::draft::Draft;
use solidcore::query::api_queries::face_point_clear_of_edges;
use solidcore::query::face::p1::{point_inside_face, point_on_face};
use solidcore::topology::face::p4::vertices as face_vertices;
use solidcore::topology::vertex::point as vertex_point;
use solidcore::{Brep, BrepId, EntityRef, FaceId, Point3, Vec3};
use solidcore_record::brep::Surface as RecordSurface;

use super::faces_of;
use super::run_out::or_as_refused;
use crate::body::{attribute_copies, Body, Contract};
use crate::boolean::{boolean, boolean_with, union_all};
use crate::order::Order;
use crate::session::with_body;
use crate::split::{split_body, surface_tool, Tool};
use crate::sweep::{extrude, revolve, Curve, DraftCorner};
use crate::{BooleanOp, Error, Result};

/// The mark of the faces of the part and of the bands while the cells are told apart, off every
/// face of the result: [`PICKED`], [`BOUND`], [`WALL`], or the place of the band whose side on its face it
/// is.
const BAND_ID: u64 = ids::USER_1 - 14;

/// The mark of a face to draft.
const PICKED: i64 = -1;

/// The mark of a band's own ends, which no cell on a drafted face has.
const BOUND: i64 = -2;

/// The mark of a curved face beside a drafted one.
const WALL: i64 = -3;

/// Whether the draft refused as `e` may be one the bands build: a drafted face passes one beside
/// it ([`crate::OffsetRefusal::may_pass_a_neighbour`]).
pub(super) fn may_build(e: &Error) -> bool {
    matches!(e, Error::OffsetRefused { why, .. } if why.may_pass_a_neighbour())
}

/// The share of its volume a cell is measured to, to tell its halves from itself.
const VOLUME_SHARE: f64 = 1e-3;

/// The faces `faces` of `body` (through `order`) drafted by `draft` ([`plan`]). Whether `body` was
/// given the result: `false`, `body` untouched, where the plan does not apply or a step of it is
/// refused, so the caller's own refusal stands.
///
/// # Errors
/// [`Error::Cancelled`] and [`Error::OutOfFuel`]; [`Error::ChangedMeanwhile`] where another call
/// changed `body` while the draft was built.
pub(super) fn draft_by_bands(
    body: &Body,
    order: &Order,
    faces: &[usize],
    draft: &Draft,
    contract: Contract,
) -> Result<bool> {
    let (snapshot, copied, seen) = body.copy_counted_with_order(order)?;
    match or_as_refused(|| drafted(snapshot, &copied, faces, draft, contract))? {
        Some(made) if body.take_from_unchanged(&made, seen) => Ok(true),
        Some(_) => Err(Error::ChangedMeanwhile),
        None => Ok(false),
    }
}

/// `body` drafted as [`draft_by_bands`]; `None` where the plan does not apply.
///
/// # Errors
/// Those of the plan, the sweeps, the cuts and the booleans.
fn drafted(
    body: Body,
    order: &Order,
    faces: &[usize],
    draft: &Draft,
    contract: Contract,
) -> Result<Option<Body>> {
    let planned = with_body("draft_by_bands", &body, |k, b| {
        let picked = match faces_of(b, order, faces) {
            Ok(picked) => picked,
            Err(e) => return Ok(Err(e)),
        };
        let Some(bands) = plan(k, b, &picked, draft)? else {
            return Ok(Ok(None));
        };
        let carried: Vec<(FaceId, Vec<Attribute>)> = picked
            .iter()
            .map(|&f| (f, attribute_copies(b, EntityRef::Face(f))))
            .collect();
        for &f in &picked {
            mark(b, f, PICKED)?;
        }
        for &f in &bands.walls {
            mark(b, f, WALL)?;
        }
        Ok(Ok::<_, Error>(Some((bands, carried, picked))))
    })??;
    let Some((plan, carried, picked)) = planned else {
        return Ok(None);
    };
    let part = body;
    let mut made = part.copy_counted()?.0;
    // (what comes off first: what goes on then lies on the part as it will be)
    for adds in [false, true] {
        for side in plan.sides.iter().filter(|s| s.adds == adds) {
            let Some(cells) = cells(&part, &picked, side, &plan, &carried)? else {
                return Ok(None);
            };
            let op = if adds {
                BooleanOp::Union
            } else {
                BooleanOp::Subtract
            };
            for cell in cells {
                let Some(next) = boolean_with(made, cell, op, contract)? else {
                    return Ok(None);
                };
                made = next;
            }
        }
    }
    let whole = with_body("draft_by_bands", &made, |_, b| {
        let mut whole = true;
        for f in b.face_list().to_vec() {
            if let Some(m) = mark_of(b, f) {
                // (a face left where it was is no draft)
                whole &= matches!(m, BOUND | WALL);
                unmark(b, f)?;
            }
        }
        Ok(Ok::<_, Error>(whole))
    })??;
    Ok(whole.then_some(made))
}

/// The cells of the bands of `side` that lie on the faces `picked` of `part`, which carry their
/// mark: in the part where the side comes off, in the air where it goes on. `None` where there is
/// none, and where one reaches a band's own end or round a curved face beside.
///
/// # Errors
/// Those of the sweeps, the cuts and the booleans.
fn cells(
    part: &Body,
    picked: &[FaceId],
    side: &Bands,
    plan: &DraftBands,
    carried: &[(FaceId, Vec<Attribute>)],
) -> Result<Option<Vec<Body>>> {
    let mut swept = Vec::with_capacity(side.bands.len());
    for (i, band) in side.bands.iter().enumerate() {
        let carries = carried.iter().find(|(f, _)| *f == band.face);
        let carries = carries.map_or(&[][..], |(_, a)| a.as_slice());
        swept.push(sweep(band, i, carries, plan.tolerance)?);
    }
    let bands = union_all(swept)?;
    let op = if side.adds {
        BooleanOp::Subtract
    } else {
        BooleanOp::Intersect
    };
    let Some(within) = boolean(bands, part.copy_counted()?.0, op)? else {
        return Ok(None);
    };
    let mut cells = pieces(within)?;
    for &beside in &side.beside {
        cells = parted(cells, &plane(beside, plan.span()), plan)?;
    }
    if !side.through.is_empty() {
        // (cutting along a curved surface is slow: only the cells that go on past the face)
        let (mut past, mut whole) = (Vec::new(), Vec::new());
        for cell in cells {
            if goes_on_past(&cell, part, side, plan)? {
                past.push(cell);
            } else {
                whole.push(cell);
            }
        }
        for &wall in &side.through {
            past = parted(past, &surface_tool(part, wall)?, plan)?;
        }
        whole.extend(past);
        cells = whole;
    }
    let mut kept = Vec::new();
    for cell in cells {
        match lies_on(&cell, part, picked, side, plan)? {
            // (the curved face's surface ends within the band)
            Lies::On if !side.through.is_empty() && goes_on_past(&cell, part, side, plan)? => {
                return Ok(None);
            }
            Lies::On => kept.push(cell),
            Lies::Off => {}
            Lies::Bounded => return Ok(None),
        }
    }
    Ok((!kept.is_empty()).then_some(kept))
}

/// `cells`, each that `tool` cuts in two as its pieces.
///
/// # Errors
/// Those of the cuts.
fn parted(cells: Vec<Body>, tool: &Tool, plan: &DraftBands) -> Result<Vec<Body>> {
    let mut cut = Vec::with_capacity(cells.len());
    for cell in cells {
        match split_body(&cell, tool)? {
            // (a plane that misses the cell leaves it whole on both sides)
            Some((behind, before)) if parts(&cell, [&behind, &before], plan.tolerance)? => {
                cut.extend(pieces(behind)?);
                cut.extend(pieces(before)?);
            }
            _ => cut.push(cell),
        }
    }
    Ok(cut)
}

/// Whether a cut gave `behind` and `before` as two parts of `cell`, not all of it twice.
///
/// # Errors
/// The kernel's errors from the corners and the volumes.
fn parts(cell: &Body, [behind, before]: [&Body; 2], tolerance: f64) -> Result<bool> {
    let outline = |body: &Body| {
        with_body("draft_by_bands", body, |_, b| {
            Ok(Ok::<_, Error>(Outline::of(b)?))
        })?
    };
    let sides = [outline(behind)?, outline(before)?];
    if let Some(told) = outline(cell)?.cut_in_two([&sides[0], &sides[1]], tolerance) {
        return Ok(told);
    }
    let [whole, one, other] = [cell, behind, before].map(|b| b.volume(VOLUME_SHARE));
    Ok(cut_in_two(whole?, [one?, other?]))
}

/// Whether a side of `cell` on a band's face is partly on that face of `part` and goes on past
/// it, as its corners tell: some are on the face and some are not.
///
/// # Errors
/// The kernel's errors from the points.
fn goes_on_past(cell: &Body, part: &Body, side: &Bands, plan: &DraftBands) -> Result<bool> {
    let corners = with_body("draft_by_bands", cell, |_, b| {
        let mut corners: Vec<(FaceId, Point3)> = Vec::new();
        for f in b.face_list().to_vec() {
            let place = mark_of(b, f).and_then(|m| usize::try_from(m).ok());
            if let Some(band) = place.and_then(|i| side.bands.get(i)) {
                for v in face_vertices(b, f, None, false, None)? {
                    corners.push((band.face, vertex_point(b, v)?));
                }
            }
        }
        Ok(Ok::<_, Error>(corners))
    })??;
    with_body("draft_by_bands", part, |k, b| {
        let (mut on, mut past) = (false, false);
        for (face, p) in corners {
            let here = point_on_face(k, b, face, p, plan.on_face())?.is_some();
            on |= here;
            past |= !here;
        }
        Ok(Ok::<_, Error>(on && past))
    })?
}

/// Where a cell lies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lies {
    /// On a face to draft.
    On,
    /// On none.
    Off,
    /// On one, and it reaches the band's own end, or round a curved face beside that ends: it is
    /// not what the draft takes off or puts on.
    Bounded,
}

/// Where `cell` lies: on a face of `part` to draft where a side of it is that face, or a part of
/// the band's side on it.
///
/// # Errors
/// The kernel's errors from the points of the faces and their classification.
fn lies_on(
    cell: &Body,
    part: &Body,
    picked: &[FaceId],
    side: &Bands,
    plan: &DraftBands,
) -> Result<Lies> {
    let (mut on, bounded, points) = with_body("draft_by_bands", cell, |k, b| {
        let (mut on, mut bounded, mut points) = (false, false, Vec::new());
        let mut walls = Vec::new();
        for f in b.face_list().to_vec() {
            match mark_of(b, f) {
                Some(PICKED) => on = true,
                Some(BOUND) => bounded = true,
                Some(WALL) => walls.push(f),
                Some(i) => {
                    let band = usize::try_from(i).ok().and_then(|i| side.bands.get(i));
                    if let Some(band) = band {
                        let near = band.on_face();
                        for reach in plan.well_inside() {
                            let id = BrepId::from_index(0);
                            if let Some(p) = face_point_clear_of_edges(k, b, id, f, near, reach)? {
                                points.push((band.face, p));
                                break;
                            }
                        }
                    }
                }
                None => {}
            }
        }
        bounded |= !walls_bound(k, b, &walls)?;
        Ok(Ok::<_, Error>((on, bounded, points)))
    })??;
    for (face, p) in points {
        if on {
            break;
        }
        on = picked.contains(&face)
            && with_body("draft_by_bands", part, |k, b| {
                Ok(Ok::<_, Error>(point_inside_face(
                    k,
                    b,
                    face,
                    p,
                    plan.tolerance,
                )?))
            })??;
    }
    Ok(match (on, bounded) {
        (false, _) => Lies::Off,
        (true, false) => Lies::On,
        (true, true) => Lies::Bounded,
    })
}

/// The band `band`, the one at the place `i`, as a solid: its side on its face marked with `i`,
/// its side on the drafted face carrying `carried`, its ends marked as bounds.
///
/// # Errors
/// Those of the sweep and the faces' lookup; [`Error::Exception`] for a band without those sides.
fn sweep(band: &Band, i: usize, carried: &[Attribute], tolerance: f64) -> Result<Body> {
    let a = |v: Vec3| [v.x, v.y, v.z];
    let [hinge, old, new] = band.section.map(|p: Point3| [p.x, p.y, p.z]);
    let sides =
        [(hinge, old), (old, new), (new, hinge)].map(|(start, end)| Curve::Line { start, end });
    let solid = match band.sweep {
        BandSweep::Along { direction, length } => {
            let corner = DraftCorner::default();
            extrude(&sides, a(direction), length, 0.0, corner, true)?
        }
        BandSweep::About { origin, axis, turn } => {
            revolve(&sides, [origin.x, origin.y, origin.z], a(axis), turn, true)?
        }
    };
    let place = i64::try_from(i).map_err(|_| Error::Argument)?;
    let found = with_body("draft_by_bands", &solid, |k, b| {
        let (mut face, mut drafted) = (false, false);
        for f in b.face_list().to_vec() {
            if point_on_face(k, b, f, band.on_drafted(), tolerance)?.is_some() {
                for attribute in carried {
                    b.add_attribute(EntityRef::Face(f), attribute.make_copy())?;
                }
                drafted = true;
            } else if point_on_face(k, b, f, band.on_face(), tolerance)?.is_some() {
                mark(b, f, place)?;
                face = true;
            } else {
                mark(b, f, BOUND)?;
            }
        }
        Ok(Ok::<_, Error>(face && drafted))
    })??;
    if found {
        Ok(solid)
    } else {
        Err(Error::Exception)
    }
}

/// The plane through a point with a unit normal, over `span` each way.
fn plane([at, normal]: [Vec3; 2], span: [f64; 2]) -> Tool {
    let a = |v: Vec3| [v.x, v.y, v.z];
    let [u, v] = solidcore::offset::draft::band::across(normal);
    Tool {
        surface: RecordSurface::Plane {
            origin: a(at),
            u_axis: a(u),
            v_axis: a(v),
        },
        domain: [span, span],
    }
}

/// Each solid of `body` as a body of its own, its faces with what they carry.
///
/// # Errors
/// The kernel's errors from the record and the attributes.
fn pieces(body: Body) -> Result<Vec<Body>> {
    let (record, order) = body.to_record()?;
    let regions = record.material_regions();
    if regions.len() < 2 {
        return Ok(vec![body]);
    }
    let held = body.lock();
    let mut out = Vec::with_capacity(regions.len());
    for region in regions {
        let part = record.part(&[region]).map_err(|_| Error::Exception)?;
        let (piece, made) = Body::from_record(&part.brep, true)?;
        if made.faces.len() != part.faces.len() {
            return Err(Error::Exception);
        }
        {
            let mut b = piece.lock();
            for (&f, &from) in made.faces.iter().zip(&part.faces) {
                let from = *order.faces.get(from as usize).ok_or(Error::Exception)?;
                for attribute in attribute_copies(&held, EntityRef::Face(from)) {
                    b.add_attribute(EntityRef::Face(f), attribute)
                        .map_err(|_| Error::Exception)?;
                }
            }
        }
        out.push(piece);
    }
    Ok(out)
}

/// Marks the face `f` with `value`.
fn mark(b: &mut Brep, f: FaceId, value: i64) -> solidcore::Result<()> {
    b.add_attribute(
        EntityRef::Face(f),
        Attribute::long(BAND_ID, value, Behavior::Copy),
    )?;
    Ok(())
}

/// The mark of the face `f`.
fn mark_of(b: &Brep, f: FaceId) -> Option<i64> {
    b.entity_attributes(EntityRef::Face(f))
        .iter()
        .find(|(_, a)| a.attribute_id() == BAND_ID)
        .and_then(|(_, a)| a.long_value())
}

/// Takes every mark off the face `f`.
fn unmark(b: &mut Brep, f: FaceId) -> solidcore::Result<()> {
    let marks: Vec<_> = b
        .entity_attributes(EntityRef::Face(f))
        .into_iter()
        .filter(|(_, a)| a.attribute_id() == BAND_ID)
        .map(|(h, _)| h)
        .collect();
    for h in marks {
        b.remove_attribute(EntityRef::Face(f), h)?;
    }
    Ok(())
}

#[cfg(test)]
// the expected volumes are worked out here by hand
#[allow(clippy::disallowed_methods)]
mod tests {
    use crate::blend::{blend, Blend, Corners};
    use crate::body::{make_box, make_cylinder, Body};
    use crate::boolean::boolean;
    use crate::offset::draft;
    use crate::sweep::{extrude, Curve, DraftCorner};
    use crate::test_corpus::kernel_order;
    use crate::{BooleanOp, CheckLevel};

    const HINGE: f64 = 10.0;

    /// A plate whose underside is z = 1 for y < 0 and steps down to z = 0.3 for y > 0, on a post
    /// from z = -3 up to it: the triangle (8.5, -1), (10, -1), (10, 0.5), whose slanted side is
    /// y = x - 9.5. The post's side x = 10 leans in by t to 1 above z = 0. The step y = 0, the
    /// ceiling z = 1 and the slanted side meet at x = 9.5, which the side passes for t > 0.5.
    fn part() -> Body {
        on_post(&[[8.5, -1.0], [HINGE, -1.0], [HINGE, 0.5]])
    }

    /// The plate of [`part`] on a post over the triangle `corners`.
    fn on_post(corners: &[[f64; 2]; 3]) -> Body {
        let plate = make_box([0.0, -5.0, 1.0], [20.0, 5.0, 4.0]).unwrap();
        let step = make_box([0.0, 0.0, 0.3], [20.0, 5.0, 1.0]).unwrap();
        posted(plate, step, BooleanOp::Union, corners)
    }

    /// `plate` and `step` combined by `op`, on a post over the triangle `corners`.
    fn posted(plate: Body, step: Body, op: BooleanOp, corners: &[[f64; 2]; 3]) -> Body {
        let at = |i: usize| {
            let [x, y] = corners[i % 3];
            [x, y, -3.0]
        };
        let sides: Vec<Curve> = (0..3)
            .map(|i| Curve::Line {
                start: at(i),
                end: at(i + 1),
            })
            .collect();
        let post = extrude(
            &sides,
            [0.0, 0.0, 1.0],
            5.0,
            0.0,
            DraftCorner::default(),
            true,
        )
        .unwrap();
        let plate = boolean(plate, step, op).unwrap().unwrap();
        boolean(plate, post, BooleanOp::Union).unwrap().unwrap()
    }

    /// The integral of `section`, at the distance t z the sides have moved in by at the height z,
    /// between the heights `from` and `to`, less that of the section before the draft.
    fn sum(t: f64, [from, to]: [f64; 2], section: &dyn Fn(f64) -> f64) -> f64 {
        let parts = 100_000;
        let step = (to - from) / f64::from(parts);
        (0..parts)
            .map(|i| t * (from + (f64::from(i) + 0.5) * step))
            .map(|d| (section(d) - section(0.0)) * step)
            .sum()
    }

    /// What the draft by `t` to 1 puts on less what it takes off: at the height z the side is at
    /// x = 10 - t z. Below z = 0.3 the post's section up to x is the whole triangle,
    /// (x - 8.5)^2 / 2; from there to z = 1 only its part y < 0 is before the side.
    fn change(t: f64) -> f64 {
        let whole = |d: f64| 0.5 * (1.5 - d) * (1.5 - d);
        let before_step = |d: f64| if d < 0.5 { 1.0 - d } else { whole(d) };
        sum(t, [-3.0, 0.3], &whole) + sum(t, [0.3, 1.0], &before_step)
    }

    /// Drafts the side x = 10 of the part `made` by t to 1 about z = 0, for t on both sides of the
    /// corner.
    fn passes_the_corner(made: &dyn Fn() -> Body) {
        for t in [0.3_f64, 0.7, 1.0] {
            let body = made();
            let before = body.volume(1e-10).unwrap();
            let faces = crate::pick::faces(&body, &[[HINGE, -0.5, -1.0]], 1e-3)
                .unwrap()
                .unwrap();
            let count = body.lock().face_list().len();
            let up = [0.0, 0.0, 1.0];
            let order = kernel_order(&body);
            draft(&body, &order, &faces, [0.0; 3], up, up, t.atan()).unwrap();
            let took = body.volume(1e-10).unwrap() - before;
            assert!(
                (took - change(t)).abs() < 1e-7,
                "{t}: {took}, not {}",
                change(t)
            );
            // past the corner the step's two pieces beside the post are one
            let joined = usize::from(t > 0.5);
            assert_eq!(body.lock().face_list().len(), count - joined, "{t}");
        }
    }

    /// A round boss of radius 9 on a plate, its top tipped by 1 in 2 about a line 28 before its
    /// axis. The top's low side comes to lie `deep` under the plate's top where the boss is that
    /// much lower than half of 28 + 9. The draft cuts the boss's own round, down into the plate
    /// too, and never the plate beside it: where it is refused the part stays as it was.
    #[test]
    fn a_round_boss_drafted_past_its_foot_does_not_cut_the_plate_beside_it() {
        for deep in [1e-4, 0.5, -1.0] {
            let high = 18.5 - deep;
            let plate = make_box([-50.0, -40.0, -20.0], [100.0, 80.0, 20.0]).unwrap();
            let boss = make_cylinder([0.0, 0.0, -10.0], 9.0, 10.0 + high).unwrap();
            let body = boolean(plate, boss, BooleanOp::Union).unwrap().unwrap();
            let before = body.volume(1e-10).unwrap();
            let top = crate::pick::faces(&body, &[[0.1, 0.2, high]], 1e-3)
                .unwrap()
                .unwrap();
            let y = [0.0, 1.0, 0.0];
            let angle = -0.5_f64.atan();
            let order = kernel_order(&body);
            let made = draft(&body, &order, &top, [0.0, 28.0, 0.0], y, y, angle);
            // (a cut of a hair into the plate may be refused)
            assert!(made.is_ok() || deep == 1e-4, "{deep}: {made:?}");
            // the top's middle is 14 lower
            let took = std::f64::consts::PI * 81.0 * 14.0;
            let want = if made.is_ok() { before - took } else { before };
            let after = body.volume(1e-10).unwrap();
            assert!((after - want).abs() < 1e-6, "{deep}: {after}, not {want}");
        }
    }

    #[test]
    fn a_drafted_side_passes_the_corner_of_a_step_and_a_ceiling() {
        passes_the_corner(&part);
    }

    /// The step cut out by a block far larger than the part: the planes of the step and the
    /// ceiling then start at that block's corners, far from the part.
    #[test]
    fn a_drafted_side_passes_the_corner_of_planes_that_start_far_from_the_part() {
        passes_the_corner(&|| {
            let plate = make_box([0.0, -5.0, 0.3], [20.0, 10.0, 4.7]).unwrap();
            let cut = make_box([-3e3, -4e3, -5e3], [5e3, 4e3, 5001.0]).unwrap();
            let corners = [[8.5, -1.0], [HINGE, -1.0], [HINGE, 0.5]];
            posted(plate, cut, BooleanOp::Subtract, &corners)
        });
    }

    /// The ceiling hollowed by a cylinder of radius 2 along x, its axis at y = -0.5, z = -1: over
    /// the post it is h(y) = (4 - (y + 0.5)^2)^(1/2) - 1 high. The side leans in under it, so the
    /// ceiling goes on by its own surface. At y and z the side takes off t z, or all of the
    /// post's width 0.5 - y there where that is less.
    #[test]
    fn a_drafted_side_passes_the_corner_of_a_step_and_a_hollow_ceiling() {
        let corners = [[8.5, -1.0], [HINGE, -1.0], [HINGE, 0.5]];
        let hollow = |y: f64| (4.0 - (y + 0.5) * (y + 0.5)).sqrt() - 1.0;
        for t in [0.3_f64, 0.7, 1.0] {
            let plate = make_box([0.0, -5.0, 0.9], [20.0, 5.0, 4.1]).unwrap();
            let pi = std::f64::consts::PI;
            let sides = [0.0, pi].map(|start| Curve::Arc {
                center: [-1.0, -0.5, -1.0],
                axis: [1.0, 0.0, 0.0],
                reference: [0.0, 1.0, 0.0],
                radius: 2.0,
                start,
                end: start + pi,
            });
            let along = [1.0, 0.0, 0.0];
            let tool = extrude(&sides, along, 30.0, 0.0, DraftCorner::default(), true).unwrap();
            let plate = boolean(plate, tool, BooleanOp::Subtract).unwrap().unwrap();
            let step = make_box([0.0, 0.0, 0.3], [20.0, 5.0, 4.7]).unwrap();
            let body = posted(plate, step, BooleanOp::Union, &corners);
            let before = body.volume(1e-10).unwrap();
            let faces = crate::pick::faces(&body, &[[HINGE, -0.5, -1.0]], 1e-3)
                .unwrap()
                .unwrap();
            let up = [0.0, 0.0, 1.0];
            let order = kernel_order(&body);
            draft(&body, &order, &faces, [0.0; 3], up, up, t.atan()).unwrap();
            assert!(body.check(CheckLevel::All).unwrap().is_valid(), "{t}");
            let took = body.volume(1e-10).unwrap() - before;
            let parts = 2000;
            let share = |i: i32| (f64::from(i) + 0.5) / f64::from(parts);
            let over = |y: f64| -> f64 {
                let high = hollow(y) - 0.3;
                let part = |i| (t * (0.3 + high * share(i))).min(0.5 - y);
                (0..parts).map(part).sum::<f64>() * high / f64::from(parts)
            };
            let above: f64 = (0..parts).map(|i| over(-share(i))).sum();
            let whole = |d: f64| 0.5 * (1.5 - d) * (1.5 - d);
            let want = sum(t, [-3.0, 0.3], &whole) - above / f64::from(parts);
            assert!((took - want).abs() < 1e-6, "{t}: {took}, not {want}");
        }
    }

    /// The same corner passed by a side that a round of radius 1 joins to a second side, y = -4:
    /// moved in by d, the post's section is a right triangle of legs 4.5 - 2 d without its
    /// corner outside the round, whose radius is 1 - d. Above the step it ends at y = 0, which
    /// leaves out a triangle of legs 0.5 - d while there is one.
    #[test]
    fn two_sides_and_the_round_between_them_pass_a_corner() {
        for t in [0.3_f64, 0.7] {
            let body = on_post(&[[5.5, -4.0], [HINGE, -4.0], [HINGE, 0.5]]);
            let edge = crate::pick::edges(&body, &[[HINGE, -4.0, -1.0]], 1e-3)
                .unwrap()
                .unwrap();
            blend(&body, Blend::Round, &edge, &[1.0], &[], Corners::Filled).unwrap();
            let before = body.volume(1e-10).unwrap();
            let on_round = 1.0 - 0.5_f64.sqrt();
            let at = [
                [HINGE, -2.0, -1.0],
                [HINGE - on_round, -4.0 + on_round, -1.0],
                [8.0, -4.0, -1.0],
            ];
            let faces = crate::pick::faces(&body, &at, 1e-3).unwrap().unwrap();
            let up = [0.0, 0.0, 1.0];
            draft(
                &body,
                &kernel_order(&body),
                &faces,
                [0.0; 3],
                up,
                up,
                t.atan(),
            )
            .unwrap();
            let took = body.volume(1e-10).unwrap() - before;
            let section = |d: f64| {
                let corner = (1.0 - std::f64::consts::FRAC_PI_4) * (1.0 - d) * (1.0 - d);
                0.5 * (4.5 - 2.0 * d) * (4.5 - 2.0 * d) - corner
            };
            let before_step = |d: f64| section(d) - 0.5 * (0.5 - d).max(0.0).powi(2);
            let want = sum(t, [-3.0, 0.3], &section) + sum(t, [0.3, 1.0], &before_step);
            assert!((took - want).abs() < 1e-7, "{t}: {took}, not {want}");
        }
    }

    /// The same with a slot of width 0.2 up the middle of the round, which parts it in two: the
    /// slot's floor is 0.2 outside the round's axis, and its walls and floor stay where they are.
    #[test]
    fn two_sides_and_a_round_a_slot_parts_pass_a_corner() {
        const HALF: f64 = 0.1;
        const FLOOR: f64 = 0.2;
        for t in [0.3_f64, 0.7] {
            let body = on_post(&[[5.5, -4.0], [HINGE, -4.0], [HINGE, 0.5]]);
            let edge = crate::pick::edges(&body, &[[HINGE, -4.0, -1.0]], 1e-3)
                .unwrap()
                .unwrap();
            blend(&body, Blend::Round, &edge, &[1.0], &[], Corners::Filled).unwrap();
            let half = 0.5_f64.sqrt();
            // (out from the round's axis and across the slot)
            let at = |out: f64, across: f64| {
                let [x, y] = [out + across, across - out].map(|v| v * half);
                [HINGE - 1.0 + x, -3.0 + y, -3.0]
            };
            let corners = [
                at(FLOOR, -HALF),
                at(3.0, -HALF),
                at(3.0, HALF),
                at(FLOOR, HALF),
            ];
            let sides: Vec<Curve> = (0..4)
                .map(|i| Curve::Line {
                    start: corners[i],
                    end: corners[(i + 1) % 4],
                })
                .collect();
            let up = [0.0, 0.0, 1.0];
            let slot = extrude(&sides, up, 4.0, 0.0, DraftCorner::default(), true).unwrap();
            let body = boolean(body, slot, BooleanOp::Subtract).unwrap().unwrap();
            let before = body.volume(1e-10).unwrap();
            let [near, far] = [0.5, 0.75_f64.sqrt()];
            let at = [
                [HINGE, -2.0, -1.0],
                [HINGE - 1.0 + far, -3.0 - near, -1.0],
                [HINGE - 1.0 + near, -3.0 - far, -1.0],
                [8.0, -4.0, -1.0],
            ];
            let faces = crate::pick::faces(&body, &at, 1e-3).unwrap().unwrap();
            let order = kernel_order(&body);
            draft(&body, &order, &faces, [0.0; 3], up, up, t.atan()).unwrap();
            let took = body.volume(1e-10).unwrap() - before;
            let section = |d: f64| {
                let r = 1.0 - d;
                let corner = (1.0 - std::f64::consts::FRAC_PI_4) * r * r;
                let slot = HALF * (r * r - HALF * HALF).sqrt() + r * r * (HALF / r).asin()
                    - 2.0 * HALF * FLOOR;
                0.5 * (4.5 - 2.0 * d) * (4.5 - 2.0 * d) - corner - slot
            };
            let before_step = |d: f64| section(d) - 0.5 * (0.5 - d).max(0.0).powi(2);
            let want = sum(t, [-3.0, 0.3], &section) + sum(t, [0.3, 1.0], &before_step);
            assert!((took - want).abs() < 1e-7, "{t}: {took}, not {want}");
        }
    }
}
