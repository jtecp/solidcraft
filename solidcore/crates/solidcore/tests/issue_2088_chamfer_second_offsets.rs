//! #2088 (the fork's tangency-labs/smlib `f653ac9`, `pOptSecondRadii` on
//! `SmFilletExecutive::SetFilletParameters`): a chamfer with a second offset per edge goes
//! through `SetFilletParameters`, so it reaches the vertex-fan split (WR-665) as a fillet
//! does.
//!
//! The part is WR-665's up-down joined squares: the cube [-10, 10]^3 less the octants
//! [0, 10]^3 and [-10, 0]^3 (V = 6000). The two concave edges on the line x = y = 0
//! (z -10..0 and z 0..10) meet at the origin, a vertex of two fans of faces. A linear
//! constant-radius blend with offsets a and b on a right-angled concave edge of length 10
//! adds a triangular prism of legs a and b: `a * b / 2 * 10`. So both edges chamfered
//! 1 x 1 give 6010 (SMLib at the fork's 26cc451: 6009.999999999998) and 1 x 2 give 6020.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)] // test helpers

use solidcore::blend::fillet_executive::session::FilletSession;
use solidcore::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use solidcore::boolean::api_brep::boolean_difference;
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::mass::integrator::properties::{brep_volume, PropertyAttributes};
use solidcore::primitive::api_primitives::create_box;
use solidcore::topology::{edge, vertex, EdgeId};
use solidcore::{Brep, Kernel, Point3};

fn volume(k: &Kernel, b: &mut Brep) -> f64 {
    b.refresh_cached_topology();
    let store = AttributeStore::default();
    let attrs = PropertyAttributes {
        store: &store,
        key_of: &|_| ObjectKey(0),
    };
    brep_volume(k, b, 1e-8, &attrs).unwrap()
}

/// The cube [-10, 10]^3 less the octants [0, 10]^3 and [-10, 0]^3.
fn up_down_squares(k: &mut Kernel) -> Brep {
    let p = Point3::new;
    let cube = create_box(k, p(-10.0, -10.0, -10.0), 20.0, 20.0, 20.0).unwrap();
    let up = create_box(k, p(0.0, 0.0, 0.0), 10.0, 10.0, 10.0).unwrap();
    let down = create_box(k, p(-10.0, -10.0, -10.0), 10.0, 10.0, 10.0).unwrap();
    let once = boolean_difference(k, cube, up).unwrap();
    boolean_difference(k, once, down).unwrap()
}

/// The two edges on the line x = y = 0, sorted.
fn axis_edges(b: &Brep) -> Vec<EdgeId> {
    let on_axis = |q: Point3| q.x.abs() < 1e-9 && q.y.abs() < 1e-9;
    let mut out: Vec<EdgeId> = b
        .edges()
        .ids()
        .filter(|&e| {
            let (s, t) = edge::start_end_vertices(b, e).unwrap();
            let s = vertex::point(b, s.unwrap()).unwrap();
            let t = vertex::point(b, t.unwrap()).unwrap();
            on_axis(s) && on_axis(t) && s.distance(t) > 1e-9
        })
        .collect();
    out.sort();
    out
}

/// Chamfers the axis edges `which` with first offset 1 and second offset `second`
/// through `SetFilletParameters`' second radii; `Err` is the fillet error code.
fn chamfer(which: &[usize], second: f64) -> Result<f64, i32> {
    let mut k = Kernel::default();
    let mut b = up_down_squares(&mut k);
    let all = axis_edges(&b);
    assert_eq!(all.len(), 2);
    let ids: Vec<EdgeId> = which.iter().map(|&i| all[i]).collect();
    let mut s = FilletSession::new(&mut k, &mut b).unwrap();
    s.prepare_per_edge_constant_radius_with_second(
        &mut k,
        &ids,
        &[1.0],
        &vec![second; ids.len()],
        &[FilletSurfaceGeneratorType::Linear],
        1,
        1.0,
    )
    .unwrap();
    if s.do_fillet(&mut k).is_err() {
        return Err(s.error_info().code);
    }
    drop(s);
    Ok(volume(&k, &mut b))
}

fn assert_close(v: f64, want: f64) {
    assert!((v - want).abs() <= 1e-9 * want, "{v} vs {want}");
}

/// The issue's case: both axis edges chamfered 1 x 1. Upstream the corner at the origin
/// fails (`SM_FILERR_MAKE_TOPOLOGY`, code 3, as #2088 reports); each fan is its own
/// corner.
#[test]
fn issue_2088_joined_squares_chamfer_1x1() {
    assert_close(chamfer(&[0, 1], 1.0).unwrap(), 6010.0);
}

/// Unequal setbacks, 1 x 2: each prism is 1 * 2 / 2 * 10.
#[test]
fn issue_2088_joined_squares_chamfer_1x2() {
    assert_close(chamfer(&[0, 1], 2.0).unwrap(), 6020.0);
}

/// WR-665's one-edge variant as a two-distance chamfer: one fan blended.
#[test]
fn issue_2088_one_axis_edge_chamfer() {
    for which in [0, 1] {
        assert_close(chamfer(&[which], 1.0).unwrap(), 6005.0);
        assert_close(chamfer(&[which], 2.0).unwrap(), 6010.0);
    }
}

/// The fork's size check: a second-radius list that is not one per edge is invalid input.
#[test]
fn issue_2088_second_radii_size_mismatch() {
    let mut k = Kernel::default();
    let mut b = up_down_squares(&mut k);
    let ids = axis_edges(&b);
    let mut s = FilletSession::new(&mut k, &mut b).unwrap();
    let err = s
        .prepare_per_edge_constant_radius_with_second(
            &mut k,
            &ids,
            &[1.0],
            &[1.0],
            &[FilletSurfaceGeneratorType::Linear],
            1,
            1.0,
        )
        .unwrap_err();
    // the status, not the variant: a typed blend failure replaced the `Upstream` (#13790)
    assert_eq!(
        solidcore::error::upstream_status(&err),
        Some(solidcore::error::SM_ERR_INVALID_INPUT),
        "{err:?}"
    );
}

// ---- #2486: chamfers as their definitions, the chord of order 0 -------------------------

use solidcore::blend::fillet_executive::api::chamfer_fillet;
use solidcore::math::Vec3;
use solidcore::surface::procedural_blend::chamfer::{ChamferDefinition, ChamferSize};
use solidcore::surface::procedural_blend::convert::{exact_rebuild, exact_to_record};
use solidcore::surface::procedural_blend::exact::ExactClass;
use solidcore::surface::procedural_blend::BlendRef;
use solidcore::surface::surface::Surface;
use solidcore::topology::edgeuse::p1 as eu1;

/// The section generator and rounds (and chamfers) as their definitions.
fn definition_kernel() -> Kernel {
    Kernel::default()
}

/// The box [0, 20] x [0, 20] x [0, 10]'s top front edge, along x at y = 0, z = 10.
fn top_front_edge(b: &Brep) -> EdgeId {
    b.edges()
        .ids()
        .find(|&e| {
            let (s, t) = edge::start_end_vertices(b, e).unwrap();
            let s = vertex::point(b, s.unwrap()).unwrap();
            let t = vertex::point(b, t.unwrap()).unwrap();
            [s, t]
                .iter()
                .all(|q| q.y.abs() < 1e-9 && (q.z - 10.0).abs() < 1e-9)
        })
        .unwrap()
}

/// The surfaces of `b`'s faces that are blends by their definitions.
fn definitions(b: &Brep) -> Vec<Surface> {
    b.face_list()
        .iter()
        .filter_map(|&f| {
            let s = b.face(f).unwrap().surface.as_ref()?;
            s.procedural_blend().map(|_| s.clone())
        })
        .collect()
}

/// Whether support 1 of the box's top front edge's chamfer is the top face (z = 10), else
/// the front face (y = 0): the blend edge use's face.
fn first_support_is_top(k: &Kernel, b: &mut Brep, e: EdgeId) -> bool {
    let u0 = edge::blend_edgeuse(k, b, e).unwrap().unwrap();
    let f = eu1::face(b, u0).unwrap().unwrap();
    let s = b.face(f).unwrap().surface.as_ref().unwrap();
    let d = s.natural_uv_domain_with_nurb(k).unwrap();
    let p = s.evaluate_point(k, d.evaluate(0.5, 0.5)).unwrap();
    let q = s.evaluate_point(k, d.evaluate(0.2, 0.7)).unwrap();
    (p.z - 10.0).abs() < 1e-9 && (q.z - 10.0).abs() < 1e-9
}

/// The box's top front edge chamfered by `size` through `prepare_chamfers`: the body,
/// its kernel, and the setbacks (along the top face, along the front face).
fn chamfered_box(size: ChamferSize) -> (Kernel, Brep, [f64; 2]) {
    let mut k = definition_kernel();
    let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 20.0, 20.0, 10.0).unwrap();
    let e = top_front_edge(&b);
    let top_first = first_support_is_top(&k, &mut b, e);
    {
        let mut s = FilletSession::new(&mut k, &mut b).unwrap();
        s.prepare_chamfers(&k, &[e], &[size]).unwrap();
        s.create_corners(&k, None).unwrap();
        for id in s.fillet_corners().unwrap() {
            s.set_corner_bevel(id, true).unwrap();
        }
        s.do_filleting(&mut k, None).unwrap();
    }
    b.refresh_cached_topology();
    let d = ChamferDefinition::new(size, 0.5 * std::f64::consts::PI)
        .unwrap()
        .setbacks();
    let setbacks = if top_first { d } else { [d[1], d[0]] };
    (k, b, setbacks)
}

/// The largest distance of a 9 x 9 grid of the chamfer face's surface from the plane
/// through the box's top front edge's rails, `a` along the top face and `b` along the
/// front face.
fn off_the_chamfer_plane(k: &Kernel, s: &Surface, [a, bb]: [f64; 2]) -> f64 {
    // in the y-z plane the rails are (a, 10) and (0, 10 - b): normal (b, -a)
    let n = Vec3::new(0.0, bb, -a).unitize().unwrap();
    let o = Point3::new(0.0, a, 10.0);
    let d = s.natural_uv_domain_with_nurb(k).unwrap();
    let mut off = 0.0f64;
    for i in 0..=8 {
        for j in 0..=8 {
            let p = s
                .evaluate_point(k, d.evaluate(f64::from(i) / 8.0, f64::from(j) / 8.0))
                .unwrap();
            off = off.max((p - o).dot(n).abs());
        }
    }
    off
}

/// The chord's definition on a chamfer face between planes: its exact round, the chord
/// class of order 0 at a bound of 0.
fn chord_of(s: &Surface) -> solidcore::surface::procedural_blend::exact::ExactRound {
    let blend = s.procedural_blend().unwrap();
    assert_eq!(blend.order(), 0);
    assert_eq!(blend.bound(), 0.0);
    let BlendRef::Exact { round, .. } = blend else {
        panic!("a chord between planes is exact: {blend:?}");
    };
    assert_eq!(round.class(), ExactClass::Chord);
    round.clone()
}

/// Each kind of chamfer between the box's planes keeps its definition, the chord (order
/// 0) of its sizes, exact (bound 0); its face is the chamfer's plane, every point on it to
/// rounding, and the body loses the prism `a b / 2 * 20`. The definition round trips
/// through its record and re-certifies.
#[test]
fn issue_2486_chamfers_between_planes_are_chords_by_their_definitions() {
    let kinds = [
        ChamferSize::Distances([1.5, 1.5]),
        ChamferSize::Distances([1.0, 2.0]),
        ChamferSize::DistanceAngle {
            distance: 2.0,
            angle: std::f64::consts::PI / 6.0,
        },
    ];
    for size in kinds {
        let (k, mut b, setbacks) = chamfered_box(size);
        let defs = definitions(&b);
        assert_eq!(defs.len(), 1, "{size:?}: one chamfer face");
        let s = &defs[0];
        let round = chord_of(s);
        let kept = round.chamfer().unwrap();
        assert_eq!(kept.size, size, "{size:?}");
        assert!((kept.wedge - 0.5 * std::f64::consts::PI).abs() < 1e-14);
        let off = off_the_chamfer_plane(&k, s, setbacks);
        assert!(off <= 1e-13, "{size:?}: {off}");
        let want = 4000.0 - setbacks[0] * setbacks[1] / 2.0 * 20.0;
        assert_close(volume(&k, &mut b), want);
        // the record round trips, and the net re-certifies
        let rec = exact_to_record(&k, s).unwrap();
        let back = exact_rebuild(&k, &rec).unwrap();
        assert_eq!(chord_of(&back).chamfer(), Some(kept));
        assert_eq!(exact_to_record(&k, &back).unwrap(), rec);
        // sizes that do not give its offsets are refused on rebuild
        let mut off_sizes = rec.clone();
        if let Some(c) = off_sizes.chamfer.as_mut() {
            c.wedge *= 0.9;
        }
        assert!(exact_rebuild(&k, &off_sizes).is_err(), "{size:?}");
    }
}

/// An exact chord's record of a chamfer of setbacks (a kind nothing builds yet) is refused
/// on rebuild, and a chord of offsets writes its chamfer as before the kind.
#[test]
fn an_exact_chord_of_setbacks_is_refused_on_rebuild() {
    use solidcore::surface::procedural_blend::record::ChamferKindRecord;
    let (k, b, _) = chamfered_box(ChamferSize::Distances([1.0, 2.0]));
    let defs = definitions(&b);
    let rec = exact_to_record(&k, &defs[0]).unwrap();
    let text = serde_json::to_string(&rec.chamfer).unwrap();
    assert!(
        text.starts_with(r#"{"size":{"Distances":"#) && !text.contains("kind"),
        "{text}"
    );
    let mut setbacks = rec;
    if let Some(c) = setbacks.chamfer.as_mut() {
        c.kind = ChamferKindRecord::Setbacks;
        c.wedge = 0.0;
    }
    assert!(setbacks.validate().is_err());
    assert!(exact_rebuild(&k, &setbacks).is_err());
}

/// `SmApiChamferFillet`'s chord between the cube's planes: every chamfer face keeps the
/// chord 1 as its definition, exact, and the cube has its closed-form volume with bevelled
/// corners: twelve prisms of legs 1/sqrt 2 less the corners' overlaps.
#[test]
fn issue_2486_chord_chamfers_of_a_cube_are_chords_by_their_definitions() {
    let mut k = definition_kernel();
    let mut b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 20.0, 20.0, 20.0).unwrap();
    chamfer_fillet(&mut k, &mut b, 1.0).unwrap();
    b.refresh_cached_topology();
    let defs = definitions(&b);
    assert_eq!(defs.len(), 12);
    for s in &defs {
        let round = chord_of(s);
        assert_eq!(round.chamfer().unwrap().size, ChamferSize::Chord(1.0));
    }
    // twelve prisms of 20 x d^2 / 2, d = 1/sqrt 2, each corner giving back 3 d^3 / 4
    assert_close(volume(&k, &mut b), 7940.0 + 1.5 * std::f64::consts::SQRT_2);
}

/// A chamfer along the straight edge where a flat meets a cylinder's side: both rails are
/// lines along the edge, so the face is the plane through them, a `Plane` that keeps the
/// chord's definition as a chamfer between two planes does, on a wall bulging out or in.
///
/// The flat `x = 4` meets the cylinder of radius 10 about z at `E = (4, sqrt 84)`. A
/// distance is the straight line from the edge to its foot: on the flat `(4, sqrt 84 -+ d)`,
/// on the wall the chord `d` of the circle, `2 asin(d / 20)` round from the edge. The body
/// loses the triangle of the edge and the two feet, and the circle's segment over the wall's
/// chord where the wall bulges out, or gives it back where it bulges in, over the height.
#[test]
fn a_chamfer_beside_a_cylinder_along_the_edge_is_a_plane_by_its_definition() {
    use solidcore::boolean::api_brep::boolean_intersection;
    use solidcore::curve::curve::Curve;
    use solidcore::geom::extent1d::Extent1d;
    use solidcore::math::det::{acos, asin, cos, sin};
    use solidcore::primitive::api_primitives::create_cylinder;
    use solidcore::surface::surface::SurfaceKind;
    let (r, x, h) = (10.0_f64, 4.0_f64, 10.0_f64);
    let y = (r * r - x * x).sqrt();
    let p = Point3::new;
    // (the body, which way the flat and the wall run from the edge, the wall's bulge)
    for (what, flat, round, bulge) in [
        ("the part of the cylinder past the flat", -1.0, -1.0, 1.0),
        ("the part of the cylinder before the flat", -1.0, 1.0, 1.0),
        ("a block round the cylinder", 1.0, -1.0, -1.0),
    ] {
        for sizes in [[1.0, 1.0], [1.0, 2.0], [2.0, 0.5]] {
            let case = format!("{what}, {sizes:?}");
            // (with the exact classes on, as SolidCraft runs the kernel)
            let mut k = definition_kernel();
            k.fixes.fillet_exact_round_classes = true;
            let rod = create_cylinder(&mut k, p(0.0, 0.0, 0.0), r, h).unwrap();
            let mut b = if bulge < 0.0 {
                let block = create_box(&mut k, p(x, -5.0, 0.0), 20.0, 20.0, h).unwrap();
                boolean_difference(&mut k, block, rod).unwrap()
            } else if round < 0.0 {
                let past = create_box(&mut k, p(x, -20.0, -1.0), 20.0, 40.0, h + 2.0).unwrap();
                boolean_intersection(&mut k, rod, past).unwrap()
            } else {
                let past = create_box(&mut k, p(x, -20.0, -1.0), 20.0, 40.0, h + 2.0).unwrap();
                boolean_difference(&mut k, rod, past).unwrap()
            };
            b.refresh_cached_topology();
            let before = volume(&k, &mut b);
            let e = b
                .edges()
                .ids()
                .find(|&e| {
                    let (s, t) = edge::start_end_vertices(&b, e).unwrap();
                    [s, t].into_iter().all(|v| {
                        let q = vertex::point(&b, v.unwrap()).unwrap();
                        (q.x - x).abs() < 1e-9 && (q.y - y).abs() < 1e-9
                    })
                })
                .unwrap();
            // the sizes along the flat and along the wall, in the supports' order
            let first = edge::blend_edgeuse(&k, &mut b, e).unwrap().unwrap();
            let first = eu1::face(&b, first).unwrap().unwrap();
            let first = b.face(first).unwrap().surface.as_ref().unwrap();
            let flat_first = matches!(first.kind(), SurfaceKind::Plane(_));
            let [d, dw] = sizes;
            let asked = if flat_first { [d, dw] } else { [dw, d] };
            {
                let mut s = FilletSession::new(&mut k, &mut b).unwrap();
                s.prepare_chamfers(&k, &[e], &[ChamferSize::Distances(asked)])
                    .unwrap();
                s.create_corners(&k, None).unwrap();
                s.do_filleting(&mut k, None).unwrap();
            }
            b.refresh_cached_topology();

            let turn = 2.0 * asin(dw / (2.0 * r));
            let at = acos(x / r) + round * turn;
            let (foot, wall) = (p(x, y + flat * d, 0.0), p(r * cos(at), r * sin(at), 0.0));
            let defs = definitions(&b);
            assert_eq!(defs.len(), 1, "{case}: one chamfer face");
            let s = &defs[0];
            assert!(matches!(s.kind(), SurfaceKind::Plane(_)), "{case}");
            chord_of(s);
            let n = (wall - foot)
                .cross(Vec3::new(0.0, 0.0, 1.0))
                .unitize()
                .unwrap();
            let uv = s.natural_uv_domain_with_nurb(&k).unwrap();
            for (i, j) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
                let q = s.evaluate_point(&k, uv.evaluate(i, j)).unwrap();
                let off = (q - foot).dot(n).abs();
                assert!(off <= 1e-12, "{case}: {off} off the plane of the feet");
            }
            // the record round trips, and the plane certifies against its supports again
            let rec = exact_to_record(&k, s).unwrap();
            let back = exact_rebuild(&k, &rec).unwrap();
            assert_eq!(exact_to_record(&k, &back).unwrap(), rec, "{case}");

            let (u, v) = (foot - p(x, y, 0.0), wall - p(x, y, 0.0));
            let triangle = 0.5 * u.cross(v).length();
            let segment = 0.5 * r * r * (turn - sin(turn));
            let want = before - h * (triangle + bulge * segment);
            let got = volume(&k, &mut b);
            assert!((got - want).abs() <= 1e-9 * want, "{case}: {got} vs {want}");
        }
    }
}

/// A corner between two cylinder walls under a flat, its wall edge rounded, chamfered round the
/// flat's rim: beside the round the section varies along the rim, and the edges beside the
/// cylinders still take the sizes asked, as they do with the wall edge left sharp. So does the one
/// round the corner, within 2% in its middle: the cylinders' offsets alone leave it 17% narrower.
///
/// The body is `x^2 + z^2 <= 100`, `y^2 + z^2 <= 100`, `x, y >= 0`, `0 <= z <= 6`: its rim runs
/// along `x = 8` and `y = 8`. A chamfer `d` along the flat and `dw` down the wall goes through
/// `x = 8 - d` on the flat and the circle's point `2 asin(dw / 20)` round from the rim.
#[test]
fn a_chamfer_round_a_rounded_corner_keeps_its_sizes_beside_the_cylinders() {
    use solidcore::boolean::api_brep::boolean_intersection;
    use solidcore::curve::curve::Curve;
    use solidcore::geom::axis2_placement::Axis2Placement;
    use solidcore::geom::extent1d::Extent1d;
    use solidcore::math::det::{asin, atan2, cos, sin};
    use solidcore::primitive::api_primitives::create_cylinder_on;
    use solidcore::surface::surface::SurfaceKind;
    let p = Point3::new;
    let (ex, ey, ez) = (
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    );
    for rounded in [false, true] {
        for [d, dw] in [[1.0, 1.0], [2.0, 1.0], [1.0, 1.5]] {
            let case = format!("rounded {rounded}, {d} by {dw}");
            let mut k = definition_kernel();
            k.fixes = solidcore::kernel::UpstreamFixes::all();
            let mut b = create_box(&mut k, p(0.0, 0.0, 0.0), 12.0, 12.0, 6.0).unwrap();
            for (from, u, v) in [(p(0.0, -20.0, 0.0), ez, ex), (p(-20.0, 0.0, 0.0), ey, ez)] {
                let frame = Axis2Placement::new(from, u, v);
                let rod = create_cylinder_on(&mut k, &frame, 10.0, 40.0).unwrap();
                b = boolean_intersection(&mut k, b, rod).unwrap();
            }
            b.refresh_cached_topology();
            let find = |b: &Brep, k: &Kernel, on: &dyn Fn(Point3) -> bool| -> Vec<EdgeId> {
                b.edges()
                    .ids()
                    .filter(|&e| {
                        let c = edge::evaluation_curve(b, e).unwrap().unwrap();
                        let t = b.edge(e).unwrap().interval;
                        [0.1, 0.5, 0.9]
                            .iter()
                            .all(|&s| on(c.evaluate_point(k, t.evaluate(s)).unwrap()))
                    })
                    .collect()
            };
            if rounded {
                let corner = find(&b, &k, &|q| (q.x - q.y).abs() < 1e-6 && q.x > 7.0);
                assert_eq!(corner.len(), 1, "{case}: the walls' edge");
                let mut s = FilletSession::new(&mut k, &mut b).unwrap();
                s.prepare_constant_radius_edges(&mut k, &corner, 3.0, 1, 1, 1.0)
                    .unwrap();
                s.create_corners(&k, None).unwrap();
                s.do_filleting(&mut k, None).unwrap();
                drop(s);
                b.refresh_cached_topology();
            }
            let rim = find(&b, &k, &|q| {
                (q.z - 6.0).abs() < 1e-6 && q.x > 0.01 && q.y > 0.01
            });
            assert_eq!(rim.len(), if rounded { 3 } else { 2 }, "{case}: the rim");
            let first = edge::blend_edgeuse(&k, &mut b, rim[0]).unwrap().unwrap();
            let radial = eu1::radial(&b, first).unwrap().unwrap();
            let top = [first, radial]
                .into_iter()
                .map(|u| eu1::face(&b, u).unwrap().unwrap())
                .find(|&f| {
                    let s = b.face(f).unwrap().surface.as_ref().unwrap();
                    matches!(s.kind(), SurfaceKind::Plane(_))
                })
                .unwrap();
            let was: Vec<_> = rim
                .iter()
                .map(|&e| {
                    let c = edge::evaluation_curve(&b, e).unwrap().unwrap().clone();
                    (c, b.edge(e).unwrap().interval)
                })
                .collect();
            {
                let mut s = FilletSession::new(&mut k, &mut b).unwrap();
                let sizes = vec![ChamferSize::Distances([d, dw]); rim.len()];
                s.prepare_chamfers_along(&k, &rim, &sizes, &vec![top; rim.len()])
                    .unwrap();
                s.create_corners(&k, None).unwrap();
                s.do_filleting(&mut k, None).unwrap();
            }
            b.refresh_cached_topology();

            let at = atan2(6.0, 8.0) - 2.0 * asin(dw / 20.0);
            let (flat, wall) = ([8.0 - d, 6.0], [10.0 * cos(at), 10.0 * sin(at)]);
            let n = [flat[1] - wall[1], wall[0] - flat[0]];
            let len = (n[0] * n[0] + n[1] * n[1]).sqrt();
            let off = |u: f64, z: f64| ((u - flat[0]) * n[0] + (z - flat[1]) * n[1]).abs() / len;
            let mut beside = [0, 0];
            for s in definitions(&b) {
                if !matches!(s.kind(), SurfaceKind::Plane(_)) {
                    continue;
                }
                let uv = s.natural_uv_domain_with_nurb(&k).unwrap();
                let q = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)]
                    .map(|(i, j)| s.evaluate_point(&k, uv.evaluate(i, j)).unwrap());
                let worst = [
                    q.iter().map(|q| off(q.x, q.z)).fold(0.0, f64::max),
                    q.iter().map(|q| off(q.y, q.z)).fold(0.0, f64::max),
                ];
                assert!(worst[0].min(worst[1]) <= 1e-9, "{case}: {worst:?} off");
                beside[usize::from(worst[1] < worst[0])] += 1;
            }
            assert_eq!(beside, [1, 1], "{case}: one plane beside each wall");
            // At 2 the offsets reach the axis of the round of 3: it keeps its neighbours'.
            if !rounded || d > 1.5 {
                continue;
            }
            // Round the corner too: a point as far from the rim as asked, in the plane square to
            // it, is that far from the rim's nearest point. The chamfers beside it end where the
            // wall's boundary leans over the round, so its ends are theirs, a little narrower.
            let from_rim = |q: Point3| {
                let near = |(c, t): &(Curve, Extent1d)| {
                    let far = |s: f64| c.evaluate_point(&k, t.evaluate(s)).unwrap().distance(q);
                    let (mut at, mut step) = (0.5_f64, 0.25);
                    while step > 1e-9 {
                        at = [at - step, at, at + step]
                            .map(|s| s.clamp(0.0, 1.0))
                            .into_iter()
                            .min_by(|x, y| far(*x).total_cmp(&far(*y)))
                            .unwrap();
                        step *= 0.6;
                    }
                    far(at)
                };
                was.iter().map(near).fold(f64::INFINITY, f64::min)
            };
            let mut rails = [0, 0];
            for e in find(&b, &k, &|q| q.z > 4.0) {
                let c = edge::evaluation_curve(&b, e).unwrap().unwrap();
                let t = b.edge(e).unwrap().interval;
                let at = |s: f64| c.evaluate_point(&k, t.evaluate(s)).unwrap();
                let side = |s: f64| at(s).x - at(s).y;
                if side(0.0) * side(1.0) > -1e-3 {
                    continue;
                }
                let on_wall = at(0.5).z < 6.0 - 1e-6;
                let want = if on_wall { dw } else { d };
                for i in 0..=20 {
                    let part = f64::from(i) / 20.0;
                    let off = (from_rim(at(part)) - want).abs() / want;
                    let most = if i == 10 { 0.02 } else { 0.1 };
                    assert!(off < most, "{case}: {off} off at {part}, wall {on_wall}");
                }
                rails[usize::from(on_wall)] += 1;
            }
            assert_eq!(
                rails,
                [1, 1],
                "{case}: the chamfer's ends on the round and the flat"
            );
        }
    }
}

/// A pocket with leaning walls, one corner of it rounded, chamfered round its rim: across the
/// middle of the round the walls lean further than beside it, and the chamfer holds its sizes
/// there too, not the offsets that hold them beside the planes.
///
/// The pocket is a pyramid on the square `|x|, |y| <= 10` of `z = 0` that narrows by 3 for each 4
/// it goes down into a block, so its corner runs `3 sqrt 2` in along the diagonal for each 4 down.
/// The body is alike either side of `x = y`, so the section across the rim's middle there is in
/// that plane, and the chamfer's feet are the setbacks away from the rim: along the flat, and
/// along the corner's own direction, as the round is a cylinder along it.
#[test]
fn a_chamfer_round_a_rounded_corner_of_leaning_walls_holds_its_sizes_at_its_middle() {
    use solidcore::primitive::api_primitives::create_pyramid;
    let p = Point3::new;
    for [d, dw] in [[6.0, 2.0], [2.0, 2.0], [2.0, 6.0]] {
        let case = format!("{d} by {dw}");
        let mut k = definition_kernel();
        k.fixes = solidcore::kernel::UpstreamFixes::all();
        let block = create_box(&mut k, p(-20.0, -20.0, 0.0), 40.0, 40.0, 6.0).unwrap();
        let pocket = create_pyramid(&mut k, p(0.0, 0.0, 0.0), 20.0, 40.0 / 3.0).unwrap();
        let mut b = boolean_difference(&mut k, block, pocket).unwrap();
        b.refresh_cached_topology();
        let points = |b: &Brep, k: &Kernel, e: EdgeId| -> [Point3; 3] {
            let c = edge::evaluation_curve(b, e).unwrap().unwrap();
            let t = b.edge(e).unwrap().interval;
            [0.1, 0.5, 0.9].map(|s| c.evaluate_point(k, t.evaluate(s)).unwrap())
        };
        let corner: Vec<EdgeId> = b
            .edges()
            .ids()
            .filter(|&e| {
                points(&b, &k, e)
                    .iter()
                    .all(|q| (q.x - q.y).abs() < 1e-6 && q.x > 0.0 && q.x < 10.0)
            })
            .collect();
        assert_eq!(corner.len(), 1, "{case}: the walls' edge");
        let mut s = FilletSession::new(&mut k, &mut b).unwrap();
        s.prepare_constant_radius_edges(&mut k, &corner, 3.0, 1, 1, 1.0)
            .unwrap();
        s.create_corners(&k, None).unwrap();
        s.do_filleting(&mut k, None).unwrap();
        drop(s);
        b.refresh_cached_topology();

        // the round's rim and the two straight ones it joins
        let rim: Vec<EdgeId> =
            b.edges()
                .ids()
                .filter(|&e| {
                    points(&b, &k, e).iter().all(|q| {
                        q.z.abs() < 1e-6 && q.x.max(q.y) > 5.0 && q.x.max(q.y) < 10.0 + 1e-6
                    }) && points(&b, &k, e)[1].x > -5.0
                        && points(&b, &k, e)[1].y > -5.0
                })
                .collect();
        assert_eq!(rim.len(), 3, "{case}: the rim");
        let round = rim
            .iter()
            .map(|&e| points(&b, &k, e)[1])
            .find(|q| (q.x - q.y).abs() < 1e-6)
            .unwrap();
        let first = edge::blend_edgeuse(&k, &mut b, rim[0]).unwrap().unwrap();
        let radial = eu1::radial(&b, first).unwrap().unwrap();
        let flat = [first, radial]
            .into_iter()
            .map(|u| eu1::face(&b, u).unwrap().unwrap())
            .find(|&f| {
                edge::faces(&b, rim[1], None).unwrap().contains(&f)
                    && edge::faces(&b, rim[2], None).unwrap().contains(&f)
            })
            .unwrap();
        {
            let mut s = FilletSession::new(&mut k, &mut b).unwrap();
            let sizes = vec![ChamferSize::Distances([d, dw]); rim.len()];
            s.prepare_chamfers_along(&k, &rim, &sizes, &vec![flat; rim.len()])
                .unwrap();
            s.create_corners(&k, None).unwrap();
            s.do_filleting(&mut k, None).unwrap();
        }
        b.refresh_cached_topology();

        let along = 0.5_f64.sqrt();
        let down = (18.0_f64 + 16.0).sqrt();
        let feet = [
            p(round.x + d * along, round.y + d * along, 0.0),
            p(
                round.x - 3.0 * dw / down,
                round.y - 3.0 * dw / down,
                4.0 * dw / down,
            ),
        ];
        for foot in feet {
            let off = b
                .edges()
                .ids()
                .map(|e| {
                    solidcore::query::api_queries::edge_closest_point(&k, &b, e, foot)
                        .unwrap()
                        .closest
                        .distance
                })
                .fold(f64::INFINITY, f64::min);
            assert!(off < 1e-4, "{case}: {off} from {foot:?}");
        }
    }
}
