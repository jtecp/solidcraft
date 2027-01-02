use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::*;

/// The 60 x 40 x 20 box with r5 rounds on the three edges at (60, 40, 20).
fn corner_case(setback: Option<f64>) -> Result<Body> {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(60.0, 40.0, 20.0)).unwrap();
    let edges = [Vec3::new(30.0, 40.0, 20.0), Vec3::new(60.0, 20.0, 20.0), Vec3::new(60.0, 40.0, 10.0)];
    match setback {
        Some(s) => fillet_setback(&b, &edges, 5.0, &[(Vec3::new(60.0, 40.0, 20.0), s)]),
        None => fillet(&b, &edges, 5.0),
    }
}

/// Set back 8 along each edge: outside the corner cube [52, 60] x [32, 40] x [12, 20] the body
/// is the sphere corner's, and inside it the convex body holds the hull of its points on the
/// cube's faces (299.0201) and lies within the three rounds' prisms (512 - 225 (1 - pi/4) -
/// 125 (sqrt 2 - 1)); see capi/tests/ops_kernel.cpp, corner_setback. The patch is SMLib's two
/// quadrilaterals per side: 15 faces, 36 edges, 23 vertices; the box stays the box.
#[test]
fn a_corner_set_back_8_blends_through_a_larger_patch() {
    let pi = std::f64::consts::PI;
    let sphere = measure(&corner_case(None).unwrap()).unwrap().volume;
    let out = corner_case(Some(8.0)).unwrap();
    assert!(out.validity().is_empty(), "{:?}", out.validity());
    let m = measure(&out).unwrap();
    let in_c_sphere = 512.0 - 225.0 * (1.0 - pi / 4.0) - 125.0 * (1.0 - pi / 6.0);
    let prisms = 512.0 - 225.0 * (1.0 - pi / 4.0) - 125.0 * (2f64.sqrt() - 1.0);
    let outside = sphere - in_c_sphere;
    assert!(m.volume > outside + 299.0201 && m.volume < outside + prisms, "{} not in [{}, {}]", m.volume, outside + 299.0201, outside + prisms);
    assert_eq!((m.faces, m.edges, m.vertices), (15, 36, 23));
    assert!((m.bbox.min - Vec3::new(0.0, 0.0, 0.0)).len() < 1e-6 && (m.bbox.max - Vec3::new(60.0, 40.0, 20.0)).len() < 1e-6, "{:?}", m.bbox);
}

/// A setback point at no vertex, at a corner where no edge is rounded, or as long as an edge
/// there, is refused.
#[test]
fn a_setback_off_the_rounded_corner_is_refused() {
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(60.0, 40.0, 20.0)).unwrap();
    let edges = [Vec3::new(30.0, 40.0, 20.0), Vec3::new(60.0, 20.0, 20.0), Vec3::new(60.0, 40.0, 10.0)];
    assert!(fillet_setback(&b, &edges, 5.0, &[(Vec3::new(30.0, 20.0, 10.0), 8.0)]).is_err());
    assert!(fillet_setback(&b, &edges, 5.0, &[(Vec3::new(0.0, 0.0, 0.0), 8.0)]).is_err());
    assert!(matches!(corner_case(Some(20.0)), Err(KernelError::TooLarge(_))));
}

/// A setback that does not reach past where the corner's rounds meet without one (on faces square
/// to each other, the radius) is refused by solidcore before any fill is made, naming that
/// crossing and no setback that builds. Past it, a
/// setback still too short for the corner fill (certified convex only from a setback on, as SMLib
/// f916a8d's setback corner does) is refused naming the smallest that builds,
/// at most twice the one asked for (the certificate scales the setbacks up to 2); that one builds.
#[test]
fn a_setback_not_past_the_radius_is_refused_naming_the_least() {
    // 5 itself too: there the rails would cross at their ends.
    for s in [2.0, 5.0] {
        let why = match corner_case(Some(s)) {
            Err(KernelError::Invalid(why)) => why,
            other => panic!("setback {s}: {:?}", other.map(|b| b.face_count())),
        };
        assert!(why.contains("setback must be more than 5 mm") && why.contains("contact lines meet 5 mm from it"), "{why}");
        assert!(!why.contains(SETBACK_AT_LEAST), "{why}");
    }
    // Just past the crossing too: there the model's rounds certify 5.935005935, which the fill
    // on the real rounds does not; solidcore names the setback its real fill certifies.
    for asked in [5.000005, 5.5] {
        let least = match corner_case(Some(asked)) {
            Err(KernelError::Invalid(why)) => {
                let named = why.split_once(SETBACK_AT_LEAST).and_then(|(_, rest)| rest.split_once(" mm")).and_then(|(n, _)| n.parse::<f64>().ok());
                named.unwrap_or_else(|| panic!("no least setback named: {why}"))
            }
            other => panic!("setback {asked}: {:?}", other.map(|b| b.face_count())),
        };
        eprintln!("setback {asked} refused: the smallest that builds is {least}");
        assert!(least > asked && least <= 2.0 * asked, "{least}");
        let out = corner_case(Some(least)).unwrap();
        assert!(out.validity().is_empty(), "{:?}", out.validity());
    }
    // The least the refusal names, for a form to show before it runs; none at no vertex.
    let b = box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(60.0, 40.0, 20.0)).unwrap();
    let least = crate::fillet_least_setback(&b, Vec3::new(60.0, 40.0, 20.0), 5.0).unwrap();
    assert!(least.is_some_and(|l| (l - 5.0).abs() < 1e-9), "{least:?}");
    assert_eq!(crate::fillet_least_setback(&b, Vec3::new(30.0, 20.0, 10.0), 5.0).unwrap(), None);
}

/// For the 3.5 mm request, certified_scale returns s = 3.5 * k / 1000 = 35*k/10000,
/// with integer k in 1001..=2000 after refusing the original request. Match that exact
/// decimal grid, not one platform's measured result. Each grid value has at most four
/// decimal places; division and multiplication round by less than 7*gamma_2 mm,
/// far below half a unit of trimmed_mm's six-decimal display (0.5e-6 mm).
/// This checks the search/message contract, not a continuous geometric minimum.
#[cfg(target_os = "windows")]
pub(super) fn named_fill_setback_on_search_grid(why: &str, prefix: &str) -> f64 {
    let named = why
        .split_once(prefix)
        .and_then(|(_, rest)| rest.split_once(" mm"))
        .map(|(number, _)| number)
        .unwrap_or_else(|| panic!("no fill setback named: {why}"));
    let on_grid = (1001..=2000).any(|k| {
        let units = 35 * k;
        let decimal = format!("{}.{:04}", units / 10000, units % 10000);
        named == decimal.trim_end_matches('0').trim_end_matches('.')
    });
    assert!(on_grid, "named setback is not on the certified search grid: {why}");
    named.parse().unwrap_or_else(|e| panic!("named setback is not a number: {why}: {e}"))
}

/// tangency-labs/solidcraft#13913: the 40 x 30 x 20 box's corner (40, 30, 20), its three edges
/// rounded r3, set back 3.5. The refusal names the setback at which solidcore's fill builds;
/// that named setback builds a valid body. Keep the existing non-Windows 3.5595 regression pin.
/// Windows checks the search's discrete grid and the message's build promise instead (#14813).
/// This is a refusal-message contract, not a continuous geometric minimum.
#[test]
fn a_setback_too_short_for_the_fill_is_refused_naming_the_one_that_builds() {
    let b = box_solid(Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0)).unwrap();
    let edges = [Vec3::new(20.0, 30.0, 20.0), Vec3::new(40.0, 15.0, 20.0), Vec3::new(40.0, 30.0, 10.0)];
    let corner = Vec3::new(40.0, 30.0, 20.0);
    let why = match fillet_setback(&b, &edges, 3.0, &[(corner, 3.5)]) {
        Err(KernelError::Invalid(why)) => why,
        other => panic!("setback 3.5: {:?}", other.map(|b| b.face_count())),
    };
    #[cfg(not(target_os = "windows"))]
    let least = {
        assert!(why.contains(&format!("{SETBACK_AT_LEAST}3.5595 mm")), "{why}");
        3.5595
    };
    #[cfg(target_os = "windows")]
    let least = named_fill_setback_on_search_grid(&why, SETBACK_AT_LEAST);
    let out = fillet_setback(&b, &edges, 3.0, &[(corner, least)]).unwrap();
    assert!(out.validity().is_empty(), "{:?}", out.validity());
}

/// #13832: a corner no setback builds is refused naming the corner and what rules the setbacks
/// out, not only as "larger than the faces beside its edges allow". It stays the kind of refusal
/// a smaller radius may cure ([`KernelError::TooLarge`]), which a fillet set to reduce its radius
/// goes on from. The box of 40 x 30 x 3.55 rounded 3 and set back 3.5 at (40, 30, 3.55): the
/// patch builds from 3.5595 on (the test above), longer than the upright edge.
#[test]
fn a_corner_no_setback_builds_is_named_with_the_cause() {
    let b = box_solid(Vec3::ZERO, Vec3::new(40.0, 30.0, 3.55)).unwrap();
    let edges = [Vec3::new(20.0, 30.0, 3.55), Vec3::new(40.0, 15.0, 3.55), Vec3::new(40.0, 30.0, 1.775)];
    let why = match fillet_setback(&b, &edges, 3.0, &[(Vec3::new(40.0, 30.0, 3.55), 3.5)]) {
        Err(KernelError::TooLarge(why)) => why,
        other => panic!("{:?}", other.map(|b| b.face_count())),
    };
    // the first words the Fillet dialog and the search for a smaller radius read
    assert!(why.starts_with("the fillet with corner setbacks is larger than the faces beside its edges allow"), "{why}");
    assert!(why.contains("the corner at (40.000, 30.000, 3.550)"), "{why}");
    assert!(why.contains("the setback the patch needs does not fit on the corner's edges"), "{why}");
}

/// #13832: where a corner at the other end of an edge cuts its round before any patch builds, the
/// refusal says how far the setbacks reach. The box from x = 13 to 40 less the cylinder of radius
/// 20 about (40, 40), four edges rounded 2, set back 4 at (20, 40, 20): the round of the edge
/// x = 13 has its contact line at x = 15, 5 from the corner; the reach is that less a margin of a
/// thousand of the edge's tolerances.
#[test]
fn a_corner_whose_rounds_are_cut_before_a_patch_builds_names_that_reach() {
    let block = box_solid(Vec3::new(13.0, 0.0, 0.0), Vec3::new(40.0, 40.0, 20.0)).unwrap();
    let b = boolean(&block, &cylinder(Vec3::new(40.0, 40.0, -2.0), Vec3::Z, 20.0, 24.0).unwrap(), BoolOp::Cut).unwrap().unwrap();
    let d = 200f64.sqrt();
    let edges = [Vec3::new(16.5, 40.0, 20.0), Vec3::new(20.0, 40.0, 10.0), Vec3::new(40.0 - d, 40.0 - d, 20.0), Vec3::new(13.0, 20.0, 20.0)];
    let why = match fillet_setback(&b, &edges, 2.0, &[(Vec3::new(20.0, 40.0, 20.0), 4.0)]) {
        Err(KernelError::TooLarge(why)) => why,
        other => panic!("{:?}", other.map(|b| b.face_count())),
    };
    assert!(why.contains("the corner at (20.000, 40.000, 20.000)"), "{why}");
    let reach = why.split_once("the corner at the other end of an edge limits to ").and_then(|(_, rest)| rest.strip_suffix(" mm"));
    let reach: f64 = reach.and_then(|r| r.parse().ok()).unwrap_or_else(|| panic!("no reach named: {why}"));
    // a thousand tolerances are at most 0.01 mm; the message rounds to 0.001 mm
    assert!(reach < 5.0 && 5.0 - reach < 0.0106, "{why}");
}

/// The pyramid on the rectangle (±10, ±6, 0) with its apex at (0, 0, 12), all eight edges
/// rounded r 3/2 (brep-bench `fillet/rectangular-pyramid-all-edges`, MIT/Apache). No ball
/// touches the four faces at the apex (the rectangle has no inscribed circle), so the apex
/// is no setback fill: the result is (K ⊖ B) ⊕ B, a ridge round about y = 0,
/// z = 12 − 3√5/2 from x = −x′ to x′, x′ = (5√5 − √61)/4, closed by a sphere at each end, and
/// a sphere at each base corner: 5 planes, 9 cylinders and 6 sphere patches. Its volume and
/// area are Steiner's, V′ + S′r + M′r² + 4πr³/3 and S′ + 2M′r + 4πr², over the pyramid
/// shrunk by r (the case file's closed form, evaluated: 848.69097216022387 and
/// 527.66072666645737).
#[test]
fn a_pyramid_apex_without_a_common_ball_rounds_to_its_ridge_exactly() {
    let (l, s) = (5f64.sqrt(), 61f64.sqrt());
    let mut faces = vec![HalfSpace { n: Vec3::new(0.0, 0.0, -1.0), d: 0.0 }];
    for k in [-1.0, 1.0] {
        faces.push(HalfSpace { n: Vec3::new(0.0, 2.0 * k / l, 1.0 / l), d: 12.0 / l });
        faces.push(HalfSpace { n: Vec3::new(6.0 * k / s, 0.0, 5.0 / s), d: 60.0 / s });
    }
    let pyramid = convex_polyhedron(&faces).unwrap();
    let mut edges = vec![Vec3::new(0.0, -6.0, 0.0), Vec3::new(0.0, 6.0, 0.0), Vec3::new(-10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0)];
    for x in [-5.0, 5.0] {
        for y in [-3.0, 3.0] {
            edges.push(Vec3::new(x, y, 6.0));
        }
    }
    let out = fillet(&pyramid, &edges, 1.5).unwrap();
    assert!(out.validity().is_empty(), "{:?}", out.validity());
    let m = measure(&out).unwrap();
    let rel = |a: f64, b: f64| (a - b).abs() / b;
    assert!(rel(m.volume, 848.690_972_160_223_9) < 1e-9, "volume {}", m.volume);
    assert!(rel(m.area, 527.660_726_666_457_3) < 1e-9, "area {}", m.area);
    assert_eq!(m.faces, 20);
}

/// The three edges at a sharp corner, rounded alike, build a valid body at every radius and in
/// every order of the edges. The body is the quadrilateral (0, y - 10), (4, y - 10),
/// (4, y - 4 t), (0, y), t = tan θ, 5 tall: its angle at (0, y) is φ = 90° - θ. The end arcs of
/// the rounds lie on the ball at the corner, whose patch has a side collapsed to a point there:
/// while the arc's end was matched to any parameter of that side, the bound on their distance
/// stopped at some 0.02, and one radius in five was refused by chance.
///
/// The volume taken off, by hand, from the level sections. At the depth q < r under the top the
/// two rounded sides are inset by s = r - sqrt(r² - (r - q)²) and their corner is a circle of
/// radius r - s. The inset takes s per length, s² tan θ / 2 more at the slanted side's far end
/// (the angle there is 90° + θ) and s² cot(φ/2) less where the two sides meet; the circle takes
/// a (r - s)², a = cot(φ/2) - (π - φ)/2. Below r only the upright round is left, a r². Over q
/// from 0 to r, s, s² and (r - s)² integrate to r² (1 - π/4), r³ (5/3 - π/2) and 2 r³/3.
#[test]
fn a_sharp_corner_rounds_at_every_radius() {
    let pi = std::f64::consts::PI;
    let height = 5.0;
    for (degrees, y) in [(20f64, 10.0), (35.0, 100.0)] {
        let th = degrees.to_radians();
        let (t, phi) = (th.tan(), pi / 2.0 - th);
        let section = [Vec2::new(0.0, y - 10.0), Vec2::new(4.0, y - 10.0), Vec2::new(4.0, y - 4.0 * t), Vec2::new(0.0, y)];
        let region = Region2 { outer: Loop2::polygon(&section), holes: Vec::new() };
        let sharp = extrude(&Plane::XY, &[region], 0.0, height).unwrap().remove(0);
        let (slant, upright, side) = (Vec3::new(2.0, y - 2.0 * t, height), Vec3::new(0.0, y, height / 2.0), Vec3::new(0.0, y - 5.0, height));
        let whole = 40.0 * height - 8.0 * t * height;
        for edges in [[slant, upright, side], [upright, side, slant], [slant, side, upright]] {
            for step in 0..20 {
                let r = 0.4 + 0.0173 * f64::from(step);
                let what = format!("{degrees} degrees at y = {y}, radius {r}, edges {edges:?}");
                let out = fillet(&sharp, &edges, r).unwrap_or_else(|e| panic!("{what}: {e}"));
                assert!(out.validity().is_empty(), "{what}: {:?}", out.validity());
                let cot = 1.0 / (phi / 2.0).tan();
                let a = cot - (pi - phi) / 2.0;
                let off = (10.0 + 4.0 / th.cos()) * r * r * (1.0 - pi / 4.0)
                    + (t / 2.0 - cot) * r.powi(3) * (5.0 / 3.0 - pi / 2.0)
                    + a * (2.0 * r.powi(3) / 3.0 + r * r * (height - r));
                let m = measure(&out).unwrap();
                assert!((m.volume - (whole - off)).abs() < 1e-9, "{what}: {} against {}", m.volume, whole - off);
                // the six flats, the three rounds and the ball
                assert_eq!(m.faces, 10, "{what}");
            }
        }
    }
}

/// A flat side running into a quarter arc with a kink of k = 0.0027° to 0.057°, as a sketch leaves
/// where a line is drawn onto an arc without a tangent constraint. The rounds of the two walls
/// cross beside the kink at an angle of about k, and next to the vertical the crossing is so flat
/// that no crossing point could be told from a touch: the mitre between them was refused.
///
/// The outline is (0, 0), (2, 0), (2, 7.6), the arc of radius 0.9 round
/// (2 - 0.9 cos k, 7.6 + 0.9 sin k), which starts at the angle -k and ends level, and (0, top),
/// top = 8.5 + 0.9 sin k. The volume taken off, by hand, from the level sections: at the depth q
/// under the top the outline is inset by s = r - sqrt(r² - (r - q)²), which takes s per length of
/// it, less s² at each of the three square corners and s² (π/2 + k)/2 on the arc, and more
/// s² tan(k/2) at the kink. Over q from 0 to r, s and s² integrate to r² (1 - π/4) and
/// r³ (5/3 - π/2).
#[test]
fn a_side_with_a_hairline_kink_into_an_arc_rounds() {
    let pi = std::f64::consts::PI;
    let (height, arc) = (2.5, 0.9);
    for k in [4.7e-5f64, 2e-4, 1e-3] {
        let center = Vec2::new(2.0 - arc * k.cos(), 7.6 + arc * k.sin());
        let top = center.y + arc;
        let (o, a, b) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(2.0, 7.6));
        let (c, d) = (Vec2::new(center.x, top), Vec2::new(0.0, top));
        let outer = Loop2 {
            segs: vec![
                Seg2::Line { a: o, b: a },
                Seg2::Line { a, b },
                Seg2::Arc { center, radius: arc, start: -k, sweep: pi / 2.0 + k },
                Seg2::Line { a: c, b: d },
                Seg2::Line { a: d, b: o },
            ],
        };
        let sharp = extrude(&Plane::XY, &[Region2 { outer, holes: Vec::new() }], 0.0, height).unwrap().remove(0);
        let on_arc = Vec3::new(center.x + arc * 0.7f64.cos(), center.y + arc * 0.7f64.sin(), height);
        let edges =
            [Vec3::new(1.0, 0.0, height), Vec3::new(2.0, 3.8, height), on_arc, Vec3::new(c.x / 2.0, top, height), Vec3::new(0.0, top / 2.0, height)];
        let around = 2.0 + 7.6 + arc * (pi / 2.0 + k) + c.x + top;
        let whole = measure(&sharp).unwrap().volume;
        for r in [0.3, 0.45, 0.6] {
            let what = format!("kink {k}, radius {r}");
            let out = fillet(&sharp, &edges, r).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert!(out.validity().is_empty(), "{what}: {:?}", out.validity());
            let turned = 3.0 + (pi / 2.0 + k) / 2.0 - (k / 2.0).tan();
            let off = around * r * r * (1.0 - pi / 4.0) - turned * r.powi(3) * (5.0 / 3.0 - pi / 2.0);
            let m = measure(&out).unwrap();
            assert!((m.volume - (whole - off)).abs() < 1e-6, "{what}: {} against {}", m.volume, whole - off);
            // the five walls, the top, the foot and the five rounds
            assert_eq!(m.faces, 12, "{what}");
        }
    }
}
