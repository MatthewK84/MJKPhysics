//! Wings, control surfaces and fuselages as they are drawn (#52): sections against their equations
//! and published ordinates, a wing worked out by hand, and hinges that turn the way the file says.

use mjk_math::{Body, Rotation, Vec3};
use mjk_sim::airfoils;
use mjk_sim::config::load_airframe;
use mjk_sim::drawing::{Drawing, DrawnSurface, Flap, Section, Strip};

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const X8_2018: &str = include_str!("../../../airframes/skywalker-x8-2018.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");

type Failure = Box<dyn std::error::Error>;

fn drawing(text: &str) -> Result<Drawing, Failure> {
    Ok(Drawing::new(&load_airframe("test.toml", text)?.airframe))
}

/// `text` with `from` replaced by `to`; an error if there is none.
fn edited(text: &str, from: &str, to: &str) -> Result<String, Failure> {
    if text.contains(from) {
        Ok(text.replacen(from, to, 1))
    } else {
        Err(format!("nothing to replace: {from}").into())
    }
}

fn near(found: Vec3<Body>, expected: [f64; 3]) -> bool {
    (found - Vec3::from_array(expected)).norm() < 1e-12
}

/// The height of the outline's upper and lower side at `aft`, one of its own points.
fn heights(outline: &[[f64; 2]], aft: f64) -> Vec<f64> {
    let there = outline.iter().filter(|point| (point[0] - aft).abs() < 1e-9);
    there.map(|point| point[1]).collect()
}

#[test]
fn a_symmetric_section_is_its_thickness_equation() -> Result<(), Failure> {
    let outline = airfoils::section("naca0012").ok_or("a section")?;
    assert_eq!(outline.len(), 41);
    // Halfway along the turn of the cosine spacing is halfway along the chord.
    let sides = heights(&outline, 0.5);
    // Abbott and von Doenhoff's table has 5.294% there, with an open trailing edge. Closing it takes
    // away 5 · 0.12 · 0.0021 · 0.5⁴.
    let half = 0.052_94 - 0.6 * 0.0021 * 0.0625;
    let [up, down] = sides.as_slice() else {
        return Err("two sides".into());
    };
    assert!(
        (up - half).abs() < 6e-6 && (up + down).abs() < 1e-15,
        "{up}"
    );
    let ends = [outline.first(), outline.last(), outline.get(20)];
    let [Some(over), Some(under), Some(front)] = ends else {
        return Err("three points".into());
    };
    for (point, aft) in [(over, 1.0), (under, 1.0), (front, 0.0)] {
        assert!(
            (point[0] - aft).abs() < 1e-15 && point[1].abs() < 1e-15,
            "{point:?}"
        );
    }
    Ok(())
}

/// Over the top first, then back underneath, always onward.
#[test]
fn an_outline_goes_around_from_the_trailing_edge() -> Result<(), Failure> {
    for name in ["naca2412", "naca4412", "naca0010", "e63"] {
        let outline = airfoils::section(name).ok_or("a section")?;
        let ahead = outline.iter().zip(outline.iter().skip(1));
        let doubled_area: f64 = ahead.map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum();
        assert!(doubled_area > 0.05, "{name}: {doubled_area}");
    }
    Ok(())
}

#[test]
fn a_cambered_section_has_the_published_ordinates() -> Result<(), Failure> {
    let outline = airfoils::section("naca2412").ok_or("a section")?;
    let middle = outline.iter().filter(|point| (point[0] - 0.5).abs() < 1e-3);
    let sides: Vec<f64> = middle.map(|point| point[1]).collect();
    let [up, down] = sides.as_slice() else {
        return Err("two sides".into());
    };
    // Abbott and von Doenhoff's table: 7.24% and −3.34% at half the chord.
    assert!(
        (up - 0.0724).abs() < 2e-4 && (down + 0.0334).abs() < 2e-4,
        "{sides:?}"
    );
    // A thin section with a high camber is its camber line, 4% high at 40%, on both sides of it.
    let thin = airfoils::section("naca4401").ok_or("a section")?;
    let top = thin.iter().map(|point| point[1]).fold(0.0, f64::max);
    assert!((0.0445..0.0451).contains(&top), "{top}");
    let ahead = thin.iter().find(|point| (point[0] - 0.1459).abs() < 3e-3);
    let front = ahead.ok_or("a point")?[1];
    // 4% · (0.8 · x − x²) / 0.16 at x = 0.1464, and half of 1% of thickness, 0.44%.
    assert!((front - 0.0283).abs() < 6e-4, "{front}");
    let behind = thin.iter().find(|point| (point[0] - 0.7939).abs() < 3e-3);
    let height = behind.ok_or("a point")?[1];
    // 4% · (0.2 + 0.8 · x − x²) / 0.36 at x = 0.794, and half of 1% of thickness, 0.23%.
    assert!((height - 0.0251).abs() < 6e-4, "{height}");
    Ok(())
}

/// Bending a section's middle line leaves its thickness, square to the line, as it was.
#[test]
fn camber_keeps_the_thickness() -> Result<(), Failure> {
    let widths = |name: &str| -> Result<Vec<f64>, Failure> {
        let outline = airfoils::section(name).ok_or("a section")?;
        let sides = outline.iter().zip(outline.iter().rev()).take(20);
        let width = |(over, under): (&[f64; 2], &[f64; 2])| {
            libm::hypot(over[0] - under[0], over[1] - under[1])
        };
        Ok(sides.map(width).collect())
    };
    for (one, other) in widths("naca4412")?.iter().zip(widths("naca0012")?) {
        assert!((one - other).abs() < 1e-15, "{one} {other}");
    }
    Ok(())
}

#[test]
fn only_four_digits_make_a_naca_section() {
    // With no place for its highest point, the camber counts for nothing.
    assert_eq!(airfoils::section("naca2012"), airfoils::section("naca0012"));
    for name in ["naca241", "naca24120", "naca24a2", "2412", "e64"] {
        assert_eq!(airfoils::section(name), None, "{name}");
    }
}

/// A wing of two panels whose corners are easy to work out: 1 m out level and 1 m swept back 45°,
/// then 2 m at 90° of dihedral.
const HAND_WING: &str = r#"[fixed_wing.wings.main]
position = { value = [1.0, 0.5, 0.25], unit = "m", source = "estimate" }
mirrored = true
airfoil = "naca0010"
root_chord = { value = 0.8, unit = "m", source = "estimate" }
incidence = { value = 30, unit = "deg", source = "estimate" }

[[fixed_wing.wings.main.panels]]
length = { value = 1, unit = "m", source = "estimate" }
tip_chord = { value = 0.4, unit = "m", source = "estimate" }
sweep = { value = 45, unit = "deg", source = "estimate" }
twist = { value = -30, unit = "deg", source = "estimate" }

[[fixed_wing.wings.main.panels]]
length = { value = 1, unit = "m", source = "estimate" }
tip_chord = { value = 0.2, unit = "m", source = "estimate" }
dihedral = { value = 90, unit = "deg", source = "estimate" }

[fixed_wing.wings.winglets]"#;

/// The X8's file with the wing worked out by hand, its reference area to match, and its center of
/// mass moved.
fn by_hand(x8: &str) -> Result<Drawing, Failure> {
    let (before, rest) = x8.split_once("[fixed_wing.wings.main]").ok_or("a wing")?;
    let (_, after) = rest
        .split_once("[fixed_wing.wings.winglets]")
        .ok_or("winglets")?;
    let (head, body) = before.split_once("[mass]").ok_or("mass")?;
    let start = body.find("cg = ").ok_or("a center of mass")?;
    let end = body
        .get(start..)
        .and_then(|line| line.find('\n'))
        .ok_or("a line")?;
    let own = body.get(start..start + end).ok_or("a line")?;
    let moved = body.replacen(
        own,
        "cg = { value = [0.1, 0.0, 0.05], unit = \"m\", source = \"estimate\" }",
        1,
    );
    drawing(&format!("{head}[mass]{moved}{HAND_WING}{after}"))
}

#[test]
fn a_wing_is_where_its_panels_put_it() -> Result<(), Failure> {
    let shape = by_hand(X8)?;
    let halves: Vec<Vec<&Strip>> = shape
        .wings
        .iter()
        .take(2)
        .map(|half| half.strips.iter().collect())
        .collect();
    for (half, side) in halves.iter().zip([1.0, -1.0]) {
        let (Some(root), Some(tip)) = (half.first(), half.last()) else {
            return Err("strips".into());
        };
        let inner = root.ends[0];
        assert!(near(inner.leading_edge_m, [0.9, side * 0.5, 0.2]));
        // 30° nose up: the trailing edge is half a chord down.
        let (cos, chord) = (0.75_f64.sqrt(), 0.8);
        assert!(near(inner.aft_m, [-cos * chord, 0.0, 0.5 * chord]));
        assert!(near(inner.up_m, [-0.5 * chord, 0.0, -cos * chord]));
        // The first panel's twist takes the incidence away by its end.
        let joint = half.get(1).ok_or("a strip")?.ends[1];
        assert!(near(joint.aft_m, [-0.4, 0.0, 0.0]), "{joint:?}");
        // The last panel stands on the end of the first, without incidence.
        let foot = tip.ends[1];
        assert!(
            near(foot.leading_edge_m, [-0.1, side * 1.5, -0.8]),
            "{foot:?}"
        );
        assert!(near(foot.aft_m, [-0.2, 0.0, 0.0]));
        assert!(near(foot.up_m, [0.0, -side * 0.2, 0.0]));
    }
    Ok(())
}

/// Strips follow one another without a gap, and only those between a surface's ends have a flap.
#[test]
fn a_wing_is_cut_where_its_surfaces_are() -> Result<(), Failure> {
    let shape = drawing(X8)?;
    assert_eq!(shape.wings.len(), 4);
    let mains = shape.wings.iter().take(2);
    for (half, surface) in mains.zip([1, 0]) {
        let flaps: Vec<Option<Flap>> = half.strips.iter().map(|strip| strip.flap).collect();
        let elevon = Some(Flap {
            surface,
            hinge: 0.8,
        });
        assert_eq!(flaps, [None, None, elevon, None]);
        let joints = half.strips.iter().zip(half.strips.iter().skip(1));
        for (one, next) in joints {
            let gap = one.ends[1].leading_edge_m - next.ends[0].leading_edge_m;
            assert!(gap.norm() < 1e-12);
        }
        // The elevon runs from 35% to 95% of the 1.01 m.
        let [inner, outer] = half.strips.get(2).ok_or("a strip")?.ends;
        let places = [inner, outer].map(|end| end.leading_edge_m.y.abs());
        assert!((places[0] - 0.3535).abs() < 1e-12 && (places[1] - 0.9595).abs() < 1e-12);
    }
    assert!(
        shape
            .wings
            .iter()
            .skip(2)
            .all(|half| half.strips.len() == 1)
    );
    Ok(())
}

/// A surface that begins where a panel does, give or take rounding, does not leave a sliver there.
#[test]
fn a_cut_beside_a_joint_is_the_joint() -> Result<(), Failure> {
    for inner in ["0.5", "0.5000000001"] {
        let shape = by_hand(&X8.replace("value = 0.35,", &format!("value = {inner},")))?;
        for half in shape.wings.iter().take(2) {
            let flaps: Vec<bool> = half.strips.iter().map(|own| own.flap.is_some()).collect();
            assert_eq!(flaps, [false, true, false], "{inner}");
        }
    }
    Ok(())
}

/// The surface's own trailing edge at its inner end, turned about its hinge by `angle_rad`, less
/// the same at rest.
fn moved(shape: &Drawing, surface: &DrawnSurface, angle_rad: f64) -> Option<Vec3<Body>> {
    let mine = |strip: &&Strip| strip.flap.is_some_and(|flap| flap.surface == surface.index);
    let strip = shape
        .wings
        .iter()
        .flat_map(|half| &half.strips)
        .find(mine)?;
    let edge = strip.ends[0].point_m([1.0, 0.0]) - surface.hinge_m;
    let turned = Rotation::<Body, Body>::exp(surface.axis * angle_rad).rotate(edge);
    Some(turned - edge)
}

#[test]
fn a_positive_angle_turns_every_trailing_edge_down() -> Result<(), Failure> {
    for (text, count) in [(X8, 2), (X8_2018, 2), (AEROSONDE, 4)] {
        let shape = drawing(text)?;
        assert_eq!(shape.surfaces.len(), count);
        for (place, surface) in shape.surfaces.iter().enumerate() {
            assert_eq!(surface.index, place);
            assert!((surface.axis.norm() - 1.0).abs() < 1e-12);
            let down = moved(&shape, surface, 0.1).ok_or("a strip")?;
            assert!(down.z > 1e-3, "{}: {down:?}", surface.name);
        }
    }
    let x8 = drawing(X8)?;
    let names: Vec<&str> = x8.surfaces.iter().map(|own| own.name.as_str()).collect();
    assert_eq!(names, ["left elevon", "right elevon"]);
    let limit = 20.0_f64.to_radians();
    assert!(
        x8.surfaces
            .iter()
            .all(|own| own.limits_rad.to_vec() == vec![-limit, limit])
    );
    Ok(())
}

/// A hinge runs through the middle of the wing's thickness from one end of the surface to the
/// other.
#[test]
fn a_hinge_is_inside_the_wing() -> Result<(), Failure> {
    let shape = drawing(AEROSONDE)?;
    let aileron = shape.surfaces.get(1).ok_or("a surface")?;
    // The right aileron starts at 55% of the 1.4478 m, with its hinge at 75% of the 0.18994 m.
    let expected = [0.06 - 0.75 * 0.189_94, 0.55 * 1.4478];
    let found = aileron.hinge_m;
    assert!((found.x - expected[0]).abs() < 1e-12 && (found.y - expected[1]).abs() < 1e-12);
    // The camber line is 4% · (0.2 + 0.8 · 0.75 − 0.75²) / 0.36 = 2.64% of the chord high there.
    let height = -0.06 - found.z;
    assert!((height - 0.0264 * 0.189_94).abs() < 5e-5, "{height}");
    assert!(near(aileron.axis, [0.0, 1.0, 0.0]));
    Ok(())
}

/// A fin with a rudder in place of the Aerosonde's tail.
#[test]
fn a_positive_rudder_turns_left() -> Result<(), Failure> {
    let upright = edited(
        AEROSONDE,
        "dihedral = { value = -40",
        "dihedral = { value = 90",
    )?;
    let single = edited(
        &upright,
        "position = { value = [-0.85, 0.0, -0.25]",
        "position = { value = [-0.85, 0.2, -0.25]",
    )?;
    let shape = drawing(&single)?;
    for surface in shape.surfaces.iter().skip(2) {
        let left = moved(&shape, surface, 0.1).ok_or("a strip")?;
        assert!(left.y < -1e-3, "{}: {left:?}", surface.name);
    }
    Ok(())
}

#[test]
fn fuselages_are_drawn_from_the_center_of_mass() -> Result<(), Failure> {
    let shape = drawing(AEROSONDE)?;
    let sizes: Vec<usize> = shape.fuselages.iter().map(Vec::len).collect();
    assert_eq!(sizes, [4, 4, 8]);
    let noses: Vec<Vec3<Body>> = shape
        .fuselages
        .iter()
        .filter_map(|own| own.first())
        .map(|own| own.center_m)
        .collect();
    let [right, left, pod] = noses.as_slice() else {
        return Err("three".into());
    };
    assert!(near(*right, [0.07, 0.2528, -0.046]));
    assert!(near(*left, [0.07, -0.2528, -0.046]));
    assert!(near(*pod, [0.62, 0.0, 0.0]));
    let widest = shape
        .fuselages
        .get(2)
        .and_then(|own| own.get(4))
        .ok_or("a section")?;
    assert!((widest.width_m - 0.19).abs() < 1e-15 && (widest.height_m - 0.206).abs() < 1e-15);
    let moved = by_hand(X8)?;
    let nose = moved
        .fuselages
        .first()
        .and_then(|own| own.first())
        .ok_or("a nose")?;
    assert!(near(nose.center_m, [0.315, 0.0, -0.05]));
    Ok(())
}

#[test]
fn a_multirotor_has_no_wings() -> Result<(), Failure> {
    let shape = drawing(X500)?;
    assert!(shape.wings.is_empty() && shape.surfaces.is_empty() && shape.fuselages.is_empty());
    Ok(())
}

#[test]
fn a_point_of_a_section_is_in_chords() {
    let section = Section {
        leading_edge_m: Vec3::new(1.0, 2.0, 3.0),
        aft_m: Vec3::new(-2.0, 0.0, 0.0),
        up_m: Vec3::new(0.0, 0.0, -2.0),
    };
    assert!(near(section.point_m([0.25, 0.1]), [0.5, 2.0, 2.8]));
}

#[test]
fn a_fuselage_runs_from_nose_to_tail() -> Result<(), Failure> {
    let cases = [
        (
            "[400, 0, 0]",
            "[415, 0, 0]",
            "sections[1].position",
            "must be behind",
        ),
        (
            "[-250, 0, 0]",
            "[-100, 0, 0]",
            "sections[7].position",
            "must be behind",
        ),
        (
            "width = { value = 85,",
            "width = { value = 0,",
            "sections[1].width.value",
            "positive",
        ),
        (
            "height = { value = 58,",
            "height = { value = -1,",
            "sections[1].height.value",
            "positive",
        ),
    ];
    for (from, to, path, reason) in cases {
        let error = drawing(&edited(X8, from, to)?)
            .err()
            .ok_or("refused")?
            .to_string();
        assert!(
            error.contains(&format!("visual.fuselages.body.{path}")),
            "{error}"
        );
        assert!(error.contains(reason), "{error}");
    }
    Ok(())
}

#[test]
fn a_fuselage_has_2_to_24_sections() -> Result<(), Failure> {
    let (start, _) = X8
        .split_once("\n[[visual.fuselages.body.sections]]")
        .ok_or("a body")?;
    let one = "\n[[visual.fuselages.body.sections]]\n\
        position = { value = [PLACE, 0, 0], unit = \"mm\", source = \"estimate\" }\n\
        width = { value = 9, unit = \"mm\", source = \"estimate\" }\n\
        height = { value = 9, unit = \"mm\", source = \"estimate\" }\n";
    for (count, fits) in [(1, false), (2, true), (24, true), (25, false)] {
        let rows: Vec<String> = (0..count)
            .map(|own| one.replace("PLACE", &format!("-{own}")))
            .collect();
        let found = drawing(&format!("{start}{}", rows.concat()));
        assert_eq!(found.is_ok(), fits, "{count}");
        let error = found
            .err()
            .map(|error| error.to_string())
            .unwrap_or_default();
        assert!(
            fits || error.contains(&format!("a fuselage needs 2 to 24 sections; found {count}")),
            "{error}"
        );
    }
    Ok(())
}
