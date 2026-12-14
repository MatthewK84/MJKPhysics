//! The oblique-flow solver (#22): the axial solve to the bit with no edgewise speed, closed forms
//! for a flat blade, the mirror image for the other spin, the hub moments of the flap springs,
//! the flags, and the errors.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    Blade, FlapHinge, LOCK_DENSITY_KG_M3, LOCK_LIFT_SLOPE, Losses, Polar, PolarRow, Propeller,
    RelativeWind, RotorError, RotorLoads, Spin, Station,
};
use mjk_env::{Air, Atmosphere};

const DEGREE: f64 = PI / 180.0;
const FIRST_ALPHA_RAD: f64 = -20.0 * DEGREE;
const ALPHA_STEP_RAD: f64 = 0.5 * DEGREE;
const POINTS: u32 = 91;
const RADIUS_M: f64 = 0.127;
const SPEED_RAD_S: f64 = 5000.0 * PI / 30.0;
const TEN_INCH: [(f64, f64, f64); 6] = [
    (0.15, 0.109, 21.11),
    (0.30, 0.176, 24.11),
    (0.50, 0.223, 17.06),
    (0.75, 0.197, 10.27),
    (0.90, 0.130, 7.27),
    (1.00, 0.042, 5.04),
];
const BOTH_LOSSES: Losses = Losses {
    tip: true,
    root: true,
};

fn sea_level() -> Air {
    Atmosphere::standard().at(0.0).unwrap_or(Air {
        temperature_k: f64::NAN,
        pressure_pa: f64::NAN,
        density_kg_m3: f64::NAN,
        speed_of_sound_m_s: f64::NAN,
        dynamic_viscosity_pa_s: f64::NAN,
    })
}

/// One polar row, lift `slope·α` and constant `drag`, from −20° to 25°.
fn linear_polar(slope: f64, drag: f64) -> Result<Polar, RotorError> {
    let lift: Vec<f64> = (0..POINTS)
        .map(|k| slope * (FIRST_ALPHA_RAD + ALPHA_STEP_RAD * f64::from(k)))
        .collect();
    let drags = vec![drag; lift.len()];
    let row = PolarRow {
        reynolds: 1e5,
        first_alpha_rad: FIRST_ALPHA_RAD,
        alpha_step_rad: ALPHA_STEP_RAD,
        lift: &lift,
        drag: &drags,
    };
    Polar::new(&[row], 5.0)
}

fn blade(stations: &[(f64, f64, f64)], losses: Losses) -> Result<Blade, RotorError> {
    let stations: Vec<Station> = stations
        .iter()
        .map(|&(radius_ratio, chord_ratio, twist_deg)| Station {
            radius_ratio,
            chord_ratio,
            twist_rad: twist_deg * DEGREE,
        })
        .collect();
    Blade::new(RADIUS_M, 2, &stations, 24, losses)
}

fn ten_inch(hinge: Option<FlapHinge>) -> Result<Propeller, RotorError> {
    let propeller = Propeller::new(blade(&TEN_INCH, BOTH_LOSSES)?, linear_polar(5.7, 0.02)?);
    Ok(hinge.map_or(propeller, |hinge| propeller.with_flap_hinge(hinge)))
}

/// Zero of either sign.
fn is_zero(value: f64) -> bool {
    value.abs() < f64::MIN_POSITIVE
}

fn oblique(
    propeller: &Propeller,
    axial_m_s: f64,
    edgewise_m_s: f64,
    spin: Spin,
) -> Result<RotorLoads, RotorError> {
    let wind = RelativeWind {
        axial_m_s,
        edgewise_m_s,
    };
    propeller.solve_oblique(SPEED_RAD_S, wind, spin, &sea_level())
}

#[test]
fn with_no_edgewise_speed_the_axial_solve_is_returned_to_the_bit() {
    let flexible = FlapHinge::new(4.0, 1.2).unwrap();
    for hinge in [None, Some(flexible)] {
        let propeller = ten_inch(hinge).unwrap();
        for axial_m_s in [-1.0, 0.0, 3.0] {
            let axial = propeller
                .solve(SPEED_RAD_S, axial_m_s, &sea_level())
                .unwrap();
            for spin in [Spin::CounterClockwise, Spin::Clockwise] {
                let loads = oblique(&propeller, axial_m_s, 0.0, spin).unwrap();
                assert_eq!(loads.thrust_n.to_bits(), axial.thrust_n.to_bits());
                assert_eq!(loads.torque_n_m.to_bits(), axial.torque_n_m.to_bits());
                assert_eq!(loads.power_w.to_bits(), axial.power_w.to_bits());
                assert_eq!(loads.validity.axial, axial.validity);
                assert_eq!(loads.validity.is_valid(), axial.validity.is_valid());
                assert!(is_zero(loads.h_force_n));
                assert!(is_zero(loads.side_force_n));
                assert!(is_zero(loads.roll_moment_n_m));
                assert!(is_zero(loads.pitch_moment_n_m));
                assert!(is_zero(loads.advance_ratio));
                assert!(is_zero(loads.flapping.longitudinal_rad));
                assert!(is_zero(loads.flapping.lateral_rad));
            }
        }
    }
}

/// The axial path's coning, from its own thrust, is the edgewise path's in the limit.
#[test]
fn the_coning_is_continuous_at_zero_edgewise_speed() {
    let hinge = FlapHinge::new(4.0, 1.2).unwrap();
    let propeller = ten_inch(Some(hinge)).unwrap();
    let still = oblique(&propeller, 0.0, 0.0, Spin::CounterClockwise).unwrap();
    let creeping = oblique(&propeller, 0.0, 1e-6, Spin::CounterClockwise).unwrap();
    assert!(still.flapping.coning_rad > 0.005, "{:?}", still.flapping);
    let relative = creeping.flapping.coning_rad / still.flapping.coning_rad - 1.0;
    assert!(relative.abs() < 1e-6, "{relative}");
    assert!((creeping.thrust_n / still.thrust_n - 1.0).abs() < 1e-6);
    assert!(creeping.flapping.longitudinal_rad.abs() < 1e-8);
    assert!(creeping.validity.is_valid());
}

/// A flat, untwisted blade of a symmetric airfoil with no losses lifts nothing at zero axial
/// speed; its drag alone gives `H = N_b·½ρC_dΩV·Σcr·dr` and
/// `Q = N_b·½ρC_d·Σc·r·dr·(Ω²r² + V²/2)`, Eq. (ROTF-5) averaged over azimuth.
#[test]
fn a_flat_blade_has_the_closed_form_drag() {
    let no_losses = Losses {
        tip: false,
        root: false,
    };
    let flat = blade(
        &[(0.2, 0.12, 0.0), (0.6, 0.2, 0.0), (1.0, 0.08, 0.0)],
        no_losses,
    )
    .unwrap();
    let drag = 0.03;
    let propeller = Propeller::new(flat, linear_polar(6.0, drag).unwrap());
    let edgewise = 9.0;
    let loads = oblique(&propeller, 0.0, edgewise, Spin::CounterClockwise).unwrap();
    let rho = sea_level().density_kg_m3;
    let (mut h_force, mut torque) = (0.0, 0.0);
    for annulus in flat.annuli() {
        let (r, area) = (annulus.radius_m, annulus.chord_m * annulus.width_m);
        h_force += 2.0 * 0.5 * rho * drag * SPEED_RAD_S * edgewise * area * r;
        torque += 2.0
            * 0.5
            * rho
            * drag
            * area
            * r
            * (SPEED_RAD_S * SPEED_RAD_S * r * r + 0.5 * edgewise * edgewise);
    }
    assert!(loads.thrust_n.abs() < 1e-12 * h_force, "{}", loads.thrust_n);
    assert!(
        (loads.h_force_n / h_force - 1.0).abs() < 1e-12,
        "{} vs {h_force}",
        loads.h_force_n
    );
    assert!(
        (loads.torque_n_m / torque - 1.0).abs() < 1e-12,
        "{} vs {torque}",
        loads.torque_n_m
    );
    assert!(
        loads.side_force_n.abs() < 1e-12 * h_force,
        "{}",
        loads.side_force_n
    );
    let power = loads.torque_n_m * SPEED_RAD_S;
    assert_eq!(loads.power_w.to_bits(), power.to_bits());
}

/// Clockwise, the rotor is the mirror image: `y` reverses and nothing else changes.
#[test]
fn the_other_spin_mirrors_the_side_force_roll_and_lateral_flap() {
    let hinge = FlapHinge::new(5.0, 1.3).unwrap();
    let propeller = ten_inch(Some(hinge)).unwrap();
    let counter = oblique(&propeller, 1.0, 5.0, Spin::CounterClockwise).unwrap();
    let clockwise = oblique(&propeller, 1.0, 5.0, Spin::Clockwise).unwrap();
    assert!(
        counter.side_force_n.abs() > 1e-4,
        "{}",
        counter.side_force_n
    );
    assert!(
        counter.roll_moment_n_m.abs() > 1e-5,
        "{}",
        counter.roll_moment_n_m
    );
    assert!(counter.flapping.lateral_rad.abs() > 1e-4);
    assert_eq!(
        clockwise.side_force_n.to_bits(),
        (-counter.side_force_n).to_bits()
    );
    assert_eq!(
        clockwise.roll_moment_n_m.to_bits(),
        (-counter.roll_moment_n_m).to_bits()
    );
    assert_eq!(
        clockwise.flapping.lateral_rad.to_bits(),
        (-counter.flapping.lateral_rad).to_bits()
    );
    let mirrored = RotorLoads {
        side_force_n: counter.side_force_n,
        roll_moment_n_m: counter.roll_moment_n_m,
        flapping: counter.flapping,
        ..clockwise
    };
    assert_eq!(mirrored, counter);
}

/// Each blade's spring moment `I_bΩ²(ν²−1)β`, Eq. (ROTF-11), summed over the blades.
#[test]
fn the_hub_moments_are_the_flap_springs() {
    let (lock, ratio) = (5.0, 1.3);
    let propeller = ten_inch(Some(FlapHinge::new(lock, ratio).unwrap())).unwrap();
    let loads = oblique(&propeller, 0.5, 7.0, Spin::CounterClockwise).unwrap();
    assert_eq!(LOCK_DENSITY_KG_M3.to_bits(), 1.225_f64.to_bits());
    assert_eq!(LOCK_LIFT_SLOPE.to_bits(), (2.0 * PI).to_bits());
    let chord = blade(&TEN_INCH, BOTH_LOSSES)
        .unwrap()
        .chord_three_quarters_m();
    assert!((chord / (0.197 * RADIUS_M) - 1.0).abs() < 1e-15);
    let inertia =
        LOCK_DENSITY_KG_M3 * LOCK_LIFT_SLOPE * chord * RADIUS_M * RADIUS_M * RADIUS_M * RADIUS_M
            / lock;
    let spring = inertia * SPEED_RAD_S * SPEED_RAD_S * (ratio * ratio - 1.0);
    let (roll, pitch) = (
        -spring * loads.flapping.lateral_rad,
        spring * loads.flapping.longitudinal_rad,
    );
    assert!((loads.roll_moment_n_m / roll - 1.0).abs() < 1e-12);
    assert!((loads.pitch_moment_n_m / pitch - 1.0).abs() < 1e-12);
    assert!(loads.pitch_moment_n_m < 0.0, "the disk tilts back, nose up");
    assert!((loads.advance_ratio - 7.0 / (SPEED_RAD_S * RADIUS_M)).abs() < 1e-15);
}

/// A rigid blade has no flapping, no spring and no hub moment, so its side force comes only
/// from the drag's asymmetry.
#[test]
fn rigid_blades_have_no_hub_moments() {
    let propeller = ten_inch(None).unwrap();
    let loads = oblique(&propeller, 0.0, 6.0, Spin::CounterClockwise).unwrap();
    assert!(is_zero(loads.roll_moment_n_m));
    assert!(is_zero(loads.pitch_moment_n_m));
    assert!(loads.h_force_n > 0.0);
    assert!(loads.validity.is_valid(), "{:?}", loads.validity);
}

#[test]
fn the_advance_ratio_and_the_advancing_tip_are_flagged() {
    let propeller = ten_inch(None).unwrap();
    let limit = 0.3 * SPEED_RAD_S * RADIUS_M;
    let below = oblique(&propeller, 0.0, 0.99 * limit, Spin::CounterClockwise).unwrap();
    assert!(!below.validity.advance_ratio_above_limit);
    let above = oblique(&propeller, 0.0, 1.01 * limit, Spin::CounterClockwise).unwrap();
    assert!(above.validity.advance_ratio_above_limit);
    assert!(!above.validity.is_valid());
    // A 95 m/s tip is Mach 0.279 alone; 10 m/s of edgewise speed takes the advancing tip over.
    let fast = 95.0 / RADIUS_M;
    let wind = RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 10.0,
    };
    let loads = propeller
        .solve_oblique(fast, wind, Spin::CounterClockwise, &sea_level())
        .unwrap();
    assert!(loads.validity.axial.tip_mach_above_limit);
    assert!(!loads.validity.advance_ratio_above_limit);
    let axial = propeller.solve(fast, 0.0, &sea_level()).unwrap();
    assert!(!axial.validity.tip_mach_above_limit);
    // A 100 m/s advancing tip is Mach 0.294; 30 m/s of climb takes it to 0.307.
    let edge = RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 5.0,
    };
    let level = propeller
        .solve_oblique(fast, edge, Spin::CounterClockwise, &sea_level())
        .unwrap();
    assert!(!level.validity.axial.tip_mach_above_limit);
    let climbing = RelativeWind {
        axial_m_s: 30.0,
        ..edge
    };
    let climb = propeller
        .solve_oblique(fast, climbing, Spin::CounterClockwise, &sea_level())
        .unwrap();
    assert!(climb.validity.axial.tip_mach_above_limit);
}

/// The band is `−2 ≤ V/v_h < 0` with `v_h = √(T/2ρπR²)` from the present thrust, Eq. (ROTF-7):
/// a scan of descent speeds across its lower edge, and climb.
#[test]
fn the_vortex_ring_band_follows_the_present_thrust() {
    let propeller = ten_inch(None).unwrap();
    let rho = sea_level().density_kg_m3;
    let (mut inside, mut outside) = (0, 0);
    for step in 0..24 {
        let axial = -2.0 - f64::from(step);
        let loads = oblique(&propeller, axial, 3.0, Spin::CounterClockwise).unwrap();
        let hover = (loads.thrust_n.abs() / (2.0 * rho * PI * RADIUS_M * RADIUS_M)).sqrt();
        let expected = axial >= -2.0 * hover;
        assert_eq!(
            loads.validity.axial.vortex_ring_state, expected,
            "{axial} m/s against v_h = {hover} m/s"
        );
        if expected {
            inside += 1;
        } else {
            outside += 1;
        }
    }
    assert!(
        inside > 2 && outside > 2,
        "{inside} inside, {outside} outside"
    );
    let climbing = oblique(&propeller, 1.0, 3.0, Spin::CounterClockwise).unwrap();
    assert!(!climbing.validity.axial.vortex_ring_state);
}

#[test]
fn bad_inputs_are_errors() {
    let propeller = ten_inch(None).unwrap();
    for edgewise in [-1.0, f64::NAN, f64::INFINITY] {
        let error = oblique(&propeller, 0.0, edgewise, Spin::CounterClockwise).unwrap_err();
        assert!(
            matches!(
                error,
                RotorError::Range {
                    name: "the edgewise speed",
                    ..
                }
            ),
            "{error:?}"
        );
    }
    let wind = RelativeWind {
        axial_m_s: f64::NAN,
        edgewise_m_s: 2.0,
    };
    let air = sea_level();
    let error = propeller
        .solve_oblique(SPEED_RAD_S, wind, Spin::Clockwise, &air)
        .unwrap_err();
    assert!(matches!(
        error,
        RotorError::Parameter {
            name: "the axial velocity",
            ..
        }
    ));
    let stopped = RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 2.0,
    };
    let still = propeller
        .solve_oblique(0.0, stopped, Spin::Clockwise, &air)
        .unwrap_err();
    assert!(matches!(
        still,
        RotorError::Parameter {
            name: "the rotor speed",
            ..
        }
    ));
}

#[test]
fn hinges_need_a_positive_lock_number_and_a_frequency_ratio_of_at_least_one() {
    for lock in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let error = FlapHinge::new(lock, 1.1).unwrap_err();
        assert!(matches!(
            error,
            RotorError::Parameter {
                name: "the Lock number",
                ..
            }
        ));
    }
    for ratio in [0.99, f64::NAN, f64::INFINITY] {
        let error = FlapHinge::new(5.0, ratio).unwrap_err();
        assert!(matches!(
            error,
            RotorError::Range {
                name: "the flap frequency ratio",
                ..
            }
        ));
    }
    let hinge = FlapHinge::new(5.0, 1.0).unwrap();
    assert_eq!(hinge.lock_number().to_bits(), 5.0_f64.to_bits());
    assert_eq!(hinge.frequency_ratio().to_bits(), 1.0_f64.to_bits());
    let error = FlapHinge::new(5.0, 0.5).unwrap_err();
    assert_eq!(
        error.to_string(),
        "the flap frequency ratio must be finite and at least 1; found 0.5"
    );
    let propeller = ten_inch(Some(hinge)).unwrap();
    assert_eq!(propeller.flap_hinge(), Some(hinge));
    assert_eq!(ten_inch(None).unwrap().flap_hinge(), None);
}

/// With no spring, `ν = 1`, the cyclic flap is set by aerodynamic damping alone and the hub
/// carries no moment.
#[test]
fn an_articulated_blade_passes_no_moment_to_the_hub() {
    let propeller = ten_inch(Some(FlapHinge::new(6.0, 1.0).unwrap())).unwrap();
    let loads = oblique(&propeller, 0.0, 6.0, Spin::CounterClockwise).unwrap();
    assert!(is_zero(loads.roll_moment_n_m));
    assert!(is_zero(loads.pitch_moment_n_m));
    assert!(
        loads.flapping.longitudinal_rad < 0.0,
        "{:?}",
        loads.flapping
    );
    assert!(loads.validity.is_valid(), "{:?}", loads.validity);
}

/// Light, unsprung blades past the advance-ratio limit flap so far that the passes between
/// inflow and flapping have not settled; below the limit they have.
#[test]
fn unsettled_flapping_is_flagged() {
    let propeller = ten_inch(Some(FlapHinge::new(8.0, 1.0).unwrap())).unwrap();
    let fast = oblique(&propeller, 0.0, 30.0, Spin::CounterClockwise).unwrap();
    assert!(fast.validity.flapping_unconverged, "{:?}", fast.flapping);
    assert!(!fast.validity.is_valid());
    let heavy = ten_inch(Some(FlapHinge::new(20.0, 1.0).unwrap())).unwrap();
    let settled = oblique(&heavy, 0.0, 19.0, Spin::CounterClockwise).unwrap();
    assert!(
        !settled.validity.flapping_unconverged,
        "{:?}",
        settled.flapping
    );
}

#[test]
fn a_negative_rotor_speed_is_an_error() {
    let propeller = ten_inch(None).unwrap();
    let wind = RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 2.0,
    };
    for speed in [-SPEED_RAD_S, f64::NAN, f64::INFINITY] {
        let error = propeller
            .solve_oblique(speed, wind, Spin::CounterClockwise, &sea_level())
            .unwrap_err();
        assert!(
            matches!(
                error,
                RotorError::Parameter {
                    name: "the rotor speed",
                    ..
                }
            ),
            "{speed}: {error:?}"
        );
    }
}

/// A polar of two rows that every annulus's Reynolds number misses, from −20° to 25°.
fn distant_polar() -> Result<Polar, RotorError> {
    let lift: Vec<f64> = (0..POINTS)
        .map(|k| 5.7 * (FIRST_ALPHA_RAD + ALPHA_STEP_RAD * f64::from(k)))
        .collect();
    let drag = vec![0.02; lift.len()];
    let row = |reynolds| PolarRow {
        reynolds,
        first_alpha_rad: FIRST_ALPHA_RAD,
        alpha_step_rad: ALPHA_STEP_RAD,
        lift: &lift,
        drag: &drag,
    };
    Polar::new(&[row(1e7), row(2e7)], 5.0)
}

/// Every annulus is counted once, however many of its azimuths miss the polar's rows; and a
/// blade twisted below zero lift leaves every annulus unbracketed in edgewise flow too.
#[test]
fn the_flags_count_every_annulus_in_edgewise_flow() {
    let ten = blade(&TEN_INCH, BOTH_LOSSES).unwrap();
    let missed = Propeller::new(ten, distant_polar().unwrap());
    let off_polar = oblique(&missed, 0.0, 6.0, Spin::CounterClockwise).unwrap();
    assert_eq!(off_polar.validity.axial.reynolds_out_of_range, 24);
    assert_eq!(off_polar.validity.axial.unbracketed, 0);
    let twisted = TEN_INCH.map(|(radius, chord, _)| (radius, chord, -8.0));
    let backward = Propeller::new(
        blade(&twisted, BOTH_LOSSES).unwrap(),
        linear_polar(5.7, 0.02).unwrap(),
    );
    let pulling = oblique(&backward, 0.0, 6.0, Spin::CounterClockwise).unwrap();
    assert_eq!(pulling.validity.axial.unbracketed, 24);
    assert_eq!(pulling.validity.axial.reynolds_out_of_range, 0);
    assert!(pulling.thrust_n < 0.0);
}
