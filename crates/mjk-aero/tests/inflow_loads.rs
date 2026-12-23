//! A propeller's loads with the induced flow as a state (#109): the quasi-steady solve in hover,
//! the rate that Pitt and Peters' published model gives for the same loads, the mirror image for
//! the other spin, flow upward through the disk, flapping, and the errors.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    Blade, FlapHinge, InducedFlow, InflowLoading, InflowLoads, InflowProfile, InflowStates,
    LEAST_FLOW, Losses, Polar, PolarRow, Propeller, RelativeWind, RotorError, Spin, Station,
    inflow_rate,
};
use mjk_dynamics::Coordinates;
use mjk_env::{Air, Atmosphere};

const DEGREE: f64 = PI / 180.0;
const RADIUS_M: f64 = 0.127;
const SPEED_RAD_S: f64 = 500.0;
const TIP_M_S: f64 = SPEED_RAD_S * RADIUS_M;
const DISK_M2: f64 = PI * RADIUS_M * RADIUS_M;

fn sea_level() -> Air {
    Atmosphere::standard().at(0.0).unwrap_or(Air {
        temperature_k: f64::NAN,
        pressure_pa: f64::NAN,
        density_kg_m3: f64::NAN,
        speed_of_sound_m_s: f64::NAN,
        dynamic_viscosity_pa_s: f64::NAN,
    })
}

/// Lift `5.7 α` and constant drag, from −20° to 25°.
fn polar() -> Result<Polar, RotorError> {
    let lift: Vec<f64> = (0..91_u32)
        .map(|k| 5.7 * DEGREE * (0.5 * f64::from(k) - 20.0))
        .collect();
    let drag = vec![0.02; lift.len()];
    let row = PolarRow {
        reynolds: 1e5,
        first_alpha_rad: -20.0 * DEGREE,
        alpha_step_rad: 0.5 * DEGREE,
        lift: &lift,
        drag: &drag,
    };
    Polar::new(&[row], 5.0)
}

/// A tapered, twisted 10-inch propeller of two blades, pitched by `pitch_deg` more.
fn propeller(pitch_deg: f64) -> Result<Propeller, RotorError> {
    let stations = [(0.15, 0.11, 21.0), (0.5, 0.22, 17.0), (1.0, 0.05, 5.0)].map(
        |(radius_ratio, chord_ratio, twist_deg)| Station {
            radius_ratio,
            chord_ratio,
            twist_rad: (twist_deg + pitch_deg) * DEGREE,
        },
    );
    let losses = Losses {
        tip: true,
        root: true,
    };
    let blade = Blade::new(RADIUS_M, 2, &stations, 24, losses)?;
    Ok(Propeller::new(blade, polar()?))
}

/// The same propeller on a hinge so stiff that it barely flaps, but whose springs still carry
/// the thrust's moments to the hub, Eq. (ROTF-11).
fn stiff() -> Result<Propeller, RotorError> {
    Ok(propeller(0.0)?.with_flap_hinge(FlapHinge::new(4.0, 1000.0)?))
}

fn wind(axial_m_s: f64, edgewise_m_s: f64) -> RelativeWind {
    RelativeWind {
        axial_m_s,
        edgewise_m_s,
    }
}

fn solve(
    propeller: &Propeller,
    at: RelativeWind,
    profile: &InflowProfile,
    induced: &InducedFlow,
) -> Result<InflowLoads, RotorError> {
    let spin = Spin::CounterClockwise;
    propeller.solve_with_inflow(SPEED_RAD_S, at, spin, &sea_level(), profile, induced)
}

fn fields(flow: InducedFlow) -> [f64; 3] {
    [flow.uniform_m_s, flow.sine_m_s, flow.cosine_m_s]
}

fn assert_near(found: [f64; 3], expected: [f64; 3], tolerance: f64) {
    for (value, wanted) in found.into_iter().zip(expected) {
        assert!((value - wanted).abs() < tolerance, "{found:?} {expected:?}");
    }
}

#[test]
fn in_hover_the_profile_gives_the_quasi_steady_loads_at_rest() {
    let air = sea_level();
    for hinge in [None, Some(FlapHinge::new(4.0, 1.2).unwrap())] {
        let rigid = propeller(0.0).unwrap();
        let rotor = hinge.map_or(rigid, |hinge| rigid.with_flap_hinge(hinge));
        let profile = rotor.inflow_profile(SPEED_RAD_S, &air).unwrap();
        let still = wind(0.0, 0.0);
        let steady = rotor
            .solve_oblique(SPEED_RAD_S, still, Spin::CounterClockwise, &air)
            .unwrap();
        let hover_m_s = (steady.thrust_n / (2.0 * air.density_kg_m3 * DISK_M2)).sqrt();
        assert!((profile.hover_m_s() / hover_m_s - 1.0).abs() < 1e-14);
        assert_eq!(profile.hover(), InducedFlow::even(profile.hover_m_s()));
        let (blade, unused) = profile.ratios().split_at(24);
        assert!(blade.iter().all(|ratio| (0.1..3.0).contains(ratio)));
        assert!(unused.iter().all(|ratio| ratio.abs() < f64::MIN_POSITIVE));
        let found = solve(&rotor, still, &profile, &profile.hover()).unwrap();
        assert!(!found.held);
        assert!((found.loads.thrust_n / steady.thrust_n - 1.0).abs() < 1e-12);
        assert!((found.loads.torque_n_m / steady.torque_n_m - 1.0).abs() < 1e-12);
        assert!((found.loads.flapping.coning_rad - steady.flapping.coning_rad).abs() < 1e-9);
        assert_near(fields(found.rate), [0.0; 3], 1e-8);
    }
}

/// The rate is the published model's, for the thrust and the moments the hub reports.
#[test]
fn the_rate_is_pitt_and_peters_for_the_reported_loads() {
    let (rotor, air) = (stiff().unwrap(), sea_level());
    let profile = rotor.inflow_profile(SPEED_RAD_S, &air).unwrap();
    let unit = air.density_kg_m3 * DISK_M2 * TIP_M_S * TIP_M_S;
    for (at, uniform, sine, cosine) in [
        (wind(0.0, 0.0), 5.0, 1.0, -0.5),
        (wind(2.0, 6.0), 4.0, 0.0, 0.0),
        (wind(-1.5, 12.0), 4.5, 0.8, 1.7),
    ] {
        let induced = InducedFlow {
            uniform_m_s: uniform,
            sine_m_s: sine,
            cosine_m_s: cosine,
        };
        let found = solve(&rotor, at, &profile, &induced).unwrap();
        assert!(!found.held && !found.loads.validity.flapping_unconverged);
        let states = InflowStates {
            uniform: uniform / TIP_M_S,
            sine: sine / TIP_M_S,
            cosine: cosine / TIP_M_S,
        };
        let loading = InflowLoading {
            advance_ratio: at.edgewise_m_s / TIP_M_S,
            climb_ratio: at.axial_m_s / TIP_M_S,
            thrust_coefficient: found.loads.thrust_n / unit,
            sine_moment_coefficient: -found.loads.roll_moment_n_m / (unit * RADIUS_M),
            cosine_moment_coefficient: found.loads.pitch_moment_n_m / (unit * RADIUS_M),
        };
        let rate = inflow_rate(&states, &loading).unwrap();
        let expected = [rate.uniform, rate.sine, rate.cosine].map(|r| r * SPEED_RAD_S * TIP_M_S);
        assert_near(fields(found.rate), expected, 0.02);
        assert!(fields(found.rate).iter().any(|value| value.abs() > 100.0));
    }
}

/// More inflow on one side unloads it: the harmonics act on the blades where they should.
#[test]
fn a_harmonic_unloads_the_side_it_blows_down_on() {
    let (rotor, air) = (stiff().unwrap(), sea_level());
    let profile = rotor.inflow_profile(SPEED_RAD_S, &air).unwrap();
    let still = wind(0.0, 0.0);
    let sine = InducedFlow {
        sine_m_s: 1.0,
        ..profile.hover()
    };
    let cosine = InducedFlow {
        cosine_m_s: 1.0,
        ..profile.hover()
    };
    let (advancing, trailing) = (
        solve(&rotor, still, &profile, &sine).unwrap().loads,
        solve(&rotor, still, &profile, &cosine).unwrap().loads,
    );
    // Less thrust on the advancing side is a positive roll moment, Eq. (ROTF-11).
    assert!(advancing.roll_moment_n_m > 1e-3);
    assert!(advancing.pitch_moment_n_m.abs() < 1e-6);
    // Its size, for small inflow angles: `¼ρaBΩ v_s Σ c r³/R Δr`, the harmonic growing with r/R.
    let blade: f64 = rotor
        .blade()
        .annuli()
        .map(|part| part.chord_m * libm::pow(part.radius_m, 3.0) / RADIUS_M * part.width_m)
        .sum();
    let thin_n_m = 0.25 * air.density_kg_m3 * 5.7 * 2.0 * SPEED_RAD_S * blade;
    let ratio = advancing.roll_moment_n_m / thin_n_m;
    assert!((ratio - 1.0).abs() < 0.05, "{ratio}");
    // The same harmonic a quarter turn on: less thrust at the trailing edge.
    let turned = advancing.roll_moment_n_m + trailing.pitch_moment_n_m;
    assert!(turned.abs() < 1e-6 * advancing.roll_moment_n_m, "{turned}");
}

#[test]
fn the_other_spin_mirrors_the_loads_and_keeps_the_rate() {
    let air = sea_level();
    let rotor = propeller(0.0)
        .unwrap()
        .with_flap_hinge(FlapHinge::new(4.0, 1.2).unwrap());
    let profile = rotor.inflow_profile(SPEED_RAD_S, &air).unwrap();
    let induced = InducedFlow {
        sine_m_s: 0.6,
        cosine_m_s: 1.1,
        ..profile.hover()
    };
    let [one, other] = [Spin::CounterClockwise, Spin::Clockwise].map(|spin| {
        rotor
            .solve_with_inflow(SPEED_RAD_S, wind(1.0, 8.0), spin, &air, &profile, &induced)
            .unwrap()
    });
    assert_eq!(one.rate, other.rate);
    assert_eq!(one.loads.thrust_n.to_bits(), other.loads.thrust_n.to_bits());
    assert!(one.loads.side_force_n.abs() > 1e-4);
    assert_eq!(
        one.loads.side_force_n.to_bits(),
        (-other.loads.side_force_n).to_bits()
    );
}

/// In fast descent past the disk's own inflow the wake is held at a tenth of the hover's, and
/// flagged; the loads still see the air as it is.
#[test]
fn air_from_below_is_held_and_flagged() {
    let (rotor, air) = (stiff().unwrap(), sea_level());
    let profile = rotor.inflow_profile(SPEED_RAD_S, &air).unwrap();
    let least = LEAST_FLOW * profile.hover_m_s();
    let edge = wind(least - profile.hover_m_s(), 5.0);
    let inside = RelativeWind {
        axial_m_s: edge.axial_m_s + 1e-6,
        ..edge
    };
    let outside = RelativeWind {
        axial_m_s: edge.axial_m_s - 1e-6,
        ..edge
    };
    assert!(
        !solve(&rotor, inside, &profile, &profile.hover())
            .unwrap()
            .held
    );
    assert!(
        solve(&rotor, outside, &profile, &profile.hover())
            .unwrap()
            .held
    );
    let falling = solve(&rotor, wind(-12.0, 5.0), &profile, &profile.hover()).unwrap();
    assert!(falling.held);
    assert!(fields(falling.rate).iter().all(|rate| rate.is_finite()));
    let level = solve(&rotor, wind(0.0, 5.0), &profile, &profile.hover()).unwrap();
    assert!(falling.loads.thrust_n > level.loads.thrust_n);
}

/// A stopped rotor's flow dies away: Eq. (ROTF-15) with no thrust, whose rates in still air are
/// `-2v₀²` and `-v₀v` over the model's apparent masses, and in a wind the published model's.
#[test]
fn a_stopped_rotors_flow_dies_away() {
    let rotor = propeller(0.0).unwrap();
    let profile = rotor.inflow_profile(SPEED_RAD_S, &sea_level()).unwrap();
    let induced = InducedFlow {
        uniform_m_s: 4.0,
        sine_m_s: 1.0,
        cosine_m_s: -0.5,
    };
    let rate = |at| fields(rotor.stopped_inflow_rate(at, &profile, &induced));
    let uniform = -2.0 * 4.0 * 4.0 * 3.0 * PI / (8.0 * RADIUS_M);
    let gradient = -4.0 * 45.0 * PI / (16.0 * RADIUS_M);
    let expected = [uniform, gradient, -0.5 * gradient];
    assert_near(rate(wind(0.0, 0.0)), expected, 1e-9);
    let at = wind(2.0, 6.0);
    let states = InflowStates {
        uniform: 4.0 / TIP_M_S,
        sine: 1.0 / TIP_M_S,
        cosine: -0.5 / TIP_M_S,
    };
    let loading = InflowLoading {
        advance_ratio: at.edgewise_m_s / TIP_M_S,
        climb_ratio: at.axial_m_s / TIP_M_S,
        thrust_coefficient: 0.0,
        sine_moment_coefficient: 0.0,
        cosine_moment_coefficient: 0.0,
    };
    let published = inflow_rate(&states, &loading).unwrap();
    let scale = SPEED_RAD_S * TIP_M_S;
    let in_wind = [published.uniform, published.sine, published.cosine].map(|one| one * scale);
    assert_near(rate(at), in_wind, 1e-9);
}

/// Sinking through its own flow, a stopped rotor's wake is held at a least flow in proportion to
/// the hover's, Eq. (ROTF-17), so the flow still dies away, only slower.
#[test]
fn a_stopped_rotors_wake_is_held_at_the_least_flow() {
    let rotor = propeller(0.0).unwrap();
    let profile = rotor.inflow_profile(SPEED_RAD_S, &sea_level()).unwrap();
    let even = InducedFlow::even(4.0);
    let rate = rotor.stopped_inflow_rate(wind(-10.0, 0.0), &profile, &even);
    let least_m_s = LEAST_FLOW * profile.hover_m_s();
    let expected = -2.0 * least_m_s * 4.0 * 3.0 * PI / (8.0 * RADIUS_M);
    assert_near(fields(rate), [expected, 0.0, 0.0], 1e-9);
}

/// A hover's induced velocity goes with the square root of its thrust, so with the rotor speed.
#[test]
fn a_hovers_flow_is_in_proportion_to_the_rotor_speed() {
    let rotor = propeller(0.0).unwrap();
    let profile = rotor.inflow_profile(SPEED_RAD_S, &sea_level()).unwrap();
    let at = |speed_rad_s| fields(profile.hover_at(speed_rad_s));
    let hover_m_s = profile.hover_m_s();
    assert_near(at(SPEED_RAD_S), [hover_m_s, 0.0, 0.0], 1e-15);
    assert_near(at(1.5 * SPEED_RAD_S), [1.5 * hover_m_s, 0.0, 0.0], 1e-14);
    assert_near(at(0.0), [0.0; 3], 1e-15);
}

#[test]
fn unsettled_flapping_is_flagged() {
    let air = sea_level();
    let rotor = propeller(0.0).unwrap();
    let profile = rotor.inflow_profile(SPEED_RAD_S, &air).unwrap();
    let flaps = |lock: f64, ratio: f64, edgewise_m_s: f64| {
        let hinged = rotor.with_flap_hinge(FlapHinge::new(lock, ratio).unwrap());
        let found = solve(&hinged, wind(0.0, edgewise_m_s), &profile, &profile.hover()).unwrap();
        found.loads.validity.flapping_unconverged
    };
    assert!(!flaps(4.0, 1.2, 8.0));
    assert!(flaps(1e4, 1.0, 40.0), "blades with next to no inertia");
}

#[test]
fn bad_inputs_are_errors() {
    let air = sea_level();
    let rotor = propeller(0.0).unwrap();
    for speed in [0.0, -1.0, f64::NAN] {
        let error = rotor.inflow_profile(speed, &air).unwrap_err();
        assert!(matches!(error, RotorError::Parameter { .. }));
    }
    let feathered = propeller(-40.0).unwrap().inflow_profile(SPEED_RAD_S, &air);
    assert!(matches!(
        feathered,
        Err(RotorError::Parameter {
            name: "the hover thrust",
            ..
        })
    ));
    // Blades of no chord have a thrust of exactly zero, which no hover can use.
    let bare = [0.15, 1.0].map(|radius_ratio| Station {
        radius_ratio,
        chord_ratio: 0.0,
        twist_rad: 0.2,
    });
    let bladeless = Blade::new(RADIUS_M, 2, &bare, 24, rotor.blade().losses()).unwrap();
    let still = Propeller::new(bladeless, polar().unwrap()).inflow_profile(SPEED_RAD_S, &air);
    assert!(still.is_err(), "{still:?}");
    let profile = rotor.inflow_profile(SPEED_RAD_S, &air).unwrap();
    let hover = profile.hover();
    let attempt = |speed: f64, at: RelativeWind| {
        rotor.solve_with_inflow(speed, at, Spin::Clockwise, &air, &profile, &hover)
    };
    for (speed, at) in [
        (0.0, wind(0.0, 0.0)),
        (f64::NAN, wind(0.0, 0.0)),
        (SPEED_RAD_S, wind(f64::NAN, 0.0)),
        (SPEED_RAD_S, wind(0.0, -1.0)),
    ] {
        let steady = rotor.solve_oblique(speed, at, Spin::Clockwise, &air);
        let (error, expected) = (attempt(speed, at).unwrap_err(), steady.unwrap_err());
        assert_eq!(error.to_string(), expected.to_string());
    }
}

/// A state in a vector space: what an integrator needs.
#[test]
fn induced_flows_add_and_scale() {
    let flow = InducedFlow {
        uniform_m_s: 1.0,
        sine_m_s: 2.0,
        cosine_m_s: 3.0,
    };
    let sum = flow * 5.0 + InducedFlow::even(10.0);
    assert_near(fields(sum), [15.0, 10.0, 15.0], 1e-15);
    assert_near(fields(flow + flow), [2.0, 4.0, 6.0], 1e-15);
    assert_eq!(flow.velocities(), flow);
    assert_eq!(flow.positions(), InducedFlow::even(0.0));
    assert_eq!(flow.project(), flow);
}
