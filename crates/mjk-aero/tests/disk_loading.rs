//! Where on its disk a rotor carries its thrust (#68): sums that give back the thrust of the loads,
//! the advancing side, and momentum theory's own answers for an even disk.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    Blade, BladeSpread, DiskLoading, FlapHinge, InducedFlow, LOADING_RINGS, LOADING_SECTORS,
    Losses, Polar, PolarRow, Propeller, RelativeWind, RotorError, Spin, Station,
    momentum_induced_m_s,
};
use mjk_env::{Air, Atmosphere};

const DEGREE: f64 = PI / 180.0;
const RADIUS_M: f64 = 0.127;
const SPEED_RAD_S: f64 = 500.0;

fn sea_level() -> Air {
    Atmosphere::standard().at(0.0).unwrap_or(Air {
        temperature_k: f64::NAN,
        pressure_pa: f64::NAN,
        density_kg_m3: f64::NAN,
        speed_of_sound_m_s: f64::NAN,
        dynamic_viscosity_pa_s: f64::NAN,
    })
}

/// A tapered, twisted 10-inch propeller of two blades and `annuli` annuli, with lift `5.7 α`.
fn propeller(annuli: usize) -> Result<Propeller, RotorError> {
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
    let stations = [(0.15, 0.11, 21.0), (0.5, 0.22, 17.0), (1.0, 0.05, 5.0)].map(
        |(radius_ratio, chord_ratio, twist_deg)| Station {
            radius_ratio,
            chord_ratio,
            twist_rad: twist_deg * DEGREE,
        },
    );
    let losses = Losses {
        tip: true,
        root: true,
    };
    let blade = Blade::new(RADIUS_M, 2, &stations, annuli, losses)?;
    Ok(Propeller::new(blade, Polar::new(&[row], 5.0)?))
}

/// The same on a flapping hinge.
fn hinged(annuli: usize) -> Result<Propeller, RotorError> {
    Ok(propeller(annuli)?.with_flap_hinge(FlapHinge::new(4.0, 1.2)?))
}

fn wind(axial_m_s: f64, edgewise_m_s: f64) -> RelativeWind {
    RelativeWind {
        axial_m_s,
        edgewise_m_s,
    }
}

fn close(found: f64, expected: f64, tolerance: f64) -> bool {
    (found - expected).abs() <= tolerance
}

fn thrust_n(propeller: &Propeller, at: RelativeWind) -> Result<f64, RotorError> {
    let spin = Spin::CounterClockwise;
    let loads = propeller.solve_oblique(SPEED_RAD_S, at, spin, &sea_level())?;
    Ok(loads.thrust_n)
}

/// The mean of the values of `rings` over the sectors from `first` on, `count` of them.
fn mean(rings: &[[f64; LOADING_SECTORS]; LOADING_RINGS], first: usize, count: u32) -> f64 {
    let taken = usize::try_from(count).unwrap_or(0);
    let sum: f64 = rings
        .iter()
        .flat_map(|ring| ring.iter().cycle().skip(first).take(taken))
        .sum();
    sum / f64::from(count) / 8.0
}

#[test]
fn the_sectors_give_back_the_thrust() -> Result<(), RotorError> {
    // 24 annuli fit the 8 rings, 25 and 5 do not.
    for annuli in [24, 25, 5] {
        let both = (propeller(annuli)?, hinged(annuli)?);
        for blades in [&both.0, &both.1] {
            for at in [wind(0.0, 0.0), wind(3.0, 0.0), wind(1.0, 12.0)] {
                let loading = blades.disk_loading(SPEED_RAD_S, at, &sea_level(), None)?;
                let expected = thrust_n(blades, at)?;
                assert!(expected > 1.0);
                let found = loading.thrust_n();
                assert!(
                    close(found, expected, 1e-10 * expected),
                    "{found} N, not {expected}"
                );
            }
        }
    }
    Ok(())
}

#[test]
fn the_sectors_give_back_the_thrust_in_a_given_flow() -> Result<(), RotorError> {
    let (air, at) = (sea_level(), wind(1.0, 9.0));
    let induced = InducedFlow {
        uniform_m_s: 5.0,
        sine_m_s: 0.4,
        cosine_m_s: 1.5,
    };
    let both = (propeller(24)?, hinged(24)?);
    for blades in [&both.0, &both.1] {
        let profile = blades.inflow_profile(SPEED_RAD_S, &air)?;
        let spin = Spin::CounterClockwise;
        let solved = blades.solve_with_inflow(SPEED_RAD_S, at, spin, &air, &profile, &induced)?;
        let loading = blades.disk_loading(SPEED_RAD_S, at, &air, Some((&profile, &induced)))?;
        let expected = solved.loads.thrust_n;
        assert!(close(loading.thrust_n(), expected, 1e-10 * expected));
        // More flow goes down through the trailing side, sectors 18 to 5, than the leading one.
        let (behind, ahead) = (
            mean(&loading.induced_m_s, 18, 12),
            mean(&loading.induced_m_s, 6, 12),
        );
        assert!(behind > ahead + 0.5, "{behind} and {ahead} m/s");
    }
    Ok(())
}

#[test]
fn a_hover_is_the_same_all_around_and_carries_most_where_the_blades_are_widest()
-> Result<(), RotorError> {
    let loading = propeller(24)?.disk_loading(SPEED_RAD_S, wind(0.0, 0.0), &sea_level(), None)?;
    assert!(close(loading.root_m, 0.15 * RADIUS_M, 1e-15) && close(loading.tip_m, RADIUS_M, 0.0));
    let mut means = Vec::new();
    for ring in &loading.pressure_pa {
        let first = ring.first().copied().unwrap_or(f64::NAN);
        assert!(
            ring.iter()
                .all(|own| close(*own, first, 1e-9 * first.abs()))
        );
        means.push(first);
    }
    let most = means.iter().copied().fold(0.0, f64::max);
    // The chord is greatest halfway to the tip, which is in the fourth ring.
    let at = means.iter().position(|own| *own >= most);
    assert_eq!(at, Some(3), "{means:?}");
    let density = sea_level().density_kg_m3;
    let hover = (loading.thrust_n() / (2.0 * density * PI * RADIUS_M * RADIUS_M)).sqrt();
    assert!(close(
        mean(&loading.induced_m_s, 0, 24),
        hover,
        0.15 * hover
    ));
    Ok(())
}

#[test]
fn the_flow_of_a_ring_is_that_of_the_annuli_in_it() -> Result<(), RotorError> {
    let (blades, air) = (propeller(8)?, sea_level());
    let loading = blades.disk_loading(SPEED_RAD_S, wind(0.0, 0.0), &air, None)?;
    let profile = blades.inflow_profile(SPEED_RAD_S, &air)?;
    for (ring, ratio) in loading.induced_m_s.iter().zip(profile.ratios()) {
        let expected = ratio * profile.hover_m_s();
        assert!(
            ring.iter().all(|own| close(*own, expected, 1e-9)),
            "{ring:?}, not {expected}"
        );
    }
    Ok(())
}

#[test]
fn the_advancing_side_carries_more() -> Result<(), RotorError> {
    let loading = propeller(24)?.disk_loading(SPEED_RAD_S, wind(0.5, 12.0), &sea_level(), None)?;
    let advancing = mean(&loading.pressure_pa, 1, 11);
    let retreating = mean(&loading.pressure_pa, 13, 11);
    assert!(
        advancing > 1.3 * retreating,
        "{advancing} and {retreating} Pa"
    );
    Ok(())
}

#[test]
fn an_even_disk_is_momentum_theory() {
    let (radius_m, density) = (0.3, 1.2);
    let area_m2 = PI * radius_m * radius_m;
    let thrust = 2.0 * density * area_m2 * 25.0;
    // 5 m/s in hover; in climb and descent the roots of v² + V v = 25; T/(2ρAV) at speed.
    for (at, expected) in [
        (wind(0.0, 0.0), 5.0),
        (wind(3.0, 0.0), -1.5 + (2.25_f64 + 25.0).sqrt()),
        (wind(0.0, 200.0), 0.125),
    ] {
        let found = momentum_induced_m_s(thrust, radius_m, density, at);
        assert!(close(found, expected, 1e-5), "{found} m/s, not {expected}");
        let back = momentum_induced_m_s(
            -thrust,
            radius_m,
            density,
            wind(-at.axial_m_s, at.edgewise_m_s),
        );
        assert!(
            close(back, -expected, 1e-5),
            "{back} m/s, not {}",
            -expected
        );
    }
    assert!(close(
        momentum_induced_m_s(0.0, radius_m, density, wind(4.0, 0.0)),
        0.0,
        1e-12
    ));
    let disk = DiskLoading::even(thrust, radius_m, density, wind(0.0, 0.0));
    assert!(close(disk.root_m, 0.0, 0.0) && close(disk.tip_m, radius_m, 0.0));
    assert!(close(
        disk.areas_m2().iter().sum::<f64>() * 24.0,
        area_m2,
        1e-14
    ));
    assert!(close(disk.thrust_n(), thrust, 1e-10));
    assert!(close(disk.scaled(0.25).thrust_n(), 0.25 * thrust, 1e-10));
    assert!(close(
        mean(&disk.scaled(0.25).induced_m_s, 0, 24),
        5.0,
        1e-9
    ));
    // The same spread for another thrust, but not for a push the other way.
    let other = disk.carrying(3.0).map(|own| own.thrust_n());
    assert!(other.is_some_and(|own| close(own, 3.0, 1e-12)));
    assert!(disk.carrying(-3.0).is_none() && disk.carrying(0.0).is_none());
    assert!(DiskLoading::default().carrying(3.0).is_none());
}

#[test]
fn blades_spread_a_thrust_from_another_model() -> Result<(), RotorError> {
    let air = sea_level();
    let blades = propeller(24)?;
    let spread = BladeSpread::new(propeller(24)?, SPEED_RAD_S, &air)?;
    // A hover, with its own thrust, as the blades alone.
    let own_n = thrust_n(&blades, wind(0.0, 0.0))?;
    let alone = blades.disk_loading(SPEED_RAD_S, wind(0.0, 0.0), &air, None)?;
    let hover = spread.at(own_n, SPEED_RAD_S, wind(0.0, 0.0), &air);
    let rings = hover.unwrap_or_default().pressure_pa;
    for (found, expected) in rings.iter().zip(&alone.pressure_pa) {
        let pairs = found.iter().zip(expected);
        assert!(pairs.clone().all(|(a, b)| close(*a, *b, 1e-6 * b)));
    }
    // Forward: whatever thrust is asked for, with the slope of a skewed wake from front to back.
    let forward = wind(1.0, 10.0);
    let skewed = spread.at(7.0, SPEED_RAD_S, forward, &air);
    let disk = skewed.unwrap_or_default();
    assert!(close(disk.thrust_n(), 7.0, 1e-9));
    let mean_m_s = momentum_induced_m_s(7.0, RADIUS_M, air.density_kg_m3, forward);
    let through_m_s = 1.0 + mean_m_s;
    let half_skew = 0.5 * libm::atan2(10.0, through_m_s);
    let tip = disk.induced_m_s.last().copied().unwrap_or_default();
    let [behind, ahead] = [0, 12].map(|sector| tip.get(sector).copied().unwrap_or(f64::NAN));
    // The last ring's middle is at (1 + 0.89375) / 2 of the radius.
    let slope = 15.0 * PI / 32.0 * libm::tan(half_skew) * mean_m_s * 0.946_875;
    assert!(
        close(0.5 * (behind - ahead), slope, 1e-9),
        "{behind} and {ahead} m/s, not ±{slope}"
    );
    // The blades give no push upward there, nor any while they stand.
    assert!(spread.at(-7.0, SPEED_RAD_S, forward, &air).is_none());
    assert!(spread.at(7.0, 0.0, forward, &air).is_none());
    Ok(())
}
