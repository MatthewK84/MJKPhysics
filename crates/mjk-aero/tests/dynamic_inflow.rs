//! Pitt and Peters' dynamic inflow (#22): its steady state is Glauert's uniform inflow with the
//! skewed wake's gradient, its rate matches the book's matrices built out in full, it relaxes
//! toward the steady state, and inputs it cannot use are errors.

use core::f64::consts::PI;

use mjk_aero::rotor::{
    HARMONIC_MASS, InflowLoading, InflowStates, RotorError, UNIFORM_MASS, inflow_rate,
};

/// Glauert's uniform inflow `λ₀ = C_T/(2√(μ² + (λ_c + λ₀)²))`, by 200 halvings.
fn glauert(loading: &InflowLoading) -> f64 {
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..200 {
        let middle = 0.5 * (low + high);
        let total = loading.climb_ratio + middle;
        let resultant = (loading.advance_ratio * loading.advance_ratio + total * total).sqrt();
        if 2.0 * middle * resultant < loading.thrust_coefficient {
            low = middle;
        } else {
            high = middle;
        }
    }
    0.5 * (low + high)
}

fn loading(advance_ratio: f64, climb_ratio: f64, thrust_coefficient: f64) -> InflowLoading {
    InflowLoading {
        advance_ratio,
        climb_ratio,
        thrust_coefficient,
        ..InflowLoading::default()
    }
}

#[test]
fn the_steady_state_is_glauert_with_the_skewed_wake_gradient() {
    for (mu, climb, thrust) in [
        (0.0, 0.0, 0.008),
        (0.05, 0.0, 0.008),
        (0.15, 0.01, 0.006),
        (0.3, -0.01, 0.01),
    ] {
        let load = loading(mu, climb, thrust);
        let uniform = glauert(&load);
        let skew = libm::atan2(mu, climb + uniform);
        let states = InflowStates {
            uniform,
            sine: 0.0,
            cosine: 15.0 * PI / 32.0 * libm::tan(0.5 * skew) * uniform,
        };
        let rate = inflow_rate(&states, &load).unwrap();
        for value in [rate.uniform, rate.sine, rate.cosine] {
            assert!(value.abs() < 1e-12, "μ = {mu}: {rate:?}");
        }
    }
}

/// In hover the gain matrix is `diag(1/2, 1, 1)/λ₀`: a sine moment `C_s` holds `λ₁s = C_s/λ₀`.
#[test]
fn in_hover_a_moment_holds_its_own_harmonic() {
    let load = InflowLoading {
        sine_moment_coefficient: 0.0004,
        cosine_moment_coefficient: -0.0003,
        ..loading(0.0, 0.0, 0.008)
    };
    let uniform = (0.004_f64).sqrt();
    let states = InflowStates {
        uniform,
        sine: 0.0004 / uniform,
        cosine: -0.0003 / uniform,
    };
    let rate = inflow_rate(&states, &load).unwrap();
    for value in [rate.uniform, rate.sine, rate.cosine] {
        assert!(value.abs() < 1e-15, "{rate:?}");
    }
}

/// `M⁻¹(C − L⁻¹λ)` with `L` of Eq. (ROTF-13) written out as a full matrix and inverted here.
fn by_matrices(states: &InflowStates, load: &InflowLoading) -> [f64; 3] {
    let total = load.climb_ratio + states.uniform;
    let mu = load.advance_ratio;
    let resultant = (mu * mu + total * total).sqrt();
    let mass_flow = (mu * mu + total * (total + states.uniform)) / resultant;
    let skew = libm::atan2(mu, total);
    let (b, c) = (15.0 * PI / 64.0 * libm::tan(0.5 * skew), libm::cos(skew));
    // Rows and columns: uniform, sine, cosine.
    let gain = [
        [0.5 / resultant, 0.0, -b / mass_flow],
        [0.0, 4.0 / (mass_flow * (1.0 + c)), 0.0],
        [b / resultant, 0.0, 4.0 * c / (mass_flow * (1.0 + c))],
    ];
    let lambda = [states.uniform, states.sine, states.cosine];
    let forcing = [
        load.thrust_coefficient,
        load.sine_moment_coefficient,
        load.cosine_moment_coefficient,
    ];
    let masses = [8.0 / (3.0 * PI), 16.0 / (45.0 * PI), 16.0 / (45.0 * PI)];
    let mut rate = [0.0; 3];
    for (((slot, row), force), mass) in rate.iter_mut().zip(invert(gain)).zip(forcing).zip(masses) {
        let restoring: f64 = row.iter().zip(lambda).map(|(a, x)| a * x).sum();
        *slot = (force - restoring) / mass;
    }
    rate
}

/// The inverse of a 3×3 matrix by cofactors.
#[expect(
    clippy::many_single_char_names,
    reason = "the entries of a 3×3 matrix, a to i, as written in any textbook"
)]
fn invert([[a, b, c], [d, e, f], [g, h, i]]: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    [
        [e * i - f * h, c * h - b * i, b * f - c * e],
        [f * g - d * i, a * i - c * g, c * d - a * f],
        [d * h - e * g, b * g - a * h, a * e - b * d],
    ]
    .map(|row| row.map(|entry| entry / det))
}

#[test]
fn the_rate_matches_the_full_matrices() {
    assert_eq!(UNIFORM_MASS.to_bits(), (8.0 / (3.0 * PI)).to_bits());
    assert_eq!(HARMONIC_MASS.to_bits(), (16.0 / (45.0 * PI)).to_bits());
    for (mu, climb, uniform, sine, cosine) in [
        (0.0, 0.02, 0.05, 0.01, -0.02),
        (0.1, 0.0, 0.03, -0.004, 0.02),
        (0.25, -0.02, 0.04, 0.006, 0.01),
        (0.4, 0.05, 0.002, -0.003, 0.004),
    ] {
        let states = InflowStates {
            uniform,
            sine,
            cosine,
        };
        let load = InflowLoading {
            sine_moment_coefficient: 0.0002,
            cosine_moment_coefficient: -0.0005,
            ..loading(mu, climb, 0.007)
        };
        let rate = inflow_rate(&states, &load).unwrap();
        let expected = by_matrices(&states, &load);
        for (value, reference) in [rate.uniform, rate.sine, rate.cosine]
            .into_iter()
            .zip(expected)
        {
            assert!(
                (value - reference).abs() < 1e-12 * (1.0 + reference.abs()),
                "μ = {mu}: {value} vs {reference}"
            );
        }
    }
}

/// Too much inflow falls, too little rises: the states relax toward the steady state.
#[test]
fn the_states_relax_toward_the_steady_state() {
    let load = loading(0.12, 0.0, 0.008);
    let uniform = glauert(&load);
    let gradient = 15.0 * PI / 32.0 * libm::tan(0.5 * libm::atan2(0.12, uniform));
    for (factor, sign) in [(1.2, -1.0), (0.8, 1.0)] {
        let states = InflowStates {
            uniform: factor * uniform,
            sine: 0.01 * sign,
            cosine: gradient * uniform,
        };
        let rate = inflow_rate(&states, &load).unwrap();
        assert!(rate.uniform * sign > 0.0, "{rate:?}");
        assert!(rate.sine * sign < 0.0, "{rate:?}");
    }
}

#[test]
fn inputs_the_model_cannot_use_are_errors() {
    let states = InflowStates {
        uniform: 0.05,
        ..InflowStates::default()
    };
    let backward = inflow_rate(&states, &loading(-0.1, 0.0, 0.008)).unwrap_err();
    assert!(matches!(
        backward,
        RotorError::Range {
            name: "the advance ratio",
            ..
        }
    ));
    let nan = inflow_rate(&states, &loading(f64::NAN, 0.0, 0.008)).unwrap_err();
    assert!(matches!(
        nan,
        RotorError::Range {
            name: "the advance ratio",
            ..
        }
    ));
    for climb in [-0.05, -0.2, f64::NAN] {
        let up = inflow_rate(&states, &loading(0.1, climb, 0.008)).unwrap_err();
        assert!(matches!(
            up,
            RotorError::Range {
                name: "the total inflow ratio",
                ..
            }
        ));
    }
}

#[test]
fn states_and_loads_the_model_cannot_use_are_errors() {
    let states = InflowStates {
        uniform: 0.05,
        ..InflowStates::default()
    };
    // Climb outruns a negative induced inflow, or exactly cancels it in hover
    // (λ = 0.05, λ + λ₀ = 0): the wake's mass flow is not positive.
    for uniform in [-0.06, -0.05] {
        let reversed = InflowStates {
            uniform,
            ..InflowStates::default()
        };
        let mass_flow = inflow_rate(&reversed, &loading(0.0, 0.1, 0.008)).unwrap_err();
        assert!(
            matches!(
                mass_flow,
                RotorError::Parameter {
                    name: "the mass-flow parameter",
                    ..
                }
            ),
            "{uniform}"
        );
    }
    for bad in [f64::NAN, f64::INFINITY] {
        let harmonic = InflowStates {
            sine: bad,
            ..states
        };
        let sine = inflow_rate(&harmonic, &loading(0.1, 0.0, 0.008)).unwrap_err();
        assert!(matches!(sine, RotorError::Parameter { .. }));
        let cosine = InflowStates {
            cosine: bad,
            ..states
        };
        assert!(inflow_rate(&cosine, &loading(0.1, 0.0, 0.008)).is_err());
        let loaded = InflowLoading {
            cosine_moment_coefficient: bad,
            ..loading(0.1, 0.0, 0.008)
        };
        let coefficient = inflow_rate(&states, &loaded).unwrap_err();
        assert_eq!(
            coefficient.to_string(),
            format!("each loading coefficient must be finite; found {bad}")
        );
        assert!(inflow_rate(&states, &loading(0.1, 0.0, bad)).is_err());
    }
}
