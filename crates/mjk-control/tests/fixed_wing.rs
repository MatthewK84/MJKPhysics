//! The fixed-wing inner loops and pilot modes in closed form (#49).

use mjk_control::fixed_wing::{
    AttitudeDemand, AxisGains, InnerLoops, MAX_LEAD_RAD, WingControls, WingFeedback, WingGains,
    WingLimits, WingPilot, WingPilotCommand, WingState, YawGains,
};
use mjk_control::multirotor::{PidGains, Sticks};
use mjk_math::Vec3;

const DT_S: f64 = 0.01;

const fn rate(p: f64, i: f64, ff: f64) -> PidGains {
    PidGains {
        p,
        i,
        d: 0.0,
        ff,
        integral_limit: 0.5,
        d_cutoff_hz: 0.0,
    }
}

const fn gains() -> WingGains {
    WingGains {
        airspeed_m_s: 20.0,
        trim: WingControls {
            elevator_rad: -0.04,
            aileron_rad: 0.01,
            rudder_rad: 0.02,
            throttle: 0.4,
        },
        trim_pitch_rad: 0.05,
        roll: AxisGains {
            angle_p: 4.0,
            rate: rate(0.1, 1.0, 0.2),
            max_rate_rad_s: 1.5,
        },
        pitch: AxisGains {
            angle_p: 3.0,
            rate: rate(-0.2, -2.0, -0.4),
            max_rate_rad_s: 0.75,
        },
        yaw: Some(YawGains {
            sideslip_p: 2.0,
            rate: rate(-0.3, -3.0, -0.1),
        }),
        limits: WingLimits {
            max_bank_rad: 0.8,
            max_pitch_rad: 0.4,
            min_pitch_rad: -0.3,
            max_alpha_rad: 0.25,
        },
        gravity_m_s2: 10.0,
    }
}

const fn level() -> WingState {
    WingState {
        roll_rad: 0.0,
        pitch_rad: 0.0,
        omega_b: Vec3::zero(),
        airspeed_m_s: 20.0,
        alpha_rad: 0.0,
        beta_rad: 0.0,
    }
}

fn close(found: f64, wanted: f64) -> bool {
    (found - wanted).abs() < 1e-14
}

/// The body rates asked for on the way to `demand`.
fn rates_for(demand: AttitudeDemand, state: &WingState) -> [f64; 3] {
    let mut loops = InnerLoops::new(gains());
    loops.update(&demand, state, WingFeedback::default(), DT_S);
    loops.rate_setpoint().to_array()
}

fn assert_rates(demand: AttitudeDemand, state: &WingState, wanted: [f64; 3]) {
    let found = rates_for(demand, state);
    let same = found.iter().zip(&wanted).all(|(a, b)| close(*a, *b));
    assert!(same, "{found:?}, not {wanted:?}");
}

fn attitude(roll_rad: f64, pitch_rad: f64) -> AttitudeDemand {
    AttitudeDemand {
        roll_rad,
        pitch_rad,
        ..AttitudeDemand::default()
    }
}

#[test]
fn an_attitudes_error_asks_for_rates_within_limits() {
    assert_rates(attitude(0.1, 0.0), &level(), [0.4, 0.0, 0.0]);
    assert_rates(attitude(0.0, 0.1), &level(), [0.0, 0.3, 0.0]);
    assert_rates(attitude(0.7, 0.35), &level(), [1.5, 0.75, 0.0]);
    assert_rates(attitude(-0.7, -0.29), &level(), [-1.5, -0.75, 0.0]);
    // Past the envelope the demand is the envelope's edge: 0.8 of bank, 0.4 and −0.3 of pitch.
    let near = WingState {
        roll_rad: 0.7,
        pitch_rad: 0.0,
        ..level()
    };
    let far = rates_for(attitude(2.0, 0.0), &near);
    let edge = rates_for(attitude(0.8, 0.0), &near);
    assert!(close(far[0], edge[0]) && far[0] < 0.5, "{far:?}");
    let steep = |pitch_rad: f64| WingState {
        pitch_rad,
        ..level()
    };
    assert_rates(attitude(0.0, 1.0), &steep(0.3), [0.0, 0.3, 0.0]);
    assert_rates(attitude(0.0, -1.0), &steep(-0.2), [0.0, -0.3, 0.0]);
}

/// A steady bank asks for the turn it makes, whose rate `g tan φ / V` is split over the axes.
#[test]
fn a_bank_asks_for_its_coordinated_turn() {
    let (roll, pitch) = (0.5, 0.2);
    let banked = WingState {
        roll_rad: roll,
        pitch_rad: pitch,
        airspeed_m_s: 25.0,
        ..level()
    };
    let turn = 10.0 * libm::tan(roll) / 25.0;
    let across = turn * libm::cos(pitch);
    let along = -turn * libm::sin(pitch);
    let wanted = [along, across * libm::sin(roll), across * libm::cos(roll)];
    assert_rates(attitude(roll, pitch), &banked, wanted);

    // A nose rate of 0.3 splits over pitch and yaw.
    let [_, wanted_pitch, wanted_yaw] = wanted;
    let up = 3.0 * 0.1;
    let lifted = [
        along,
        wanted_pitch + up * libm::cos(roll),
        wanted_yaw - up * libm::sin(roll),
    ];
    assert_rates(attitude(roll, pitch + 0.1), &banked, lifted);

    // Past the envelope's bank the turn asked for grows no further, and neither does it below
    // half the design airspeed.
    let upset = WingState {
        roll_rad: 1.4,
        airspeed_m_s: 4.0,
        ..level()
    };
    let most = 10.0 * libm::tan(0.8) / 10.0;
    let edge = [-1.5, most * libm::sin(1.4), most * libm::cos(1.4)];
    assert_rates(attitude(0.0, 0.0), &upset, edge);
}

#[test]
fn sideslip_and_the_stall_are_kept_away_from() {
    let slipping = WingState {
        beta_rad: 0.1,
        ..level()
    };
    assert_rates(attitude(0.0, 0.0), &slipping, [0.0, 0.0, 0.2]);
    let held = AttitudeDemand {
        sideslip_rad: 0.04,
        ..AttitudeDemand::default()
    };
    assert_rates(held, &slipping, [0.0, 0.0, 0.12]);

    let at = |alpha_rad: f64| WingState {
        alpha_rad,
        ..level()
    };
    let up = attitude(0.0, 0.1);
    assert_rates(up, &at(0.1), [0.0, 0.3, 0.0]);
    assert_rates(up, &at(0.2), [0.0, 0.15, 0.0]);
    assert_rates(up, &at(0.35), [0.0, -0.3, 0.0]);
}

/// The controls for a rate of 0.4 about every axis asked for and 0.1 found, `steps` steps in.
fn deflected(airspeed_m_s: f64, feedback: WingFeedback, steps: usize) -> WingControls {
    let mut loops = InnerLoops::new(gains());
    let state = WingState {
        omega_b: Vec3::new(0.1, 0.1, 0.1),
        airspeed_m_s,
        beta_rad: 0.2,
        ..level()
    };
    let demand = AttitudeDemand {
        roll_rad: 0.1,
        pitch_rad: 0.4 / 3.0,
        throttle: 0.7,
        ..AttitudeDemand::default()
    };
    (0..steps).for_each(|_| {
        loops.update(&demand, &state, feedback, DT_S);
    });
    loops.update(&demand, &state, feedback, DT_S)
}

/// The deflections of `deflected` for a feedforward and feedback of these sizes and an integral
/// that has run for these many steps.
fn expected(ahead: f64, back: f64, steps: [f64; 3]) -> [f64; 3] {
    let [elevator, aileron, rudder] = steps.map(|count| 0.3 * count * DT_S);
    [
        -0.04 - 0.4 * 0.4 * ahead - (0.2 * 0.3 + 2.0 * elevator) * back,
        0.01 + 0.2 * 0.4 * ahead + (0.1 * 0.3 + 1.0 * aileron) * back,
        0.02 - 0.1 * 0.4 * ahead - (0.3 * 0.3 + 3.0 * rudder) * back,
    ]
}

fn assert_deflections(found: &WingControls, wanted: [f64; 3]) {
    let all = [found.elevator_rad, found.aileron_rad, found.rudder_rad];
    let same = all.iter().zip(&wanted).all(|(a, b)| close(*a, *b));
    assert!(same, "{all:?}, not {wanted:?}");
}

/// Feedforward falls as the airspeed and feedback as its square, down to half the design airspeed.
#[test]
fn deflections_shrink_with_airspeed() {
    let free = WingFeedback::default();
    assert_deflections(&deflected(20.0, free, 0), expected(1.0, 1.0, [0.0; 3]));
    assert_deflections(&deflected(40.0, free, 0), expected(0.5, 0.25, [0.0; 3]));
    assert_deflections(&deflected(10.0, free, 0), expected(2.0, 4.0, [0.0; 3]));
    assert_deflections(&deflected(2.0, free, 0), expected(2.0, 4.0, [0.0; 3]));
}

/// A control that was cut keeps its own integral still, and no other's.
#[test]
fn integrals_run_unless_their_control_is_cut() {
    let cut = |elevator_cut: bool, aileron_cut: bool, rudder_cut: bool| WingFeedback {
        elevator_cut,
        aileron_cut,
        rudder_cut,
    };
    for (feedback, steps) in [
        (cut(false, false, false), [5.0, 5.0, 5.0]),
        (cut(true, false, false), [0.0, 5.0, 5.0]),
        (cut(false, true, false), [5.0, 0.0, 5.0]),
        (cut(false, false, true), [5.0, 5.0, 0.0]),
    ] {
        assert_deflections(&deflected(20.0, feedback, 5), expected(1.0, 1.0, steps));
    }
}

#[test]
fn rudder_and_throttle_pass_through() {
    let free = WingFeedback::default();
    let demand = AttitudeDemand {
        rudder_rad: 0.1,
        throttle: 0.7,
        ..AttitudeDemand::default()
    };
    let found = InnerLoops::new(gains()).update(&demand, &level(), free, DT_S);
    assert!(close(found.rudder_rad, 0.12) && close(found.throttle, 0.7));

    let without = WingGains {
        yaw: None,
        ..gains()
    };
    let slipping = WingState {
        beta_rad: 0.3,
        omega_b: Vec3::new(0.0, 0.0, 1.0),
        ..level()
    };
    let mut tailless = InnerLoops::new(without);
    let plain = tailless.update(&demand, &slipping, free, DT_S);
    assert!(close(plain.rudder_rad, 0.12), "{plain:?}");
    assert!(close(tailless.rate_setpoint().z, 0.0));
    assert_eq!(tailless.gains(), &without);

    for (asked, given) in [(1.7, 1.0), (-0.2, 0.0)] {
        let far = AttitudeDemand {
            throttle: asked,
            ..demand
        };
        let clamped = tailless.update(&far, &level(), free, DT_S);
        assert!(close(clamped.throttle, given));
    }
}

const fn sticks(roll: f64, pitch: f64, yaw: f64, throttle: f64) -> Sticks {
    Sticks {
        roll,
        pitch,
        yaw,
        throttle,
    }
}

fn assert_demand(found: &AttitudeDemand, wanted: [f64; 5]) {
    let all = [
        found.roll_rad,
        found.pitch_rad,
        found.sideslip_rad,
        found.rudder_rad,
        found.throttle,
    ];
    let same = all.iter().zip(&wanted).all(|(a, b)| close(*a, *b));
    assert!(same, "{all:?}, not {wanted:?}");
}

/// Released sticks are the trim, and full ones the envelope's edges.
#[test]
fn stabilized_sticks_set_the_attitude() {
    for (asked, wanted) in [
        (sticks(0.0, 0.0, 0.0, 0.0), [0.0, 0.05, 0.0, 0.0, 0.4]),
        (sticks(1.0, 1.0, 1.0, 1.0), [0.8, 0.4, 0.0, -0.2, 1.0]),
        (sticks(-1.0, -1.0, -1.0, -1.0), [-0.8, -0.3, 0.0, 0.2, 0.0]),
        (sticks(0.5, 0.5, 0.5, 0.5), [0.4, 0.225, 0.0, -0.1, 0.7]),
        (sticks(0.0, -0.5, 0.0, -0.5), [0.0, -0.125, 0.0, 0.0, 0.2]),
    ] {
        let mut pilot = WingPilot::new(WingPilotCommand::Stabilized(asked));
        assert_demand(&pilot.demand(&level(), &gains(), DT_S), wanted);
    }
}

/// Fly-by-wire moves the attitude it holds at the sticks' rates, no further than its lead and the
/// envelope, and starts again from the aircraft's own after another mode.
#[test]
fn fly_by_wire_turns_an_attitude_and_keeps_it() {
    let now = WingState {
        roll_rad: 0.3,
        pitch_rad: 0.1,
        ..level()
    };
    let turning = WingPilotCommand::FlyByWire(sticks(0.5, -0.4, 0.5, 0.0));
    let mut pilot = WingPilot::new(turning);
    let (roll, pitch) = (0.5 * 1.5 * DT_S, -0.4 * 0.75 * DT_S);
    let first = pilot.demand(&now, &gains(), DT_S);
    assert_demand(&first, [0.3 + roll, 0.1 + pitch, -0.1, 0.0, 0.4]);
    let second = pilot.demand(&now, &gains(), DT_S);
    assert_demand(
        &second,
        [0.3 + 2.0 * roll, 0.1 + 2.0 * pitch, -0.1, 0.0, 0.4],
    );

    pilot.ask(WingPilotCommand::FlyByWire(Sticks::default()));
    let kept = pilot.demand(&now, &gains(), DT_S);
    assert_demand(&kept, [second.roll_rad, second.pitch_rad, 0.0, 0.0, 0.4]);

    pilot.ask(WingPilotCommand::Stabilized(Sticks::default()));
    pilot.demand(&now, &gains(), DT_S);
    pilot.ask(WingPilotCommand::FlyByWire(Sticks::default()));
    let again = pilot.demand(&now, &gains(), DT_S);
    assert_demand(&again, [0.3, 0.1, 0.0, 0.0, 0.4]);
}

#[test]
fn fly_by_wire_leads_only_so_far() {
    let hold = |now: &WingState, asked: Sticks| {
        let mut pilot = WingPilot::new(WingPilotCommand::FlyByWire(asked));
        (0..500).for_each(|_| {
            pilot.demand(now, &gains(), DT_S);
        });
        let demand = pilot.demand(now, &gains(), DT_S);
        [demand.roll_rad, demand.pitch_rad]
    };
    let at = |roll_rad: f64, pitch_rad: f64| WingState {
        roll_rad,
        pitch_rad,
        ..level()
    };
    let up = sticks(1.0, 1.0, 0.0, 0.0);
    let down = sticks(-1.0, -1.0, 0.0, 0.0);
    for (found, wanted) in [
        (hold(&at(0.0, 0.0), up), [MAX_LEAD_RAD, MAX_LEAD_RAD]),
        (
            hold(&at(0.1, 0.1), down),
            [0.1 - MAX_LEAD_RAD, 0.1 - MAX_LEAD_RAD],
        ),
        (hold(&at(0.7, 0.2), up), [0.8, 0.4]),
        (hold(&at(-0.7, -0.2), down), [-0.8, -0.3]),
    ] {
        let same = found.iter().zip(&wanted).all(|(a, b)| close(*a, *b));
        assert!(same, "{found:?}, not {wanted:?}");
    }
}

#[test]
fn sticks_out_of_range_are_named() {
    for (odd, axis) in [
        (sticks(1.1, 0.0, 0.0, 0.0), "roll"),
        (sticks(0.0, -1.1, 0.0, 0.0), "pitch"),
        (sticks(0.0, 0.0, f64::NAN, 0.0), "yaw"),
        (sticks(0.0, 0.0, 0.0, 2.0), "throttle"),
    ] {
        for command in [
            WingPilotCommand::Stabilized(odd),
            WingPilotCommand::FlyByWire(odd),
        ] {
            let refused = command.check().map_err(|error| (error.axis, error.limit));
            assert_eq!(refused, Err((axis, 1.0)));
        }
    }
    let edges = WingPilotCommand::FlyByWire(sticks(1.0, -1.0, 1.0, -1.0));
    assert_eq!(edges.check(), Ok(()));
    assert_eq!(WingPilot::new(edges).command(), &edges);
}
