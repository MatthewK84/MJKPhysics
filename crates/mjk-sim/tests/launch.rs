//! Launches of a fixed-wing aircraft by hand and by bungee cord
//! ([#58](https://github.com/MatthewK84/MJKPhysics/issues/58)): it leaves as fast as the push says, in
//! the direction the file says, and its motor starts when it may.

use mjk_dynamics::RigidBodyCoordinates;
use mjk_env::G0_M_S2;
use mjk_math::{StateHash, StateHasher, Vec3};
use mjk_sim::config::{Airframe, RouteScenario, load_airframe, load_route};
use mjk_sim::log::ColumnLog;
use mjk_sim::route::{RouteSession, fly_route};

const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const HAND: &str = include_str!("../../../scenarios/fixed-wing/x8-hand-launch.toml");
const BUNGEE: &str = include_str!("../../../scenarios/fixed-wing/x8-bungee.toml");

const TICK_S: f64 = 1e-3;

type Failure = Box<dyn std::error::Error>;

fn x8() -> Result<Airframe, Failure> {
    Ok(load_airframe("x8.toml", X8)?.airframe)
}

/// A route due east from 1 m up, launched as `launch` says.
fn route(launch: &str) -> String {
    format!(
        "schema_version = 1\nkind = \"route\"\nname = \"launch\"\nairframe = \"x8.toml\"\n\
         duration_s = 20.0\nstart_m = [3.0, 4.0, -1.0]\nairspeed_m_s = 18.0\n\
         [launch]\n{launch}\n\
         [[route]]\nwaypoint = {{ position_m = [3.0, 300.0, -30.0] }}\n\
         [[route]]\nloiter = {{ center_m = [200.0, 300.0, -30.0], radius_m = 90.0 }}\n"
    )
}

fn session(launch: &str) -> Result<RouteSession, Failure> {
    let scenario = load_route("launch.toml", &route(launch))?;
    Ok(RouteSession::new(&scenario, &x8()?)?)
}

/// When the launcher let go, if it has.
fn released_s(session: &RouteSession) -> Option<f64> {
    session.flight().launcher()?.released_s()
}

/// Flies until the launcher lets go, with the motor stopped all the way.
fn release(session: &mut RouteSession) -> Result<f64, Failure> {
    for _ in 0..5000 {
        session.step(1)?;
        if let Some(at_s) = released_s(session) {
            return Ok(at_s);
        }
        let speed = session
            .flight()
            .plant()
            .propeller_speed_rad_s(session.state());
        assert!(session.flight().plant().held().duty <= 0.0, "{speed}");
    }
    Err("it is never let go".into())
}

/// What the push adds is what Eqs. (LCH-2) and (LCH-4) say: the momentum and the energy of the aircraft
/// when it is let go, with what gravity and the air took on the way.
#[test]
fn the_push_gives_what_it_promises() -> Result<(), Failure> {
    let mass_kg = x8()?.mass.mass_kg();
    let climb = 15.0_f64.to_radians();
    let along = Vec3::new(0.0, libm::cos(climb), -libm::sin(climb));
    let slowing_n = mass_kg * G0_M_S2 * libm::sin(climb);
    let hand = "push = { hand = { impulse_n_s = 34.0, duration_s = 0.25 } }\nclimb_deg = 15.0";
    let bungee = "push = { bungee = { force_n = 120.0, end_force_n = 20.0, stroke_m = 5.0 } }\n\
                  climb_deg = 15.0";
    for (launch, is_thrown) in [(hand, true), (bungee, false)] {
        let mut own = session(launch)?;
        let (mut impulse_n_s, mut work_j) = (0.0, 0.0);
        for _ in 0..5000 {
            if released_s(&own).is_some() {
                break;
            }
            own.step(1)?;
            let state = own.state();
            let loads = own.flight().plant().loads(state).ok_or("loads")?;
            let speed = state.body.velocity.norm();
            let lost_n = slowing_n - loads.total.force_w.dot(along);
            impulse_n_s += lost_n * TICK_S;
            work_j += lost_n * speed * TICK_S;
        }
        let speed = own.state().body.velocity.norm();
        let (found, wanted) = if is_thrown {
            (mass_kg * speed + impulse_n_s, 34.0)
        } else {
            (0.5 * mass_kg * speed * speed + work_j, 350.0)
        };
        assert!((found / wanted - 1.0).abs() < 5e-3, "{found} {wanted}");
        assert!(speed > 9.0, "{speed}");
    }
    Ok(())
}

/// A thrown aircraft is let go when the throw ends, and a pulled one where the stroke ends, both on the
/// line they were pushed along and with the attitude they lay in.
#[test]
fn a_launch_keeps_to_its_line() -> Result<(), Failure> {
    let hand = "push = { hand = { impulse_n_s = 34.0, duration_s = 0.25 } }\nclimb_deg = 20.0";
    let mut thrown = session(hand)?;
    assert!((release(&mut thrown)? - 0.25).abs() < 1e-9);
    let bungee = "push = { bungee = { force_n = 120.0, stroke_m = 5.0 } }\nclimb_deg = 20.0";
    let mut pulled = session(bungee)?;
    let before = pulled.state().body;
    // Its nose is as far above the line as it is above its path in level flight.
    let level =
        session("push = { bungee = { force_n = 120.0, stroke_m = 5.0 } }\nclimb_deg = 0.0")?;
    let pitch =
        |body: RigidBodyCoordinates| body.to_state().map(|own| own.q_wb.to_euler().pitch_rad);
    let raised = pitch(before).zip(pitch(level.state().body));
    let raised_rad = raised.map(|(up, along)| up - along).ok_or("a state")?;
    assert!(
        (raised_rad - 20.0_f64.to_radians()).abs() < 1e-12,
        "{raised_rad}"
    );
    release(&mut pulled)?;
    let after = pulled.state().body;
    let gone = after.position - before.position;
    assert!((5.0..5.02).contains(&gone.norm()), "{gone:?}");
    let climb = 20.0_f64.to_radians();
    // Due east, as the first leg.
    let line = [0.0, libm::cos(climb), -libm::sin(climb)];
    for (own, wanted) in gone.to_array().into_iter().zip(line) {
        assert!((own / gone.norm() - wanted).abs() < 1e-9, "{gone:?}");
    }
    let turned = after.attitude + before.attitude * -1.0;
    assert!(turned.norm() < 1e-12, "{turned:?}");
    assert!(after.angular_velocity.norm() < 1e-12);
    Ok(())
}

/// The motor stays off for as long as the file says after the release, and then it runs.
#[test]
fn the_motor_waits_for_the_release() -> Result<(), Failure> {
    let launch = "push = { hand = { impulse_n_s = 34.0, duration_s = 0.25 } }\n\
                  climb_deg = 15.0\nmotor_delay_s = 0.2";
    let mut own = session(launch)?;
    own.step(449)?;
    let duty = |session: &RouteSession| session.flight().plant().held().duty;
    assert!(duty(&own) <= 0.0);
    own.step(20)?;
    assert!(duty(&own) > 0.0);
    // Without a delay it runs from the release on.
    let mut eager =
        session("push = { hand = { impulse_n_s = 34.0, duration_s = 0.25 } }\nclimb_deg = 15.0")?;
    eager.step(270)?;
    assert!(duty(&eager) > 0.0);
    Ok(())
}

/// A heading of its own turns the launch away from the first leg.
#[test]
fn a_launch_can_leave_on_another_heading() -> Result<(), Failure> {
    let launch = "push = { hand = { impulse_n_s = 34.0, duration_s = 0.25 } }\n\
                  climb_deg = 0.0\nheading_deg = 60.0";
    let mut own = session(launch)?;
    release(&mut own)?;
    let velocity = own.state().body.velocity;
    let course = libm::atan2(velocity.y, velocity.x).to_degrees();
    assert!((course - 60.0).abs() < 1e-6, "{course}");
    assert!(velocity.z.abs() < 1e-9, "{velocity:?}");
    Ok(())
}

/// A cord too weak for the ramp leaves the aircraft where it lies: it does not slide back.
#[test]
fn a_cord_too_weak_moves_nothing() -> Result<(), Failure> {
    let launch = "push = { bungee = { force_n = 5.0, stroke_m = 5.0 } }\nclimb_deg = 30.0";
    let mut own = session(launch)?;
    let before = own.state().body.position;
    own.step(1000)?;
    let after = own.state().body;
    assert!((after.position - before).norm() <= 0.0, "{after:?}");
    assert!(after.velocity.norm() <= 0.0);
    assert_eq!(released_s(&own), None);
    Ok(())
}

fn fingerprint(launched: &RouteSession) -> Option<u64> {
    let mut hasher = StateHasher::new();
    launched.flight().launcher()?.hash_state(&mut hasher);
    Some(hasher.finish())
}

/// The launcher's fingerprint changes once, when it lets go.
#[test]
fn letting_go_changes_the_fingerprint() -> Result<(), Failure> {
    let mut own =
        session("push = { bungee = { force_n = 120.0, stroke_m = 5.0 } }\nclimb_deg = 10.0")?;
    let held = fingerprint(&own);
    own.step(10)?;
    assert_eq!(fingerprint(&own), held);
    release(&mut own)?;
    let free = fingerprint(&own);
    assert_ne!(free, held);
    own.step(10)?;
    assert_eq!(fingerprint(&own), free);
    Ok(())
}

/// Both example launches climb away, never touch the ground, meet their limits and replay alike.
#[test]
fn the_example_launches_fly_away() -> Result<(), Failure> {
    for text in [HAND, BUNGEE] {
        let scenario = load_route("launch.toml", text)?;
        let flown = fly_route(&scenario, &x8()?)?;
        let failed: Vec<String> = flown
            .verdicts
            .iter()
            .filter(|own| !own.passed())
            .map(|own| format!("{own:?}"))
            .collect();
        assert!(failed.is_empty(), "{failed:?}");
        assert_eq!(flown.contacts.as_ref().map(ColumnLog::rows), Some(0));
        let again = fly_route(&scenario, &x8()?)?;
        assert_eq!(flown.final_hash, again.final_hash);
    }
    Ok(())
}

/// Where a route with this launch is refused, and why.
fn refused(launch: &str) -> Option<String> {
    load_route("launch.toml", &route(launch))
        .err()
        .map(|error| error.to_string())
}

/// Launches that make no sense are refused, naming the field.
#[test]
fn what_a_launch_refuses() {
    let hand = |impulse: f64, duration: f64| {
        format!(
            "push = {{ hand = {{ impulse_n_s = {impulse:?}, duration_s = {duration:?} }} }}\n\
             climb_deg = 10.0"
        )
    };
    let bungee = |force: f64, end: f64, stroke: f64| {
        format!(
            "push = {{ bungee = {{ force_n = {force:?}, end_force_n = {end:?}, stroke_m = {stroke:?} }} }}\n\
             climb_deg = 10.0"
        )
    };
    let good = "push = { hand = { impulse_n_s = 30.0, duration_s = 0.3 } }\n";
    for (launch, field) in [
        (hand(0.0, 0.3), "launch.push.hand.impulse_n_s"),
        (hand(f64::INFINITY, 0.3), "launch.push.hand.impulse_n_s"),
        (hand(30.0, 0.0), "launch.push.hand.duration_s"),
        (hand(30.0, 5.1), "launch.push.hand.duration_s"),
        (bungee(-1.0, 0.0, 5.0), "launch.push.bungee.force_n"),
        (bungee(100.0, 101.0, 5.0), "launch.push.bungee.end_force_n"),
        (bungee(100.0, -1.0, 5.0), "launch.push.bungee.end_force_n"),
        (bungee(100.0, 0.0, 0.0), "launch.push.bungee.stroke_m"),
        (format!("{good}climb_deg = 61.0"), "launch.climb_deg"),
        (format!("{good}climb_deg = -1.0"), "launch.climb_deg"),
        (
            format!("{good}climb_deg = 5.0\nmotor_delay_s = 11.0"),
            "launch.motor_delay_s",
        ),
        (
            format!("{good}climb_deg = 5.0\nheading_deg = nan"),
            "launch.heading_deg",
        ),
    ] {
        let found = refused(&launch);
        assert!(
            found.as_ref().is_some_and(|own| own.contains(field)),
            "{field}: {found:?}"
        );
    }
    for launch in [
        hand(30.0, 5.0),
        bungee(100.0, 100.0, 5.0),
        format!("{good}climb_deg = 60.0\nmotor_delay_s = 10.0"),
    ] {
        assert_eq!(refused(&launch), None, "{launch}");
    }
}

#[test]
fn a_wait_has_limits() {
    let of = |wait_s: f64| {
        refused(&format!(
            "push = {{ hand = {{ impulse_n_s = 30.0, duration_s = 0.3 }} }}\n\
             climb_deg = 5.0\nwait_s = {wait_s:?}"
        ))
    };
    for bad in [-0.1, 600.1] {
        assert!(
            of(bad).is_some_and(|own| own.contains("launch.wait_s")),
            "{bad}"
        );
    }
    assert_eq!([of(0.0), of(600.0)], [None, None]);
}

/// The aircraft lies still until then, and flies as it does without the wait.
#[test]
fn a_launcher_can_wait() -> Result<(), Failure> {
    for push in [
        "push = { hand = { impulse_n_s = 40.0, duration_s = 0.3 } }",
        "push = { bungee = { force_n = 130.0, end_force_n = 10.0, stroke_m = 6.0 } }",
    ] {
        let launch = format!("{push}\nclimb_deg = 15.0\nmotor_delay_s = 0.2");
        let mut at_once = session(&launch)?;
        let mut waiting = session(&format!("{launch}\nwait_s = 2.0"))?;
        let start = waiting.state().body;
        for _ in 0..20 {
            waiting.step(100)?;
            assert_eq!(waiting.state().body, start);
            assert_eq!(released_s(&waiting), None);
        }
        let wait = release(&mut waiting)? - release(&mut at_once)?;
        assert!((wait - 2.0).abs() < 1e-9, "{push}: {wait}");
        waiting.step(3000)?;
        at_once.step(3000)?;
        let apart = waiting.state().body.position - at_once.state().body.position;
        // Times are rounded, so that the motor can start a tick later.
        assert!(apart.norm() < 0.01, "{push}: {apart:?}");
    }
    Ok(())
}

/// Its sensors would feel a push that comes too early, although the launcher holds it.
#[test]
fn a_waiting_launcher_does_not_push() -> Result<(), Failure> {
    let bungee = "push = { bungee = { force_n = 130.0, end_force_n = 10.0, stroke_m = 6.0 } }";
    let mut flown = session(&format!("{bungee}\nclimb_deg = 15.0\nwait_s = 2.0"))?;
    let pushes = |found: &RouteSession, time_s: f64| {
        let launcher = found.flight().launcher();
        launcher.is_some_and(|own| own.push(time_s, TICK_S).is_some())
    };
    let times = [0.0, 1.999, 2.0, 2.5];
    assert_eq!(
        times.map(|at| pushes(&flown, at)),
        [false, false, true, true]
    );
    let released = release(&mut flown)?;
    assert!(!pushes(&flown, released + 1.0), "it has let go");
    Ok(())
}

/// A launched aircraft has no height to come home to.
#[test]
fn a_launched_route_does_not_return_to_launch() -> Result<(), Failure> {
    let home = "[[route]]\nreturn_to_launch = { radius_m = 90.0 }\n";
    let launch = "push = { hand = { impulse_n_s = 30.0, duration_s = 0.3 } }\nclimb_deg = 5.0";
    let text = route(launch);
    let steps: Vec<&str> = text.split("[[route]]").collect();
    let [before, first, _] = steps.as_slice() else {
        return Err("two steps".into());
    };
    let loaded: Result<RouteScenario, _> =
        load_route("launch.toml", &format!("{before}[[route]]{first}{home}"));
    let error = loaded.err().map(|own| own.to_string()).unwrap_or_default();
    assert!(error.contains("route[1]"), "{error}");
    assert!(error.contains("launcher's height"), "{error}");
    Ok(())
}
