//! probe
use mjk_control::fixed_wing::*;
use mjk_dynamics::{Rkmk4, World};
use mjk_math::Vec3;
use mjk_sim::analysis::*;
use mjk_sim::config::{load_airframe, sea_level};
use mjk_sim::flight::fixed_wing::*;
fn w(n: f64, e: f64, h: f64, v: Option<f64>) -> RouteStep {
    RouteStep::Waypoint {
        position_m: Vec3::new(n, e, -h),
        airspeed_m_s: v,
    }
}
#[test]
fn probe() {
    let verbose = std::env::var("V").is_ok();
    for (text, v) in [
        (include_str!("../../../airframes/skywalker-x8.toml"), 18.0),
        (include_str!("../../../airframes/aerosonde.toml"), 25.0),
    ] {
        let airframe = load_airframe("t", text).unwrap().airframe;
        let plant =
            FixedWingPlant::from_airframe(&airframe, PropulsorChoice::default(), sea_level(), 1000)
                .unwrap();
        let g = 9.80665;
        let energy = design_energy(&plant, v).unwrap();
        println!("{energy:?}");
        let home = RouteStep::Loiter {
            center_m: Vec3::new(0.0, 0.0, -100.0),
            radius_m: 4.0 * v,
            turns: None,
            clockwise: true,
            airspeed_m_s: Some(v),
        };
        let away = |n: f64| RouteStep::Loiter {
            center_m: Vec3::new(n, 4.0 * v, -100.0),
            radius_m: 4.0 * v,
            turns: None,
            clockwise: true,
            airspeed_m_s: Some(v),
        };
        for (name, steps) in [
            (
                "rectangle",
                vec![
                    w(400.0, 0.0, 100.0, None),
                    w(400.0, 300.0, 100.0, None),
                    w(-300.0, 300.0, 100.0, None),
                    w(-300.0, 0.0, 100.0, None),
                    home,
                ],
            ),
            (
                "speed",
                vec![
                    w(400.0, 0.0, 100.0, None),
                    w(900.0, 0.0, 100.0, Some(v * 1.15)),
                    w(1800.0, 0.0, 100.0, Some(v * 0.9)),
                    away(2200.0),
                ],
            ),
            (
                "steep",
                vec![
                    w(500.0, 0.0, 200.0, None),
                    w(1000.0, 0.0, 200.0, None),
                    w(1500.0, 0.0, 60.0, None),
                    away(1900.0),
                ],
            ),
            (
                "climb",
                vec![
                    w(500.0, 0.0, 130.0, None),
                    w(1000.0, 0.0, 130.0, None),
                    w(1500.0, 0.0, 90.0, None),
                    away(1900.0),
                ],
            ),
        ] {
            let route =
                Route::plan(Vec3::new(0.0, 0.0, -100.0), &steps, v, &turn_limits(g)).unwrap();
            let start = trim(
                &plant,
                TrimTarget {
                    airspeed_m_s: v,
                    climb_rad: 0.0,
                    turn_radius_m: None,
                },
            )
            .unwrap();
            let mut y = start.state;
            let mut body = y.body.to_state().unwrap();
            body.position_m = Vec3::new(0.0, 0.0, -100.0);
            y.body = body.into();
            let auto = Autopilot::new(route, guidance(g), energy);
            let model = WingFlight::new(
                plant.clone(),
                design(&plant, v).unwrap(),
                WingMode::Route(Box::new(auto)),
                1000,
            )
            .unwrap();
            let mut world = World::new(model, Rkmk4, y, 1000).unwrap();
            let (mut r, mut h, mut s, mut last, mut late) = (0.0f64, 0.0f64, 0.0f64, 99, 0.0f64);
            for k in 0..1200 {
                for _ in 0..100 {
                    world.step();
                }
                let m = motion(world.current());
                let st = wing_state(world.model().plant(), world.current()).unwrap();
                let WingMode::Route(a) = world.model().mode() else {
                    return;
                };
                let e = a.errors(&m);
                let leg = a.follower().index();
                if leg != last {
                    println!(
                        "  {name} t {:.1} leg {last} worst right {r:.2} above {h:.2} speed {s:.2}",
                        world.clock().time_s()
                    );
                    r = 0.0;
                    h = 0.0;
                    s = 0.0;
                    last = leg;
                }
                r = r.max(e.right_m.abs());
                h = h.max(e.above_m.abs());
                s = s.max((st.airspeed_m_s - a.follower().leg().unwrap().airspeed_m_s()).abs());
                if k > 1100 {
                    late = late.max(e.right_m.abs());
                }
                if verbose && k % 5 == 0 {
                    let c = world.model().controls();
                    println!(
                        "{:.1} leg {leg} right {:.2} above {:.2} v {:.2} roll {:.2} pitch {:.3} thr {:.2} b {:.3}",
                        world.clock().time_s(),
                        e.right_m,
                        e.above_m,
                        st.airspeed_m_s,
                        st.roll_rad,
                        st.pitch_rad,
                        c.throttle,
                        st.beta_rad
                    );
                }
            }
            println!(
                "  {name} end leg {last} worst right {r:.2} above {h:.2} speed {s:.2} late {late:.3}"
            );
        }
    }
}
