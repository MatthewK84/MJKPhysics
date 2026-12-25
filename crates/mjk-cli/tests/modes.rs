//! `mjk modes` (#48): the table at one airspeed is the book's, two airspeeds give a root locus,
//! and what cannot be flown exits with its code.

use std::io;
use std::process::{Command, Output};

const X8: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../airframes/skywalker-x8.toml"
);
const QUADROTOR: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../airframes/example-quadrotor.toml"
);
const PAGE: &str = include_str!("../../../docs/src/models/modes.md");

fn mjk(args: &[&str]) -> io::Result<Output> {
    Command::new(env!("CARGO_BIN_EXE_mjk")).args(args).output()
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

#[test]
fn the_books_table() {
    let output = mjk(&["modes", X8, "18"]).expect("runs");
    assert!(output.status.success(), "{output:?}");
    let table = text(&output.stdout);
    assert!(table.starts_with("Level flight at 18 m/s in sea-level air: angle of attack 7."));
    assert!(PAGE.contains(&table), "{table}");
}

#[test]
fn a_root_locus_from_one_airspeed_to_another() {
    let output = mjk(&["modes", X8, "14", "24"]).expect("runs");
    assert!(output.status.success(), "{output:?}");
    let csv = text(&output.stdout);
    let mut lines = csv.lines();
    assert_eq!(
        lines.next(),
        Some("airspeed_m_s,mode,real_1_s,imaginary_1_s")
    );
    let rolls: Vec<Vec<&str>> = lines
        .map(|line| line.split(',').collect())
        .filter(|cells: &Vec<&str>| cells[1] == "roll")
        .collect();
    assert_eq!(rolls.len(), 21);
    let number = |cell: &str| cell.parse::<f64>().expect("a number");
    assert!((number(rolls[0][0]) - 14.0).abs() < 1e-12);
    assert!((number(rolls[1][0]) - 14.5).abs() < 1e-12);
    assert!((number(rolls[20][0]) - 24.0).abs() < 1e-12);
    // The roll dies out faster, the faster the aircraft flies.
    let steady = rolls
        .windows(2)
        .all(|pair| number(pair[1][2]) < number(pair[0][2]));
    assert!(steady, "{rolls:?}");
}

#[test]
fn what_cannot_be_flown() {
    let cases: [(&[&str], i32, &str); 6] = [
        (&["modes", X8, "200"], 4, "fixed-wing trim did not converge"),
        (
            &["modes", X8, "18", "200"],
            4,
            " m/s: fixed-wing trim did not converge",
        ),
        (
            &["modes", QUADROTOR, "18"],
            3,
            "the airframe has no [fixed_wing] table",
        ),
        (&["modes", "missing.toml", "18"], 5, "missing.toml"),
        (
            &["modes", X8, "fast"],
            2,
            "an airspeed is a number in m/s; found `fast`",
        ),
        (
            &["modes", X8],
            2,
            "name one airframe file, then one or two airspeeds",
        ),
    ];
    for (args, code, message) in cases {
        let output = mjk(args).expect("runs");
        assert_eq!(output.status.code(), Some(code), "{args:?}");
        assert!(text(&output.stderr).contains(message), "{output:?}");
        assert!(output.stdout.is_empty());
    }
}
