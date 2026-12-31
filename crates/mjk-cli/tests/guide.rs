//! The files of the book's guide to adding an airframe (#80) do what the guide says: the airframe
//! loads without a warning, and flies its scenario with every assertion held.

use std::io;
use std::process::{Command, Output};

const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/src/examples");

fn mjk(command: &str, file: &str) -> io::Result<Output> {
    let path = format!("{EXAMPLES}/{file}");
    let words = [command, path.as_str()];
    Command::new(env!("CARGO_BIN_EXE_mjk")).args(words).output()
}

#[test]
fn the_guides_airframe_loads_without_a_warning() {
    let output = mjk("airframe", "first-quadrotor.toml").expect("the mjk binary runs");
    assert!(output.status.success(), "{output:?}");
    assert_eq!(String::from_utf8_lossy(&output.stderr), "");
    assert!(String::from_utf8_lossy(&output.stdout).starts_with("# First quadrotor\n"));
}

#[test]
fn the_guides_airframe_flies_its_scenario() {
    let output = mjk("run", "first-flight.toml").expect("the mjk binary runs");
    assert!(output.status.success(), "{output:?}");
    let printed = String::from_utf8_lossy(&output.stdout);
    assert!(printed.ends_with("2 of 2 assertions passed\n"), "{printed}");
}
