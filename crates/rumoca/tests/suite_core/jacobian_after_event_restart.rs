//! The implicit solver's Jacobian after a restart at an event.
//!
//! A tank of 6.9 cm2, its water's volume the state, fills at 8 mm/s up to an
//! overflow's edge at 0.15 m. Once the event has opened it, the overflow
//! carries the feed through a port with a quadratic loss behind an outlet of
//! finite conductance: at zero flow the law's slope is the outlet's (the
//! level's time constant 0.7 ms), a step later the quadratic loss's (0.3 s).
//! The BDF restarted at the event took its Jacobian there and kept it, every
//! Newton correction against that stiff Jacobian was small and accepted after
//! one iteration, and the level overshot the edge by 0.8 mm before it
//! settled (fabelica's LevelFlowRig on its implicit solver: 1.7 mm).

use rumoca::Compiler;
use rumoca_sim::{SimOptions, SimResult, SimSolverMode, simulate_dae_with_diagnostics};

const SOURCE: &str = r#"
model OverflowAfterEvent
  parameter Real A = 6.875e-4 "cross area";
  parameter Real q = 0.0055 "feed";
  parameter Real H = 0.15 "the overflow's edge";
  parameter Real K = 4.2e5 "the port's loss coefficient, Pa per (kg/s)^2";
  parameter Real k = 0.1 "the outlet's conductance, kg/s per Pa";
  Real V(start = 0.10*6.875e-4, fixed = true) "the water's volume";
  Real L = V/A;
  Boolean regular = L >= H;
  Real out;
equation
  if regular then
    9810*(L - H) = K*out*abs(out) + out/k;
  else
    out = 0;
  end if;
  1000*der(V) = q - out;
end OverflowAfterEvent;
"#;

fn simulate() -> SimResult {
    let compiled = Compiler::new()
        .model("OverflowAfterEvent")
        .compile_str(SOURCE, "OverflowAfterEvent.mo")
        .unwrap_or_else(|error| panic!("OverflowAfterEvent compiles: {error:?}"));
    simulate_dae_with_diagnostics(
        &compiled.dae,
        &SimOptions {
            t_end: 8.0,
            dt: Some(0.05),
            solver_mode: SimSolverMode::Bdf,
            ..SimOptions::default()
        },
    )
    .unwrap_or_else(|error| panic!("OverflowAfterEvent simulates: {error}"))
}

fn at(result: &SimResult, name: &str, time: f64) -> f64 {
    let column = result
        .names
        .iter()
        .position(|candidate| candidate == name)
        .unwrap_or_else(|| panic!("{name} is recorded"));
    let row = result
        .times
        .iter()
        .position(|t| (t - time).abs() < 1e-9)
        .unwrap_or_else(|| panic!("a sample at {time}"));
    result.data[column][row]
}

/// The level after the event at 6.25 s, against the same model run at a
/// tolerance of 1e-10: within 0.05 mm. Before the fix it was 0.47 mm above at
/// 6.4 s, 0.78 mm at 6.6 s, and 0.56 mm below at 7.0 s.
#[test]
fn the_implicit_solver_takes_a_fresh_jacobian_after_an_event() {
    let result = simulate();
    for (time, reference) in [
        (6.3, 0.1502723),
        (6.4, 0.1506038),
        (6.5, 0.1508117),
        (6.6, 0.1509518),
        (6.8, 0.1511186),
        (7.0, 0.1512041),
    ] {
        let level = at(&result, "L", time);
        assert!(
            (level - reference).abs() < 5e-5,
            "L({time}) = {level}, at a tolerance of 1e-10 {reference}"
        );
    }
}
