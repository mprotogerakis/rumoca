//! A coupled derivative block whatever the order its states are declared in.
//!
//! An overhead crane after Lagrange: both equations of motion hold `der(v)`
//! and `der(w)`, one affine block solved together. Its states declared as
//! `x, v, phi, w` put `v` and `w` apart in the state vector, and the block's
//! solve, which writes side-by-side slots, was refused ("affine derivative
//! block outputs are not contiguous Solve state slots"); `x, phi, v, w` ran.
//! The states are laid out again with the block side by side.

use rumoca::Compiler;
use rumoca_sim::{SimOptions, simulate_dae_with_diagnostics};

fn crane(order: &[&str]) -> f64 {
    let declarations = order
        .iter()
        .map(|name| {
            let start = if *name == "phi" { "0.1" } else { "0" };
            format!("  Real {name}(start = {start}, fixed = true);\n")
        })
        .collect::<String>();
    let source = format!(
        "model Crane\n  parameter Real mK = 1000, mL = 2000, l = 5, d = 500, g = 9.81;\n{declarations}equation\n  der(x) = v;\n  der(phi) = w;\n  (mK + mL)*der(v) + mL*l*(cos(phi)*der(w) - sin(phi)*w^2) = -d*v;\n  l*der(w) + cos(phi)*der(v) + g*sin(phi) = 0;\nend Crane;\n"
    );
    let compiled = Compiler::new()
        .model("Crane")
        .compile_str(&source, "crane.mo")
        .unwrap_or_else(|error| panic!("{order:?}: {error:#}"));
    let result = simulate_dae_with_diagnostics(
        &compiled.dae,
        &SimOptions {
            t_end: 1.0,
            dt: Some(0.01),
            ..SimOptions::default()
        },
    )
    .unwrap_or_else(|error| panic!("{order:?}: {error}"));
    let phi = result.names.iter().position(|n| n == "phi").expect("phi");
    *result.data[phi].last().expect("a sample")
}

#[test]
fn a_coupled_derivative_block_runs_in_any_state_order() {
    let reference = crane(&["x", "phi", "v", "w"]);
    assert!((reference + 0.05997).abs() < 1e-4, "phi(1 s) = {reference}");
    for order in [["x", "v", "phi", "w"], ["w", "x", "v", "phi"], ["v", "x", "w", "phi"]] {
        let phi = crane(&order);
        assert!((phi - reference).abs() < 1e-9, "{order:?}: phi(1 s) = {phi}, not {reference}");
    }
}
