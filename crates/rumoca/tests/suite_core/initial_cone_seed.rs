//! The initialization projection evaluates a block's rows on the settled view
//! of the algebraic blocks those rows read (their read cone), and certifies
//! its result against the complete view. The complete refresh starts its
//! blocks from the plan's causal seed rows; the cone has to start them there
//! too, or an algebraic loop with more than one solution can settle on
//! another one in the cone than in the complete view. Which one it found
//! turned on the order of the equations.

use rumoca::Compiler;
use rumoca_sim::{SimOptions, SimResult, simulate_dae};

/// `PV` and `q` form a loop with two solutions: 33 below the switch at 35,
/// 43 above it. `der(x) = 0` initializes `x` at `PV`. `FIRST` and `SECOND`
/// differ only in the order of the loop's two equations.
fn source(model: &str, loop_equations: &str) -> String {
    format!(
        "model {model}
  parameter Real T0 = 33;
  Real x(start = 1);
  Real PV(start = 40);
  Real q(start = 0);
initial equation
  der(x) = 0;
equation
  der(x) = PV - x;
{loop_equations}
end {model};
"
    )
}

const SWITCH: &str = "  q = noEvent(if PV > 35 then 10 else 0);\n";
const SUM: &str = "  PV = T0 + q;\n";

fn simulate(model: &str, loop_equations: &str) -> SimResult {
    let compiled = Compiler::new()
        .model(model)
        .compile_str(&source(model, loop_equations), &format!("{model}.mo"))
        .unwrap_or_else(|error| panic!("{model} compiles: {error:?}"));
    simulate_dae(
        &compiled.dae,
        &SimOptions {
            t_end: 1.0,
            ..SimOptions::default()
        },
    )
    .unwrap_or_else(|error| panic!("{model} initializes: {error}"))
}

fn first(result: &SimResult, name: &str) -> f64 {
    let column = result
        .names
        .iter()
        .position(|candidate| candidate == name)
        .unwrap_or_else(|| panic!("{name} is recorded"));
    result.data[column][0]
}

/// Both orders initialize, on the same solution: the one the complete view
/// settles from the seed (`PV = 43`), with `x` at it. The sum written first
/// was refused before: the cone settled `PV` at 33, the complete view at 43
/// ("initial variable projection did not satisfy the complete residual
/// system", residual 10).
#[test]
fn a_loop_with_two_solutions_initializes_alike_in_either_equation_order() {
    for (model, equations) in [
        ("SwitchFirst", format!("{SWITCH}{SUM}")),
        ("SumFirst", format!("{SUM}{SWITCH}")),
    ] {
        let result = simulate(model, &equations);
        let (x, pv) = (first(&result, "x"), first(&result, "PV"));
        assert_eq!(pv, 43.0, "{model}: PV(0)");
        assert!((x - pv).abs() < 1e-9, "{model}: x(0) = {x}, PV(0) = {pv}");
    }
}
