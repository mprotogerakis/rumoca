//! `Modelica.Fluid.Examples.HeatingSystem` starts its closed loop at equal
//! start pressures, so no water flows at the start point, and the pump, a
//! volume-free lumped volume, has the energy balance `0 = m_flow*(h_in - h)
//! + W`: at zero flow it leaves the pump's enthalpy free. The initial
//! Newton's Jacobian carries its direction through that algebraic block,
//! whose linearization is then exactly singular wherever the flow is exactly
//! zero. Whether it was exactly zero, or a rounding above, turned on the
//! order of the components (upstream #825 ordered them as MLS 7.1 says), and
//! an exact zero refused the initialization with EX004 at homotopy lambda = 0.
//! The free direction moves no initial row there, and its minimum-norm
//! tangent lets the Newton step create the flow.

use rumoca_sim::{SimOptions, SimSolverMode, simulate_dae_with_diagnostics};

use super::msl_sim_regression::require_msl_compiler;

#[test]
fn a_loop_started_without_flow_initializes_on_the_implicit_solver() {
    let source = "model Heating
  extends Modelica.Fluid.Examples.HeatingSystem;
end Heating;";
    let compiled = require_msl_compiler()
        .model("Heating")
        .compile_str(source, "Heating.mo")
        .unwrap_or_else(|error| panic!("Heating compiles: {error}"));
    let result = simulate_dae_with_diagnostics(
        &compiled.dae,
        &SimOptions {
            t_end: 100.0,
            solver_mode: SimSolverMode::Bdf,
            ..SimOptions::default()
        },
    )
    .unwrap_or_else(|error| panic!("Heating simulates: {error}"));
    let last = |name: &str| {
        let index = result.names.iter().position(|n| n == name).expect(name);
        *result.data[index].last().expect("a sample")
    };
    // The loop's steady flow and forward temperature before the valve opens
    // (as both component orders gave them before #825).
    let (m_flow, t_forward) = (last("sensor_m_flow.m_flow"), last("T_forward"));
    assert!(
        (m_flow - 1.3613e-3).abs() < 1e-6,
        "sensor_m_flow.m_flow(100) = {m_flow}"
    );
    assert!(
        (t_forward - 344.797).abs() < 1e-2,
        "T_forward(100) = {t_forward}"
    );
}
