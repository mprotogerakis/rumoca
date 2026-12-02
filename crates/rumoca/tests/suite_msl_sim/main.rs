//! Umbrella binary for the suites gated behind `msl-sim-tests`, which simulate
//! the pinned Modelica Standard Library tree. See `suite_core/main.rs` for the
//! grouping rules.

mod fixed_delay_stepped;
mod fourbar_connect_order;
mod if97_boiling_curve_fields;
mod linearization_msl;
mod mixing_loop_event_read;
mod moist_air_examples;
mod move_supplied_derivative;
mod msl_sim_regression;
mod post_commit_projection;
mod selected_medium_through_alias_chain;
mod state_jacobian_oracle;
mod steady_lag_beside_tank;
mod trace_substances_room;
mod trajectory_sensitivity_msl;
mod zero_flow_start;
