//! A session restarted with new inputs runs as a new session made with them, its initial event
//! iteration included: a sampled block that reads an input at the start sees the new value in
//! its first sample. A plain `reset` followed by `set_inputs` initializes with the inputs the
//! session was made with, and its first sample keeps the old value (the new one arrives as an
//! input event after it). A training that reruns one compiled model with each candidate's
//! parameters as inputs needs the first.

use rumoca::Compiler;
use rumoca_sim::{SimOptions, SimSolverMode, SimulationSession};

const SOURCE: &str = r#"
model FirstSample
  input Real u;
  discrete Real held(start=0, fixed=true);
  Real x(start=0, fixed=true);
equation
  when sample(0, 0.1) then
    held = u;
  end when;
  der(x) = held;
end FirstSample;
"#;

fn session(mode: SimSolverMode, u: f64) -> SimulationSession {
    let dae = Compiler::new()
        .model("FirstSample")
        .compile_str(SOURCE, "reset_with_inputs.mo")
        .unwrap()
        .dae;
    SimulationSession::new(
        &dae,
        SimOptions {
            solver_mode: mode,
            t_end: 1.0,
            initial_inputs: vec![("u".to_string(), u)],
            ..SimOptions::default()
        },
    )
    .unwrap()
}

fn at(session: &mut SimulationSession, t: f64) -> (f64, f64) {
    session.advance_to(t).unwrap();
    (session.get("held").unwrap().unwrap(), session.get("x").unwrap().unwrap())
}

#[test]
fn a_session_reset_with_inputs_runs_as_a_new_one() {
    for mode in [SimSolverMode::RkLike, SimSolverMode::Bdf] {
        let fresh = at(&mut session(mode, 2.0), 0.05);
        assert_eq!(fresh.0, 2.0, "{mode:?}: a new session's first sample");
        let mut s = session(mode, 1.0);
        at(&mut s, 0.35);
        s.reset_with_inputs(0.0, &[("u", 2.0)]).unwrap();
        let again = at(&mut s, 0.05);
        assert_eq!(again.0, fresh.0, "{mode:?}: the first sample after reset_with_inputs");
        assert!((again.1 - fresh.1).abs() < 1e-9, "{mode:?}: x {} after it, {} new", again.1, fresh.1);
        assert_eq!(s.get("u").unwrap().unwrap(), 2.0, "{mode:?}: the input as set");
        // (a plain reset, then the input: the first sample still had the one it was made with)
        s.reset(0.0).unwrap();
        s.set_inputs(&[("u", 2.0)]).unwrap();
        assert_eq!(at(&mut s, 0.05).0, 1.0, "{mode:?}: reset, then set_inputs");
        // (an unknown input refuses, the session as it was)
        assert!(s.reset_with_inputs(0.0, &[("nope", 1.0)]).is_err());
        assert!(at(&mut s, 0.15).0 == 2.0, "{mode:?}: after the refused restart it runs on");
    }
}
