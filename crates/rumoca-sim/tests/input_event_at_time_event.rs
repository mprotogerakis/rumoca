//! An input event at the instant of a time event keeps the instant's relations as that event
//! left them: `time > 0.5`, switched by its time event at 0.5, is still true when an input
//! that an event owner reads changes at 0.5 (a co-simulation's side writes its results at a
//! step's start, which falls on a sample's instant).

use rumoca_compile::compile::{Session, SessionConfig};
use rumoca_sim::{SimOptions, SimSolverMode, SimulationSession};

const MODEL: &str = r#"
model InputAtTimeEvent
  input Real u;
  Boolean r = time > 0.5;
  discrete Integer edges(start = 0, fixed = true);
  discrete Integer k(start = 0, fixed = true);
  discrete Real held(start = 0, fixed = true);
  discrete Real switched(start = 0, fixed = true);
equation
  when sample(0, 0.1) then
    k = pre(k) + 1;
  end when;
  when r then
    edges = pre(edges) + 1;
    switched = time;
  end when;
  when u > 0.5 then
    held = time;
  end when;
end InputAtTimeEvent;
"#;

fn session(solver_mode: SimSolverMode) -> SimulationSession {
    let mut compiler = Session::new(SessionConfig::default());
    compiler.add_document("m.mo", MODEL).unwrap();
    let dae = compiler.compile_model("InputAtTimeEvent").unwrap().dae;
    SimulationSession::new(&dae, SimOptions { solver_mode, t_end: 2.0, initial_inputs: vec![("u".into(), 0.0)], ..SimOptions::default() }).unwrap()
}

fn value(s: &SimulationSession, name: &str) -> f64 {
    s.get(name).unwrap().unwrap_or_else(|| panic!("{name}"))
}

#[test]
fn an_input_event_at_a_time_events_instant_keeps_its_relations() {
    for mode in [SimSolverMode::RkLike, SimSolverMode::Bdf] {
        // (a co-simulation's side writes an input an event owner reads at the step's start: 0.5, a sample's instant)
        let mut s = session(mode);
        s.advance_to(0.5).unwrap();
        assert_eq!(value(&s, "r"), 1.0, "{mode:?}: switched by its time event at 0.5");
        s.set_input("u", 1.0).unwrap();
        // (at the instant, as the time event's own `when r` reads it: just past it)
        assert!((value(&s, "held") - 0.5).abs() < 1e-12, "{mode:?}: the input event happened");
        assert!((value(&s, "switched") - 0.5).abs() < 1e-12, "{mode:?}: its time event switched r");
        assert_eq!(value(&s, "r"), 1.0, "{mode:?}: an input event at 0.5 leaves time > 0.5 as the time event did");
        s.advance_to(0.75).unwrap();
        assert_eq!(value(&s, "r"), 1.0, "{mode:?}");
        assert_eq!(value(&s, "edges"), 1.0, "{mode:?}: one rising edge, not a second one at the next sample");
    }
}
