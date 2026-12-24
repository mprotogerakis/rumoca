//! A when-clause fires on the values an event iteration settles on, not on an iterate of it: `run`
//! is never true (`r` is 2 and `d` at most 2), so `when run` must never fire, neither at the start
//! nor at the time event where `d` changes; its condition read with `r` at its start value 0
//! (`run = 0 < 1`) is no edge of the model's. The same for a for-equation's rows and inputs: a
//! duty and standby selection, `run[i] = ok[i] and rank[i] < demand`, runs unit 1 at no settled
//! point (its hours are the most), so `when run[1]` must never fire; and a relation behind an `or`
//! whose other side settles false at an event (`… or hours[3] <= hours[1]` once unit 3 runs) is
//! read at its value there, not where it was left while it could not be reached, so
//! `when not fewest` must never fire.

use rumoca_compile::compile::{Session, SessionConfig};
use rumoca_sim::{SimOptions, SimSolverMode, SimulationSession};

const MODEL: &str = r#"
model WhenOnSettledValues
  Integer d = if time < 1 then 1 else 2;
  Integer r;
  Boolean run;
  discrete Real at(start = -1, fixed = true);
  discrete Integer fired(start = 0, fixed = true);
equation
  r = if d > 100 then 0 else 2;
  run = r < d;
  when run then
    at = time;
    fired = pre(fired) + 1;
  end when;
end WhenOnSettledValues;
"#;

fn session(solver_mode: SimSolverMode) -> SimulationSession {
    let mut compiler = Session::new(SessionConfig::default());
    compiler.add_document("m.mo", MODEL).unwrap();
    let dae = compiler.compile_model("WhenOnSettledValues").unwrap().dae;
    SimulationSession::new(
        &dae,
        SimOptions {
            solver_mode,
            t_end: 2.0,
            ..SimOptions::default()
        },
    )
    .unwrap()
}

fn value(s: &SimulationSession, name: &str) -> f64 {
    s.get(name).unwrap().unwrap_or_else(|| panic!("{name}"))
}

#[test]
fn a_when_clause_fires_on_settled_values_only() {
    for mode in [SimSolverMode::RkLike, SimSolverMode::Bdf] {
        let mut s = session(mode);
        assert_eq!(
            (value(&s, "r"), value(&s, "run")),
            (2.0, 0.0),
            "{mode:?}: initialized"
        );
        s.advance_to(0.5).unwrap();
        assert_eq!(
            (value(&s, "fired"), value(&s, "at")),
            (0.0, -1.0),
            "{mode:?}: no edge at the start"
        );
        s.advance_to(1.5).unwrap();
        assert_eq!(value(&s, "d"), 2.0, "{mode:?}");
        assert_eq!(
            (value(&s, "fired"), value(&s, "at")),
            (0.0, -1.0),
            "{mode:?}: no edge at d's change"
        );
    }
}

const DUTY: &str = r#"
model DutyStandby
  Integer demand = if time < 120 then 1 elseif time < 300 then 2 else 1;
  Integer hours[3] = {1200, 800, 950};
  input Boolean ok[3];
  Integer rank[3];
  Boolean run[3];
  discrete Real first(start = -1, fixed = true);
  discrete Real third(start = -1, fixed = true);
  Boolean fewest = not (run[3] and ok[1] and not run[1]) or hours[3] <= hours[1];
  discrete Real broken(start = -1, fixed = true);
equation
  for i in 1:3 loop
    rank[i] = sum(if ok[j] and (hours[j] < hours[i] or hours[j] == hours[i] and j < i) then 1 else 0 for j in 1:3);
    run[i] = ok[i] and rank[i] < demand;
  end for;
  when run[1] then
    first = time;
  end when;
  when run[3] then
    third = time;
  end when;
  when not fewest then
    broken = time;
  end when;
end DutyStandby;
"#;

#[test]
fn a_when_reads_a_for_equations_rows_settled() {
    for solver_mode in [SimSolverMode::RkLike, SimSolverMode::Bdf] {
        let mut compiler = Session::new(SessionConfig::default());
        compiler.add_document("d.mo", DUTY).unwrap();
        let dae = compiler.compile_model("DutyStandby").unwrap().dae;
        let inputs = (1..=3).map(|i| (format!("ok[{i}]"), 1.0)).collect();
        let mut s = SimulationSession::new(
            &dae,
            SimOptions {
                solver_mode,
                t_end: 400.0,
                initial_inputs: inputs,
                ..SimOptions::default()
            },
        )
        .unwrap();
        s.advance_to(200.0).unwrap();
        assert_eq!(
            value(&s, "first"),
            -1.0,
            "{solver_mode:?}: unit 1 never runs"
        );
        assert!(
            (value(&s, "third") - 120.0).abs() < 1e-9,
            "{solver_mode:?}: unit 3 starts with the second demand"
        );
        assert_eq!(
            value(&s, "broken"),
            -1.0,
            "{solver_mode:?}: the running units have the fewest hours throughout"
        );
    }
}
