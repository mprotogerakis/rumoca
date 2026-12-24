//! A relation inside a comprehension nested in another reads the outer binder: its structured
//! root family is monitored at every point of the enclosing domain with each of its own, so the
//! model lowers (it stopped with "domain binder escaped its structured owner") and its value
//! changes where the relation's does. `k` counts the pairs with `x[i] <= x[j]`; `x[1] = time`
//! passes `x[2] = 1.5` at 1.5 s, where it is 7, and 6 before and after.

use rumoca_compile::compile::{Session, SessionConfig};
use rumoca_sim::{SimOptions, SimSolverMode, SimulationSession};

const MODEL: &str = r#"
model NestedRelations
  Real x[3] = {time, 1.5, 2.5};
  Real k = sum(sum(if x[i] <= x[j] then 1 else 0 for j in 1:3) for i in 1:3);
  Boolean fewest = min({min({if not (x[i] < 2 and not x[j] < 2) or x[i] <= x[j] then 1 else 0 for j in 1:3}) for i in 1:3}) > 0;
end NestedRelations;
"#;

fn value(s: &SimulationSession, name: &str) -> f64 {
    s.get(name).unwrap().unwrap_or_else(|| panic!("{name}"))
}

#[test]
fn a_relation_in_a_nested_comprehension_reads_its_outer_binder() {
    for solver_mode in [SimSolverMode::RkLike, SimSolverMode::Bdf] {
        let mut compiler = Session::new(SessionConfig::default());
        compiler.add_document("n.mo", MODEL).unwrap();
        let dae = compiler.compile_model("NestedRelations").unwrap().dae;
        let mut s = SimulationSession::new(
            &dae,
            SimOptions {
                solver_mode,
                t_end: 3.0,
                ..SimOptions::default()
            },
        )
        .unwrap();
        for (t, k) in [(0.5, 6.0), (1.5, 7.0), (2.0, 6.0)] {
            s.advance_to(t).unwrap();
            assert_eq!(value(&s, "k"), k, "{solver_mode:?} at {t} s");
        }
        assert_eq!(value(&s, "fewest"), 1.0, "{solver_mode:?}");
    }
}
