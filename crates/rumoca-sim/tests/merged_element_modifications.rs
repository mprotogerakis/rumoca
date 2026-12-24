//! Two modifier arguments for one element merge where they designate different attributes (MLS 3.7
//! §7.2.4: only two for the same primitive attribute are an error): `ok(each start = true)` beside
//! `ok = {…}`, in either order, is `ok(each start = true) = {…}`, and `x(start = 2)` beside
//! `x(fixed = true)` is `x(start = 2, fixed = true)`. They were refused as a duplicate modification
//! of the element; two values for it, or one attribute twice, still are.

use rumoca_compile::compile::{Session, SessionConfig};
use rumoca_sim::{SimOptions, SimSolverMode, SimulationSession};

const BLOCKS: &str = r#"
  block B
    input Boolean ok[3];
    output Integer n = sum(if ok[i] then 1 else 0 for i in 1:3);
  end B;
  block D
    Real x;
  equation
    der(x) = -x;
  end D;
"#;

fn session(name: &str, decls: &str, solver_mode: SimSolverMode) -> SimulationSession {
    let text = format!("model {name}\n{BLOCKS}{decls}end {name};\n");
    let mut compiler = Session::new(SessionConfig::default());
    compiler.add_document("m.mo", &text).unwrap();
    let dae = compiler.compile_model(name).unwrap().dae;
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
fn modifications_of_one_element_merge_by_attribute() {
    for solver_mode in [SimSolverMode::RkLike, SimSolverMode::Bdf] {
        let mut s = session(
            "Merged",
            "  B first(ok(each start = true), ok = {time > 1, true, false});\n  B second(ok = {time > 1, true, false}, ok(each start = true));\n  D d(x(start = 2), x(fixed = true));\n",
            solver_mode,
        );
        assert!(
            (value(&s, "d.x") - 2.0).abs() < 1e-9,
            "{solver_mode:?}: both attributes"
        );
        s.advance_to(0.5).unwrap();
        assert_eq!(
            (value(&s, "first.n"), value(&s, "second.n")),
            (1.0, 1.0),
            "{solver_mode:?}"
        );
        s.advance_to(1.5).unwrap();
        assert_eq!(
            (value(&s, "first.n"), value(&s, "second.n")),
            (2.0, 2.0),
            "{solver_mode:?}"
        );
        assert!(
            (value(&s, "d.x") - 2.0 * (-1.5f64).exp()).abs() < 1e-3,
            "{solver_mode:?}"
        );
    }
}

#[test]
fn two_values_or_one_attribute_twice_stay_refused() {
    for decls in [
        "  D d(x = 1, x = 2);\n",
        "  D d(x(start = 1), x(start = 2));\n",
    ] {
        let text = format!("model Refused\n{BLOCKS}{decls}end Refused;\n");
        let mut compiler = Session::new(SessionConfig::default());
        assert!(
            compiler.add_document("m.mo", &text).is_err(),
            "refused: {decls}"
        );
    }
}
