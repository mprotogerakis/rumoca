//! A discrete array equation whose elements are no one affine program (`y = {true, false,
//! true}`: constants not a stride apart) lowers as one scalar row an element, as the same
//! array's binding does; it stopped with "structured B.1c body does not have one proven affine
//! scalar program". A for-equation whose body reads its binder so lowers too, each row at its
//! point, and an element that is a relation switches at its event.

use rumoca_compile::compile::{Session, SessionConfig};
use rumoca_sim::{SimOptions, SimSolverMode, SimulationSession};

const MODEL: &str = r#"
model NonAffineArrays
  Boolean b[3];
  Integer n[3];
  Integer f[3];
equation
  b = {true, time > 1, false};
  n = {4, 1, 7};
  for i in 1:3 loop
    f[i] = if i == 2 then 5 else i;
  end for;
end NonAffineArrays;
"#;

fn values(s: &SimulationSession, name: &str) -> [f64; 3] {
    [1, 2, 3].map(|k| {
        s.get(&format!("{name}[{k}]"))
            .unwrap()
            .unwrap_or_else(|| panic!("{name}[{k}]"))
    })
}

#[test]
fn a_non_affine_array_equation_lowers_a_row_an_element() {
    for solver_mode in [SimSolverMode::RkLike, SimSolverMode::Bdf] {
        let mut compiler = Session::new(SessionConfig::default());
        compiler.add_document("a.mo", MODEL).unwrap();
        let dae = compiler.compile_model("NonAffineArrays").unwrap().dae;
        let mut s = SimulationSession::new(
            &dae,
            SimOptions {
                solver_mode,
                t_end: 2.0,
                ..SimOptions::default()
            },
        )
        .unwrap();
        s.advance_to(0.5).unwrap();
        assert_eq!(values(&s, "b"), [1.0, 0.0, 0.0], "{solver_mode:?}");
        assert_eq!(values(&s, "n"), [4.0, 1.0, 7.0], "{solver_mode:?}");
        assert_eq!(values(&s, "f"), [1.0, 5.0, 3.0], "{solver_mode:?}");
        s.advance_to(1.5).unwrap();
        assert_eq!(
            values(&s, "b"),
            [1.0, 1.0, 0.0],
            "{solver_mode:?}: b[2] switched at 1 s"
        );
    }
}
