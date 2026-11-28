//! `annotation(Evaluate = true)` on a component that is no parameter or
//! constant has no effect (MLS §18.6): the model compiles with a warning, and
//! the parameters inside the component stay tunable.

use rumoca::Compiler;
use rumoca_sim::{SimOptions, lower_dae_for_simulation};

const SOURCE: &str = r#"
block Guard
  parameter Boolean allowReversal = true;
  parameter Real m_small = 0.01;
  Real m(start = 1, fixed = true);
equation
  der(m) = -1;
  assert(m > -m_small or allowReversal, "reverse flow");
end Guard;

model OnComponent
  Guard guard annotation(Evaluate = true);
end OnComponent;
"#;

#[test]
fn evaluate_on_a_component_that_is_no_parameter_is_a_warning_without_effect() {
    let compiled = Compiler::new()
        .model("OnComponent")
        .compile_str(SOURCE, "evaluate_on_non_parameter.mo")
        .unwrap_or_else(|error| panic!("the annotation refuses no model: {error}"));
    assert!(
        compiled
            .warnings
            .iter()
            .any(|warning| warning.code.as_deref() == Some("WR006")
                && warning.message.contains("'guard'")),
        "the annotation without effect is said: {:?}",
        compiled.warnings
    );
    // (were `guard.allowReversal` evaluated, the assert would be the literal
    // `true` and own no relation: evaluate_assert_fold.rs)
    let roots = lower_dae_for_simulation(&compiled.dae, &SimOptions::default())
        .expect("the model lowers")
        .problem
        .events
        .root_conditions
        .output_count();
    assert!(roots > 0, "the parameter inside stays tunable");
}

const ON_A_CLASS: &str = r#"
model Base
  parameter Real k = 2;
  Real x(start = 1, fixed = true);
equation
  der(x) = -k * x;
  annotation(Evaluate = true, Documentation(info = "<html>a library's base class</html>"));
end Base;

model OnAClass
  extends Base(k = 3) annotation(Evaluate = true);
end OnAClass;
"#;

#[test]
fn evaluate_on_a_class_or_an_extends_clause_is_a_warning_without_effect() {
    let compiled = Compiler::new()
        .model("OnAClass")
        .compile_str(ON_A_CLASS, "evaluate_on_a_class.mo")
        .unwrap_or_else(|error| panic!("the annotation refuses no model: {error}"));
    let said = |what: &str| {
        compiled.warnings.iter().any(|warning| {
            warning.code.as_deref() == Some("WR006") && warning.message.contains(what)
        })
    };
    assert!(
        said("class 'Base'"),
        "on the class: {:?}",
        compiled.warnings
    );
    assert!(
        said("extends clause 'Base'"),
        "on the extends clause: {:?}",
        compiled.warnings
    );
}
