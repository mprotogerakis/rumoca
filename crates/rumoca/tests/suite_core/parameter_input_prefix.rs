//! `parameter input` on a component is a warning: MLS §4.4.2.2 does not allow
//! the combination, but the declaration means nothing else than without the
//! prefix that is too many. Outside a function it is a parameter, in a
//! function a formal input.

use rumoca::{CompilationResult, Compiler};

const SOURCE: &str = r#"
block Twice
  parameter input Integer n;
  output Integer y = 2*n;
end Twice;

function scaled
  parameter input Integer n;
  input Real u;
  output Real y = n*u;
end scaled;

model InBlock
  Twice t(n = 3);
  Real x = t.y*time;
end InBlock;

model InFunction
  Real x = scaled(3, time);
end InFunction;
"#;

fn compile_with_warning(model: &str, taken_as: &str) -> CompilationResult {
    let compiled = Compiler::new()
        .model(model)
        .compile_str(SOURCE, "parameter_input_prefix.mo")
        .unwrap_or_else(|error| panic!("{model} compiles: {error}"));
    assert!(
        compiled
            .warnings
            .iter()
            .any(|warning| warning.code.as_deref() == Some("WR007")
                && warning.message.contains(taken_as)),
        "{model}: the combination is said: {:?}",
        compiled.warnings
    );
    compiled
}

#[test]
fn parameter_input_on_a_component_of_a_block_is_a_parameter() {
    let compiled = compile_with_warning("InBlock", "taken as parameter");
    let dae = serde_json::to_string(&*compiled.dae).expect("the DAE serializes");
    assert!(
        dae.contains(r#""name":"t.n","role":"parameter""#),
        "t.n is a parameter of the model"
    );
}

#[test]
fn parameter_input_in_a_function_is_a_formal_input() {
    compile_with_warning("InFunction", "taken as input");
}
