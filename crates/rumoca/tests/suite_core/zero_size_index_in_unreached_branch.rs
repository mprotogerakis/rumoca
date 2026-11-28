//! A literal subscript in a branch of an if-statement that the parameters rule
//! out is never evaluated: its bounds (MLS §10.5.1) are no translation error
//! there (`if n > 0 then y := u[1]` in a block whose `n` is 0). In the branch
//! the parameters select it stays one.

use rumoca::Compiler;

const SOURCE: &str = r#"
block FirstOrZero
  parameter Integer n;
  input Real u[n];
  output Real y;
algorithm
  y := 0;
  if n > 0 then
    y := u[1];
  end if;
end FirstOrZero;

block Second
  parameter Integer n;
  input Real u[n];
  output Real y;
algorithm
  y := 0;
  if n > 0 then
    y := u[2];
  end if;
end Second;

model Empty
  FirstOrZero f(n = 0, u = fill(time, 0));
end Empty;

model One
  Second f(n = 1, u = fill(time, 1));
end One;
"#;

fn compile(model: &str) -> Result<(), String> {
    Compiler::new()
        .model(model)
        .compile_str(SOURCE, "zero_size_index_in_unreached_branch.mo")
        .map(|_| ())
        .map_err(|error| error.to_string())
}

#[test]
fn an_index_in_a_branch_the_parameters_rule_out_is_not_checked() {
    compile("Empty").expect("the branch is not reached for n = 0");
}

#[test]
fn an_index_in_the_branch_the_parameters_select_is_checked() {
    let error = compile("One").expect_err("u[2] of a vector of one element");
    assert!(
        error.contains("subscript 2 for `u` is out of bounds for dimension of size 1"),
        "{error}"
    );
}
