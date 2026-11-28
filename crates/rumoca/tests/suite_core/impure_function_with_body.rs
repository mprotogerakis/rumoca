//! MLS §12.3 allows an impure function written in Modelica: a function that
//! calls an impure function has to be declared impure itself. Its calls are
//! bound to the contexts the section lists, and each call stays a call of its
//! own.

use rumoca::Compiler;

const SOURCE: &str = r#"
model InParameterBinding
  parameter Integer id = initialize(3);
  Real x(start = 0, fixed = true);
equation
  der(x) = id;
protected
  impure function store
    input Integer seed;
    output Integer y;
    external "C" y = rumoca_test_store(seed) annotation(Library = "rumoca_test");
  end store;
  impure function initialize
    input Integer seed;
    output Integer id;
  algorithm
    id := store(seed);
  end initialize;
end InParameterBinding;

model InWhen
  impure function bump
    input Real u;
    output Real y;
  algorithm
    y := u + 1;
  end bump;
  discrete Real v(start = 0, fixed = true);
  discrete Real w(start = 0, fixed = true);
equation
  when sample(0, 1) then
    v = bump(pre(v));
    w = bump(pre(v));
  end when;
end InWhen;

model InEquation
  impure function bump
    input Real u;
    output Real y;
  algorithm
    y := u + 1;
  end bump;
  Real v = bump(time);
end InEquation;
"#;

fn compile(model: &str) -> Result<rumoca::CompilationResult, String> {
    Compiler::new()
        .model(model)
        .compile_str(SOURCE, "impure_function_with_body.mo")
        .map_err(|error| error.to_string())
}

#[test]
fn an_impure_function_with_an_algorithm_compiles_where_an_impure_call_may_stand() {
    compile("InParameterBinding").expect("in the binding of a parameter");
    let compiled = compile("InWhen").expect("in a when-equation");
    let dae = serde_json::to_string(&*compiled.dae).expect("the DAE serializes");
    assert_eq!(
        dae.matches(r#""call":{"#).count(),
        2,
        "two calls with the same argument stay two calls"
    );
}

#[test]
fn an_impure_function_with_an_algorithm_is_refused_in_an_equation() {
    let error = compile("InEquation")
        .err()
        .expect("no context of MLS §12.3");
    assert!(error.contains("impure function"), "{error}");
}
