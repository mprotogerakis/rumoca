//! An `outer` component declared with a partial class.
//!
//! MLS §5.4: an outer declaration creates no object; it refers to the inner
//! one of an enclosing scope, whose class is to be concrete. A library
//! declares the outer with the partial base all its inner classes extend
//! (`outer PartialFluid oil` in every component, `inner Oil oil` in the
//! circuit), and that was refused twice: in Resolve as a partial class's
//! instantiation (ER005), in Instantiate as one (EI012).

use rumoca::Compiler;
use rumoca_sim::{SimOptions, simulate_dae_with_diagnostics};

fn last(source: &str, model: &str, name: &str) -> f64 {
    let compiled = Compiler::new()
        .model(model)
        .compile_str(source, "outer_of_a_partial_class.mo")
        .unwrap_or_else(|error| panic!("{model}: {error:#}"));
    let result = simulate_dae_with_diagnostics(
        &compiled.dae,
        &SimOptions {
            t_end: 1.0,
            dt: Some(0.5),
            ..Default::default()
        },
    )
    .unwrap_or_else(|error| panic!("{model}: {error}"));
    let column = result
        .names
        .iter()
        .position(|n| n == name)
        .unwrap_or_else(|| panic!("no {name} in {:?}", result.names));
    *result.data[column].last().expect("a value at the end")
}

/// The component reads the inner's value: `c.m = 870*time`, 870 at the end.
#[test]
fn an_outer_of_a_partial_class_refers_to_the_concrete_inner() {
    let source = "
model OuterOfPartialClass
  partial model PartialFluid
    parameter Real rho = 1;
  end PartialFluid;
  model Oil
    extends PartialFluid(rho = 870);
  end Oil;
  model Component
    outer PartialFluid oil;
    Real m = oil.rho*time;
  end Component;
  inner Oil oil;
  Component c;
end OuterOfPartialClass;";
    assert_eq!(last(source, "OuterOfPartialClass", "c.m"), 870.0);
}

/// As the library writes it: the outer in a partial base of the component, the
/// inner `replaceable` in a partial base of the circuit.
#[test]
fn an_outer_of_a_partial_class_through_base_classes() {
    let source = "
model OuterOfPartialClass2
  partial model PartialFluid
    parameter Real rho = 1;
  end PartialFluid;
  model Oil
    extends PartialFluid(rho = 870);
  end Oil;
  partial model PartialComponent
    outer PartialFluid oil;
  end PartialComponent;
  model Component
    extends PartialComponent;
    Real m = oil.rho*time;
  end Component;
  partial model PartialCircuit
    inner replaceable Oil oil;
  end PartialCircuit;
  extends PartialCircuit;
  Component c;
end OuterOfPartialClass2;";
    assert_eq!(last(source, "OuterOfPartialClass2", "c.m"), 870.0);
}

/// An outer of a partial class with no inner anywhere is still refused: an
/// automatic inner cannot be made of a partial class.
#[test]
fn an_outer_of_a_partial_class_without_an_inner_is_refused() {
    let source = "
model NoInner
  partial model PartialFluid
    parameter Real rho = 1;
  end PartialFluid;
  model Component
    outer PartialFluid oil;
    Real m = oil.rho*time;
  end Component;
  Component c;
end NoInner;";
    let error = Compiler::new()
        .model("NoInner")
        .compile_str(source, "outer_of_a_partial_class.mo")
        .err()
        .expect("no inner of a partial class: refused");
    assert!(
        format!("{error:#}").contains("partial"),
        "the refusal names the partial class: {error:#}"
    );
}

/// `redeclare function extends viscosity` in a library's concrete fluid, called
/// through the outer component: the constants of `oil.viscosity` were collected
/// by following its extends, and the short form's base, looked up from the
/// replacing function's own scope, is that function itself. The collection
/// recursed without end: a stack overflow stopped every circuit of the library.
#[test]
fn a_function_extends_of_its_own_name_through_an_outer_is_followed_once() {
    let source = "
package Lib
  package Fluids
    package BaseClasses
      partial model PartialFluid
        constant Real T0 = 273.15;
        replaceable function viscosity
          input Real p;
          output Real eta;
        end viscosity;
      end PartialFluid;
    end BaseClasses;
    model Oil
      extends Lib.Fluids.BaseClasses.PartialFluid;
      constant Real p0 = 101325;
      redeclare final function extends viscosity
      algorithm
        eta := 0.036 + 1e-9*(p - p0);
      end viscosity;
    end Oil;
  end Fluids;
  model Restriction
    outer Lib.Fluids.BaseClasses.PartialFluid oil;
    parameter Real p = 101325;
    Real e = oil.viscosity(p)*time;
  end Restriction;
  partial model Circuit
    inner replaceable Lib.Fluids.Oil oil;
  end Circuit;
  model Example
    extends Lib.Circuit;
    Lib.Restriction r;
  end Example;
end Lib;";
    assert!((last(source, "Lib.Example", "r.e") - 0.036).abs() < 1e-12);
}
