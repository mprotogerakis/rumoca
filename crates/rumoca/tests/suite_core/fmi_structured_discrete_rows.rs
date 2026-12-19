//! The generated scalar C kernel executes a B.1c owner over a whole array as
//! the scalar rows of its adapter. These checks need no C compiler.

#![cfg(feature = "fmi")]

const SOURCE: &str = r#"
model ArrayLatch
  Real x(start = 0, fixed = true);
  Boolean on[3];
  Boolean held[3](each start = false, each fixed = true);
  Boolean seen[3];
equation
  der(x) = 1;
  on = {x > 0.25, x > 0.45, x > 0.65};
  for i in 1:3 loop
    held[i] = on[i] or pre(held[i]);
  end for;
  seen = pre(held);
end ArrayLatch;
"#;

fn compiled() -> rumoca::CompilationResult {
    rumoca::Compiler::new()
        .model("ArrayLatch")
        .compile_str(SOURCE, "ArrayLatch.mo")
        .expect("compile ArrayLatch")
}

/// The simulation keeps each whole-array owner compact; the C export takes
/// every one over as scalar rows, one per element, each with its own target.
#[test]
fn the_c_export_takes_whole_array_discrete_owners_over_as_scalar_rows() {
    let compiled = compiled();
    let simulated = rumoca_sim::lower_solve_package(&compiled.dae).expect("lower for simulation");
    assert!(
        !simulated.problem.discrete.structured_updates.is_empty(),
        "the fixture has structured owners to take over"
    );
    let component =
        rumoca_sim::lower_fmi_c_export_component(&compiled.dae).expect("lower for the C export");
    let discrete = &component.problem().discrete;
    assert!(discrete.structured_updates.is_empty());
    assert!(discrete.structured_rhs.nodes.is_empty());
    let rows = discrete.rhs.len();
    assert_eq!(discrete.update_targets.len(), rows);
    assert_eq!(discrete.row_roles.len(), rows);
    assert_eq!(discrete.pre_modes.len(), rows);
    assert_eq!(discrete.clock_owners.len(), rows);
    let mut targets = discrete.update_targets.clone();
    targets.sort_by_key(|slot| format!("{slot:?}"));
    targets.dedup_by_key(|slot| format!("{slot:?}"));
    assert_eq!(targets.len(), rows, "each row has a target of its own");
    // on, held and seen: three rows each
    assert!(rows >= 9, "{rows} rows");
}

#[test]
fn fmi_targets_render_whole_array_discrete_owners() {
    let compiled = compiled();
    for target in ["fmi2", "fmi3"] {
        let rendered = rumoca::render_target_files(&compiled, "ArrayLatch", target, None);
        assert!(rendered.is_ok(), "{target}: {:?}", rendered.err());
    }
}
