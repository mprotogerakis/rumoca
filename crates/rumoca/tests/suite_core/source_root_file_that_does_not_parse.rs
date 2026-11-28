//! A file of a source root that does not parse is the error of a model that
//! reaches it, not of every model that uses the root.

use rumoca::Compiler;
use std::fs;

fn compile(root: &str, model: &str, source: &str) -> Result<(), String> {
    Compiler::new()
        .model(model)
        .source_root(root)
        .compile_str(source, &format!("{model}.mo"))
        .map(|_| ())
        .map_err(|error| format!("{error:?}"))
}

#[test]
fn a_file_that_does_not_parse_refuses_only_what_reaches_it() {
    let temp = tempfile::tempdir().expect("tempdir");
    let (a, b) = (temp.path().join("A"), temp.path().join("B"));
    fs::create_dir_all(&a).expect("mkdir A");
    fs::create_dir_all(&b).expect("mkdir B");
    fs::write(
        a.join("package.mo"),
        "package A\n  model Ramp\n    Real x = 2*time;\n  end Ramp;\nend A;\n",
    )
    .expect("write A");
    fs::write(b.join("package.mo"), "package B\nend B;\n").expect("write B");
    fs::write(
        b.join("Good.mo"),
        "within B;\nmodel Good\n  Real x = time;\nend Good;\n",
    )
    .expect("write Good");
    fs::write(
        b.join("Bad.mo"),
        "within B;\nmodel Bad\n  Real x = time\n  Real y = 2;\nend Bad;\n",
    )
    .expect("write Bad");
    let root = temp.path().to_string_lossy().into_owned();

    // (twice: from the sources, then from the root's cached parse)
    for _ in 0..2 {
        compile(&root, "UsesA", "model UsesA\n  A.Ramp ramp;\nend UsesA;\n")
            .expect("a model of the sibling package compiles");
        compile(
            &root,
            "UsesGood",
            "model UsesGood\n  B.Good good;\nend UsesGood;\n",
        )
        .expect("a model beside the file that does not parse compiles");
        let error = compile(
            &root,
            "UsesBad",
            "model UsesBad\n  B.Bad bad;\nend UsesBad;\n",
        )
        .expect_err("the model that needs the file is refused");
        assert!(
            error.contains("Bad.mo") && !error.contains("unresolved"),
            "the refusal is the file's syntax error: {error}"
        );
    }
}
