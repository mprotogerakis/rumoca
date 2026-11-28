//! A directory inside a package that has no `package.mo` is no part of the
//! package (MLS §13.4.1): the source root loads without it.

use rumoca::Compiler;
use std::fs;

#[test]
fn a_directory_without_package_mo_is_not_part_of_its_package() {
    let temp = tempfile::tempdir().expect("tempdir");
    let demo = temp.path().join("Demo");
    fs::create_dir_all(demo.join("Leftover")).expect("mkdir");
    fs::write(
        demo.join("package.mo"),
        "package Demo\n  model Ramp\n    Real x = 2*time;\n  end Ramp;\nend Demo;\n",
    )
    .expect("write package");
    fs::write(
        demo.join("Leftover").join("Old.mo"),
        "within Demo.Leftover;\nmodel Old\n  Real x = time;\nend Old;\n",
    )
    .expect("write leftover");
    let root = temp.path().to_string_lossy().into_owned();

    Compiler::new()
        .model("UsesDemo")
        .source_root(&root)
        .compile_str(
            "model UsesDemo\n  Demo.Ramp ramp;\nend UsesDemo;\n",
            "UsesDemo.mo",
        )
        .expect("the package loads without the directory that is no package");

    Compiler::new()
        .model("UsesOld")
        .source_root(&root)
        .compile_str(
            "model UsesOld\n  Demo.Leftover.Old old;\nend UsesOld;\n",
            "UsesOld.mo",
        )
        .expect_err("what is in the directory is no class of the package");
}
