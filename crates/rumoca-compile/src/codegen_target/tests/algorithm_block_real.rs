//! `algorithm_block_real` selects the Real format an `algorithm-block`
//! target refines and prints its block in.

use super::super::TargetBundle;
use super::{parse_target_manifest, stage_of};
use rumoca_ir_solve::SolveRealFormat;

#[test]
fn algorithm_block_real_selects_the_block_profile_of_an_algorithm_block_target() {
    let source = |ir, real: &str| {
        format!(
            r#"
version = 1
ir = "{ir}"
reads = ["{ir_stage}"]
{real}

[integer]
minimum = -2147483648
maximum = 2147483647

[capabilities]

[[files]]
path = "model.c"
template = "model.c.jinja"
"#,
            ir_stage = stage_of(ir)
        )
    };
    let format = |real| {
        parse_target_manifest(&source("algorithm-block", real))
            .unwrap()
            .algorithm_block_profile()
            .unwrap()
            .real_format()
    };
    assert_eq!(format(""), SolveRealFormat::Binary32);
    assert_eq!(
        format(r#"algorithm_block_real = "binary32""#),
        SolveRealFormat::Binary32
    );
    assert_eq!(
        format(r#"algorithm_block_real = "binary64""#),
        SolveRealFormat::Binary64
    );
    let real = r#"algorithm_block_real = "binary64""#;
    let wrong_ir = parse_target_manifest(&source("solve", real)).unwrap_err();
    assert!(
        wrong_ir.to_string().contains("only valid for"),
        "{wrong_ir}"
    );
    assert!(
        parse_target_manifest(&source(
            "algorithm-block",
            r#"algorithm_block_real = "f64""#
        ))
        .is_err()
    );
    let builtin = |name| {
        TargetBundle::builtin(name)
            .unwrap()
            .parse_manifest()
            .unwrap()
            .algorithm_block_profile()
            .unwrap()
            .real_format()
    };
    assert_eq!(builtin("embedded-c-galec"), SolveRealFormat::Binary32);
    assert_eq!(builtin("galec-production"), SolveRealFormat::Binary32);
    assert_eq!(
        builtin("embedded-c-galec-binary64"),
        SolveRealFormat::Binary64
    );
}
