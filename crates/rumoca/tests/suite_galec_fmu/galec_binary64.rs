//! The `embedded-c-galec-binary64` target prints the GALEC-derived embedded C
//! in binary64: `double` storage and arithmetic, unsuffixed literals and the
//! unsuffixed <math.h> functions. A discrete PI controller with a `sqrt`,
//! `sin` and `exp` term, an Integer and a Boolean is rendered through the
//! public `render_target_files` entry point, passes the target's compile
//! preflight, and its 50-tick lifecycle equals bit for bit the same refined
//! Solve block run by the Solve evaluator under the target's binary64
//! profile (every operation rounded to binary64, as the C does when built
//! with `-ffp-contract=off`).

use std::fs;
use std::path::Path;

use rumoca_compile::codegen::targets::TargetBundle;
use rumoca_eval_solve::{TypedValue, eval_algorithm_method};
use rumoca_ir_solve::{SolveAlgorithmBlock, SolveBlockMethodKind, SolveRealFormat, SolveValue};
use rumoca_phase_galec::{GalecInput, GalecOptions, lower_to_algorithm_code};
use rumoca_phase_solve::lower_algorithm_block;

use super::cc_support;
use super::galec_solve_c_faults::{scalar, snapshot};

const TARGET: &str = "embedded-c-galec-binary64";
const MODEL: &str = "DiscretePI";
const TICKS: usize = 50;
const SOURCE: &str = r#"
model DiscretePI
  parameter Real kp = 2.0;
  parameter Real ki = 0.5;
  input Real r;
  input Real y;
  discrete Real integ(start = 0.0, fixed = true);
  discrete output Real u(start = 0.0, fixed = true);
  discrete output Real shaped(start = 0.0, fixed = true);
  discrete output Integer ticks(start = 0, fixed = true);
  discrete output Boolean saturated(start = false, fixed = true);
equation
  when sample(0, 0.01) then
    integ = pre(integ) + ki * 0.01 * (r - y);
    u = kp * (r - y) + integ;
    shaped = sqrt(abs(u)) + sin(u) * exp(-0.1 * integ);
    ticks = pre(ticks) + 1;
    saturated = u > 1.0;
  end when;
end DiscretePI;
"#;

/// The inputs `(r, y)` of tick `k`: a setpoint step down halfway and a
/// ramping measurement, so `u` crosses the saturation limit both ways.
fn inputs(k: usize) -> (f64, f64) {
    let r = if k < TICKS / 2 { 1.0 } else { -0.5 };
    (r, 0.02 * k as f64)
}

const DRIVER: &str = r#"#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "DiscretePI.h"

static const uint64_t R[] = {@R@};
static const uint64_t Y[] = {@Y@};

static double real(uint64_t word) {
    double value;
    memcpy(&value, &word, sizeof value);
    return value;
}

static void bits(const void *value, size_t size) {
    uint64_t word = 0;
    memcpy(&word, value, size);
    printf(" %0*" PRIx64, size == 1 ? 1 : (int)(2 * size), word);
}

static void dump(const DiscretePIState *s, const char *at) {
    printf("%s", at);
    bits(&s->r, sizeof s->r);
    bits(&s->y, sizeof s->y);
    bits(&s->u, sizeof s->u);
    bits(&s->shaped, sizeof s->shaped);
    bits(&s->ticks, sizeof s->ticks);
    bits(&s->saturated, sizeof s->saturated);
    bits(&s->kp, sizeof s->kp);
    bits(&s->ki, sizeof s->ki);
    bits(&s->integ, sizeof s->integ);
    bits(&s->previous_integ, sizeof s->previous_integ);
    bits(&s->previous_ticks, sizeof s->previous_ticks);
    bits(&s->samplePeriod, sizeof s->samplePeriod);
    printf(" %08x\n", (unsigned int)s->rumoca_galec_error_signal_status);
}

int main(void) {
    static DiscretePIState s;
    s.kp = 2.0;
    s.ki = 0.5;
    s.r = real(R[0]);
    s.y = real(Y[0]);
    DiscretePI_startup(&s);
    dump(&s, "startup");
    for (size_t k = 0; k < sizeof R / sizeof R[0]; ++k) {
        s.r = real(R[k]);
        s.y = real(Y[k]);
        DiscretePI_dostep(&s);
        dump(&s, "dostep");
    }
    return 0;
}
"#;

/// The block the target prints, refined under the target's own profile.
fn refined_block() -> SolveAlgorithmBlock {
    let compiled = rumoca::Compiler::new()
        .model(MODEL)
        .compile_str(SOURCE, &format!("{MODEL}.mo"))
        .expect("the fixture compiles");
    let package = lower_to_algorithm_code(
        &GalecInput::new(&compiled.dae, MODEL),
        &GalecOptions::default(),
    )
    .expect("the fixture projects to GALEC");
    let profile = TargetBundle::builtin(TARGET)
        .expect("a built-in target")
        .parse_manifest()
        .expect("its manifest parses")
        .algorithm_block_profile()
        .expect("its profile");
    assert_eq!(profile.real_format(), SolveRealFormat::Binary64);
    lower_algorithm_block(&package, profile).expect("the fixture refines")
}

fn evaluator_trace(block: &SolveAlgorithmBlock) -> String {
    let profile = block.arithmetic();
    let slot = |name: &str| {
        block
            .slots()
            .iter()
            .position(|slot| slot.source().qualified_name() == name)
            .unwrap_or_else(|| panic!("no slot {name}"))
    };
    let real = |value| Some(scalar(SolveValue::real(profile, value)));
    let mut state: Vec<Option<TypedValue>> = vec![None; block.slots().len()];
    state[slot("kp")] = real(2.0);
    state[slot("ki")] = real(0.5);
    let mut trace = String::new();
    for k in 0..=TICKS {
        let (method, at, (r, y)) = match k {
            0 => (SolveBlockMethodKind::Startup, "startup", inputs(0)),
            _ => (SolveBlockMethodKind::DoStep, "dostep", inputs(k - 1)),
        };
        state[slot("r")] = real(r);
        state[slot("y")] = real(y);
        let failed = eval_algorithm_method(block, method, &mut state).is_err();
        trace.push_str(&format!("{at} {}\n", snapshot(block, &state, failed)));
    }
    trace
}

fn hex_words(values: impl Iterator<Item = f64>) -> String {
    values
        .map(|value| format!("UINT64_C(0x{:016x})", value.to_bits()))
        .collect::<Vec<_>>()
        .join(", ")
}

fn c_trace(dir: &Path) -> String {
    let driver = DRIVER
        .replace("@R@", &hex_words((0..TICKS).map(|k| inputs(k).0)))
        .replace("@Y@", &hex_words((0..TICKS).map(|k| inputs(k).1)));
    fs::write(dir.join("driver.c"), driver).expect("write driver");
    let exe = dir.join("pi");
    let output = cc_support::cc()
        .args([
            "-O2",
            "-std=c99",
            "-ffp-contract=off",
            "-Wall",
            "-Wextra",
            "-Werror",
        ])
        .arg("-o")
        .arg(&exe)
        .arg(dir.join(format!("{MODEL}.c")))
        .arg(dir.join("driver.c"))
        .arg("-lm")
        .output()
        .expect("cc");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let run = std::process::Command::new(&exe).output().expect("run");
    assert!(run.status.success());
    String::from_utf8_lossy(&run.stdout).replace("\r\n", "\n")
}

/// The completion message's compile preflight, on both translation units.
fn preflight(dir: &Path, model: &str) {
    let output = cc_support::assurance_c99_cc()
        .current_dir(dir)
        .args(["-c", "rumoca_galec_kernels.c", &format!("{model}.c")])
        .output()
        .expect("cc");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
}

/// Render `source` through the target, as a consumer calls it, into a fresh
/// directory.
fn render(model: &str, source: &str) -> tempfile::TempDir {
    let compiled = rumoca::Compiler::new()
        .model(model)
        .compile_str(source, &format!("{model}.mo"))
        .expect("the fixture compiles");
    let files = rumoca::render_target_files(&compiled, model, TARGET, None)
        .unwrap_or_else(|error| panic!("{TARGET} renders: {error:#}"));
    let dir = tempfile::tempdir().expect("work directory");
    for file in &files {
        fs::write(dir.path().join(&file.path), &file.content).expect("write");
    }
    dir
}

fn assert_binary64_spelling(name: &str, text: &str) {
    assert!(text.contains("double"), "{name} uses double:\n{text}");
    for single in ["float ", "(float)", "float*", "0.0f", "HUGE_VALF"] {
        assert!(!text.contains(single), "{name} spells `{single}`:\n{text}");
    }
    for function in [
        "fabsf", "sqrtf", "expf", "logf", "floorf", "ceilf", "truncf", "sinf", "cosf", "tanf",
        "atan2f", "powf",
    ] {
        assert!(
            !text.contains(&format!("{function}(")),
            "{name} calls `{function}`:\n{text}"
        );
    }
}

#[test]
fn the_binary64_target_prints_double_c_with_the_evaluators_bits() {
    let dir = render(MODEL, SOURCE);
    let text = |path: &str| fs::read_to_string(dir.path().join(path)).expect("rendered");
    for path in [
        "DiscretePI.h",
        "DiscretePI.c",
        "rumoca_galec_kernels.h",
        "rumoca_galec_kernels.c",
    ] {
        assert_binary64_spelling(path, &text(path));
    }
    let version = |format| rumoca_phase_codegen::templates::galec_kernel_library_version(format);
    assert_ne!(version("binary64"), version("binary32"));
    assert!(text("rumoca_galec_kernels.h").contains(&format!(
        "#define RUMOCA_GALEC_KERNELS_VERSION UINT32_C(0x{:08x})",
        version("binary64")
    )));

    let block = refined_block();
    let digest = block.digest().expect("digest").to_string();
    assert!(
        text("DiscretePI.c").contains(&digest),
        "the C is printed from the block the evaluator runs"
    );
    preflight(dir.path(), MODEL);
    let c = c_trace(dir.path());
    let reference = evaluator_trace(&block);
    assert_eq!(c.lines().count(), TICKS + 1, "{c}");
    assert_eq!(c, reference, "C (left) and the Solve evaluator (right)");
}

/// <math.h> declares the unsuffixed functions binary64 C calls, so a model
/// function may not keep one of their names as its C name.
#[test]
fn a_function_named_like_a_binary64_math_function_is_renamed() {
    const LIBM_NAMED: &str = r#"
model LibmNamed
  function pow
    input Real x;
    output Real y;
  algorithm
    y := x ^ 1.5;
  end pow;
  input Real u;
  discrete output Real y(start = 0.0, fixed = true);
equation
  when sample(0, 0.1) then
    y = pow(abs(u) + 1.0);
  end when;
end LibmNamed;
"#;
    let dir = render("LibmNamed", LIBM_NAMED);
    let source = fs::read_to_string(dir.path().join("LibmNamed.c")).expect("rendered");
    assert!(!source.contains("static int pow("), "{source}");
    preflight(dir.path(), "LibmNamed");
}
