//! The generated C of a state-event FMI component compiles warning-free under
//! `-Wall -Wextra -Werror` at `-O2` and `-O3` with source fortification, the
//! optimization levels at which GCC's flow-sensitive warnings such as
//! `-Wmaybe-uninitialized` see through the inlined Co-Simulation locator
//! (SPEC_0044 ME-EVENT-004). Importers build packaged sources with warnings as
//! errors, so a warning there is a build failure. The module runs on Linux,
//! where `cc` is the GCC these warnings come from.

use std::path::{Path, PathBuf};
use std::process::Command;

mod co_simulation_nonfinite_stage;
mod initial_relations;
mod pulse_lifecycle;

const SOURCE: &str = r#"
model InitialRelation
  Real x(start = 0, fixed = true);
  Real y;
equation
  y = if x < 0.5 then sqrt(1-x) else sqrt(x-2);
  der(x) = y;
end InitialRelation;

model AuthoredInitial
  parameter Real k = 2;
  Real x(start = 1, fixed = true);
  discrete Real x0;
  Integer phase = if initial() then 1 else 2;
equation
  der(x) = if initial() then 7 else -x0 * phase;
  when initial() then
    x0 = k * x;
  end when;
end AuthoredInitial;

model Jitter
  Real x(start = 0, fixed = true);
  Real y(start = 1);
  Real z(start = 1);
  Integer n(start = 0, fixed = true);
equation
  der(x) = 1;
  y ^ 3 + y + 0.1 * z = 2 + x;
  z ^ 3 + 2 * z - 0.3 * y = 1 + 0.5 * x;
  when x > 0.45 then
    n = pre(n) + 1;
  end when;
end Jitter;

model SameTickAlias
  discrete Integer a(start = 0, fixed = true);
  Integer alias;
  discrete Integer b(start = 0, fixed = true);
equation
  when sample(0, 0.1) then
    a = pre(a) + 1;
  end when;
  alias = a;
  when sample(0, 0.1) then
    b = 10 * alias;
  end when;
end SameTickAlias;

model DynamicDeadline
  parameter Real wait = 0.3;
  Real x(start = 0, fixed = true);
  discrete Real entered(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
equation
  der(x) = 1;
  when time >= entered + wait then
    entered = time;
    n = pre(n) + 1;
  end when;
end DynamicDeadline;

model StartedLocal
  Real x(start = 1, fixed = true);
  discrete Real held(start = 2, fixed = true);
  Real y;
equation
  der(x) = -held * x;
  y = 2 * x;
  when x < 0.5 then
    held = 3;
  end when;
end StartedLocal;

model FixedDiscreteStarts
  parameter Integer n0 = 5;
  Real x(start = 1, fixed = true);
  discrete Real held(start = 7);
  Integer n;
initial equation
  held = 0.3;
  pre(n) = n0;
equation
  der(x) = -held * n * x;
  when sample(1, 1) then
    held = 2 * pre(held);
    n = pre(n) + 1;
  end when;
end FixedDiscreteStarts;

model DelayedLag
  parameter Real T = 0.3;
  Real x(start = 0, fixed = true);
  Real u = if time < 0.45 then 0 else 1;
  Real xd = delay(x, T);
  Real ud = delay(u, T);
  Real z(start = 0, fixed = true);
equation
  der(x) = u - x;
  der(z) = xd - z;
end DelayedLag;

model HomotopyRoot
  Real x(start = -2);
  Real s(start = 0, fixed = true);
  Boolean far = s > 1;
equation
  0 = homotopy(actual = x ^ 3 - 4 * x - 1, simplified = x - 2);
  der(s) = x;
end HomotopyRoot;

model RelationSwitch
  Real x(start = 1.0, fixed = true);
  Boolean low;
equation
  der(x) = if x > 0.5 then -1.0 else -0.2;
  low = x < 0.3;
end RelationSwitch;

model BouncingBall
  parameter Real e = 0.8;
  parameter Real g = 9.81;
  Real h(start = 1.0, fixed = true);
  Real v(start = 0.0, fixed = true);
equation
  der(h) = v;
  der(v) = -g;
  when h < 0 then
    reinit(v, -e * pre(v));
  end when;
end BouncingBall;

model StateAndTimeEvents
  Real x(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
  Integer m(start = 0, fixed = true);
  Integer ticks(start = 0, fixed = true);
  Integer sampled[2](each start = 0, each fixed = true);
  Integer previous[2](each start = -3, each fixed = true);
  Integer observed = previous[2];
equation
  der(x) = 1;
  when x >= 0.5 then
    n = pre(n) + 1;
  end when;
  when time >= 0.5 then
    m = pre(m) + 1;
  end when;
  when sample(0.05, 0.1) then
    ticks = pre(ticks) + 1;
  end when;
  when sample(0, 0.1) then
    sampled = pre(sampled) + {1, 2};
    previous = if initial() then sampled else pre(sampled);
  end when;
  assert(time < 2, "late");
end StateAndTimeEvents;
"#;

/// The FMI headers of `target`: the FMI 3 headers the fmi-ls-wasm target
/// carries, and the FMI 2 headers vendored as a test fixture.
fn headers(target: &str) -> PathBuf {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    match target {
        "fmi2" => manifest.join("tests/fixtures/fmi2-headers"),
        _ => manifest.join("../rumoca-phase-codegen/src/templates/fmi-ls-wasm/fmi3-headers"),
    }
}

/// Write the rendered sources of `model` for `target` under `work`; returns
/// the sources directory and its translation units.
fn render(work: &Path, model: &str, target: &str) -> (PathBuf, Vec<PathBuf>) {
    let compiled = rumoca::Compiler::new()
        .model(model)
        .compile_str(SOURCE, "StateEvents.mo")
        .unwrap_or_else(|error| panic!("compile {model}: {error:#}"));
    let files = rumoca::render_target_files(&compiled, model, target, None)
        .unwrap_or_else(|error| panic!("render {model} {target}: {error:#}"));
    let root = work.join(format!("{model}-{target}"));
    let sources = root.join("sources");
    std::fs::create_dir_all(&sources).expect("create the sources directory");
    let xml = files
        .iter()
        .find(|file| file.path == "modelDescription.xml")
        .expect("FMI metadata is rendered");
    std::fs::write(root.join("modelDescription.xml"), &xml.content).expect("write metadata");
    let mut units = Vec::new();
    for file in files
        .iter()
        .filter(|file| file.path.starts_with("sources/"))
    {
        let path = root.join(&file.path);
        std::fs::write(&path, &file.content).expect("write a rendered source");
        if file.path.ends_with(".c") {
            units.push(path);
        }
    }
    let model_c = std::fs::read_to_string(sources.join("model.c")).expect("read model.c");
    assert!(
        model_c.contains("rmc_cs_interval"),
        "{model} {target} carries the Co-Simulation state-event locator"
    );
    (sources, units)
}

/// Compile one translation unit with warnings as errors at `level`.
fn assert_warning_free(sources: &Path, target: &str, unit: &Path, level: &str, object: &Path) {
    let output = Command::new("cc")
        .args([
            "-std=c11",
            level,
            "-U_FORTIFY_SOURCE",
            "-D_FORTIFY_SOURCE=2",
            "-Wall",
            "-Wextra",
            "-Wmaybe-uninitialized",
            "-Werror",
            "-c",
        ])
        .arg(format!("-I{}", sources.display()))
        .arg(format!("-I{}", headers(target).display()))
        .arg(unit)
        .arg("-o")
        .arg(object)
        .output()
        .expect("start the C compiler");
    assert!(
        output.status.success(),
        "{target} {} at {level} did not compile warning-free:\n{}",
        unit.display(),
        String::from_utf8_lossy(&output.stderr)
    );
}

#[test]
fn generated_state_event_c_compiles_without_warnings_when_optimized() {
    let work = tempfile::tempdir().expect("a work directory");
    let object = work.path().join("unit.o");
    for (model, target) in [
        ("RelationSwitch", "fmi2"),
        ("RelationSwitch", "fmi3"),
        ("BouncingBall", "fmi2"),
        ("BouncingBall", "fmi3"),
        ("StateAndTimeEvents", "fmi2"),
        ("StateAndTimeEvents", "fmi3"),
        ("AuthoredInitial", "fmi2"),
        ("AuthoredInitial", "fmi3"),
        ("SameTickAlias", "fmi2"),
        ("SameTickAlias", "fmi3"),
        ("Jitter", "fmi2"),
        ("Jitter", "fmi3"),
        ("DynamicDeadline", "fmi2"),
        ("DynamicDeadline", "fmi3"),
        ("HomotopyRoot", "fmi2"),
        ("HomotopyRoot", "fmi3"),
        ("DelayedLag", "fmi2"),
        ("DelayedLag", "fmi3"),
    ] {
        let (sources, units) = render(work.path(), model, target);
        for (level, unit) in ["-O2", "-O3"]
            .into_iter()
            .flat_map(|level| units.iter().map(move |unit| (level, unit)))
        {
            assert_warning_free(&sources, target, unit, level, &object);
        }
    }
}

/// An importer that defines no tolerance leaves `m->tolerance` at 0. The event
/// iteration's change tests then compare at the projection's own convergence
/// tolerance, not bitwise: a projection of a torn fluid network moves its
/// coordinates by a few ulps on every pass, and a bitwise test never settles.
#[test]
fn event_change_tests_default_to_the_projection_tolerance() {
    let work = tempfile::tempdir().expect("a work directory");
    for target in ["fmi2", "fmi3"] {
        let (sources, _) = render(work.path(), "Jitter", target);
        let model_c = std::fs::read_to_string(sources.join("model.c")).expect("read model.c");
        assert!(
            model_c.contains("#define RMC_TOL"),
            "{target} projects its algebraics"
        );
        assert!(model_c.contains("static double rmc_change_tolerance("));
        for line in model_c
            .lines()
            .filter(|line| line.contains("rmc_value_changed("))
        {
            assert!(
                line.contains("static bool rmc_value_changed(")
                    || line.contains("rmc_change_tolerance(m)"),
                "{target}: a change test reads the raw importer tolerance: {line}"
            );
        }
    }
}
