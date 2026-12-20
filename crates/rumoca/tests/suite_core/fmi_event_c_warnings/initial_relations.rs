//! Actual FMI C APIs keep raw initialization and held transient truth distinct.

use super::*;

#[test]
fn generated_fmi_c_initial_relations_clear_before_transient_and_reset() {
    run_driver("InitialRelation", DRIVER);
}

/// MLS §8.6: `initial()` is true at the initial event and false after it.
/// A `when initial()` body runs at the initial event, and an equation that
/// reads `initial()` outside a `when` settles again once it is false, before
/// the importer integrates: `der(x) = -x0 * phase` with `x0 = k * x = 2` and
/// `phase = 2`. Each run after a reset starts over from initialization.
#[test]
fn generated_fmi_c_authored_initial_holds_at_the_initial_event_only() {
    run_driver("AuthoredInitial", AUTHORED_DRIVER);
}

/// FMI 2.0.4 and 3.0 let an importer set every variable with a start value
/// before initialization (Simulink sets them all): a discrete local's start is
/// set and initialization starts from it; a variable it calculates is refused.
#[test]
fn generated_fmi_c_admits_a_start_set_before_initialization() {
    run_driver("StartedLocal", STARTED_DRIVER);
}

/// MLS §8.6: a discrete an initial equation fixes (`held = 0.3`), or whose
/// `pre` value one fixes (`pre(n) = n0`), starts from that value, not from its
/// start. Such a variable is `initial="calculated"`, without a start, and an
/// importer's set is refused: it was declared exact, accepted, and overwritten
/// while initializing.
#[test]
fn generated_fmi_c_refuses_a_start_an_initial_equation_fixes() {
    run_driver("FixedDiscreteStarts", FIXED_STARTS_DRIVER);
    for target in ["fmi2", "fmi3"] {
        let work = tempfile::tempdir().unwrap();
        let (sources, _) = render(work.path(), "FixedDiscreteStarts", target);
        let xml = std::fs::read_to_string(sources.parent().unwrap().join("modelDescription.xml"))
            .unwrap();
        for name in ["held", "n"] {
            let at = xml
                .find(&format!(" name=\"{name}\" "))
                .unwrap_or_else(|| panic!("{target} declares {name}"));
            let declaration = &xml[at..at + xml[at..].find("</").unwrap()];
            assert!(
                declaration.contains("initial=\"calculated\"") && !declaration.contains("start="),
                "{target} {name}: {declaration}"
            );
        }
    }
}

/// `homotopy(actual, simplified)` (MLS §3.7.4.3): the initialization walks
/// from the simplified system (`x = 2`) to the actual one (`x^3 - 4x - 1 = 0`)
/// and ends on the root that path reaches, 2.1149..., where a cold solve of the
/// actual system from the start -2 ends on -1.8608.... Each run after a reset
/// walks it again.
#[test]
fn generated_fmi_c_initialization_follows_the_homotopy_path() {
    run_driver("HomotopyRoot", HOMOTOPY_DRIVER);
}

/// Compile `driver` against the rendered FMI 2 and FMI 3 sources of `model`
/// and run it.
fn run_driver(model: &str, driver: &str) {
    for target in ["fmi2", "fmi3"] {
        let work = tempfile::tempdir().unwrap();
        let (sources, units) = render(work.path(), model, target);
        let xml = std::fs::read_to_string(sources.parent().unwrap().join("modelDescription.xml"))
            .unwrap();
        let attribute = if target == "fmi2" {
            b"guid".as_slice()
        } else {
            b"instantiationToken"
        };
        let identity =
            pulse_lifecycle::xml_attribute(&xml, b"fmiModelDescription", attribute, None);
        let identifier =
            pulse_lifecycle::xml_attribute(&xml, b"ModelExchange", b"modelIdentifier", None);
        let driver = driver
            .replace("@VR_HELD@", &value_reference(&xml, "held"))
            .replace("@VR_Y@", &value_reference(&xml, "y"))
            .replace("@VR_N@", &value_reference(&xml, "n"))
            .replace("@ABI@", if target == "fmi2" { FMI2 } else { FMI3 })
            .replace("@IDENTITY@", &identity)
            .replace("@IDENTIFIER@", &identifier);
        let source = work.path().join("initial.c");
        let binary = work.path().join("initial");
        std::fs::write(&source, driver).unwrap();
        let output = Command::new("cc")
            .args(["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror"])
            .arg(format!("-I{}", sources.display()))
            .arg(format!("-I{}", headers(target).display()))
            .args(units)
            .arg(source)
            .args(["-lm", "-o"])
            .arg(&binary)
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let output = Command::new(binary).output().unwrap();
        assert!(
            output.status.success(),
            "{model} {target} initialization lifecycle: {:?}\n{}\n{}",
            output.status.code(),
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
    }
}

const DRIVER: &str = r#"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
@ABI@
#define CHECK(c) do { if (!(c)) { printf("failed at %d\n", __LINE__); return 1; } } while (0)
int main(void) {
    Instance c = instantiate("@IDENTITY@");
    CHECK(c != NULL);
    for (int run = 0; run < 2; ++run) {
        CHECK(initialize(c));
        double x = -1, derivative = -1;
        CHECK(states(c, &x) == 0 && x == 0);
        CHECK(derivatives(c, &derivative) == 0 && derivative == 1);
        /* A trial across the root cannot change held event truth. Raw truth
           would select sqrt(x-2), which is invalid at this coordinate. */
        x = 0.75;
        CHECK(set_states(c, &x) == 0);
        CHECK(derivatives(c, &derivative) == 0 && derivative == 0.5);
        CHECK(reset(c) == 0);
    }
    release(c);
    return 0;
}
"#;

const AUTHORED_DRIVER: &str = r#"
#include <stdio.h>
@ABI@
#define CHECK(c) do { if (!(c)) { printf("failed at %d\n", __LINE__); return 1; } } while (0)
int main(void) {
    Instance c = instantiate("@IDENTITY@");
    CHECK(c != NULL);
    for (int run = 0; run < 2; ++run) {
        CHECK(initialize(c));
        double x = -1, derivative = 0;
        CHECK(states(c, &x) == 0 && x == 1);
        /* 0 if `when initial()` never ran, -2 if phase kept its initial 1. */
        CHECK(derivatives(c, &derivative) == 0 && derivative == -4);
        /* x0 and phase are held between events: a trial state moves neither. */
        x = 3;
        CHECK(set_states(c, &x) == 0);
        CHECK(derivatives(c, &derivative) == 0 && derivative == -4);
        CHECK(reset(c) == 0);
    }
    release(c);
    return 0;
}
"#;

/// A variable's value reference in a rendered model description, FMI 2's or 3's.
fn value_reference(xml: &str, name: &str) -> String {
    let Some(at) = xml.find(&format!(" name=\"{name}\" ")) else {
        return "4294967295".into();
    };
    let rest = &xml[at..];
    let start = rest.find("valueReference=\"").expect("a value reference") + 16;
    rest[start..]
        .split('"')
        .next()
        .unwrap_or_default()
        .to_string()
}

const STARTED_DRIVER: &str = r#"
#include <stdio.h>
@ABI@
#define CHECK(c) do { if (!(c)) { printf("failed at %d\n", __LINE__); return 1; } } while (0)
#ifdef fmi2Version
static int set_real(Instance c, unsigned vr, double v) { fmi2ValueReference r = vr; return fmi2SetReal(c, &r, 1, &v); }
#else
static int set_real(Instance c, unsigned vr, double v) { fmi3ValueReference r = vr; return fmi3SetFloat64(c, &r, 1, &v, 1); }
#endif
int main(void) {
    Instance c = instantiate("@IDENTITY@");
    CHECK(c != NULL);
    /* initial = exact: its start, set before initialization */
    CHECK(set_real(c, @VR_HELD@, 4.0) == 0);
    /* initial = calculated: not the importer's to set */
    CHECK(set_real(c, @VR_Y@, 1.0) != 0);
    CHECK(initialize(c));
    double x = -1, derivative = 0;
    CHECK(states(c, &x) == 0 && x == 1);
    /* der(x) = -held * x from the start the importer set */
    CHECK(derivatives(c, &derivative) == 0 && derivative == -4);
    x = 1;
    CHECK(set_states(c, &x) == 0);
    release(c);
    return 0;
}
"#;

const FIXED_STARTS_DRIVER: &str = r#"
#include <math.h>
#include <stdio.h>
@ABI@
#define CHECK(c) do { if (!(c)) { printf("failed at %d\n", __LINE__); return 1; } } while (0)
#ifdef fmi2Version
static int set_real(Instance c, unsigned vr, double v) { fmi2ValueReference r = vr; return fmi2SetReal(c, &r, 1, &v); }
static int set_integer(Instance c, unsigned vr, int v) { fmi2ValueReference r = vr; fmi2Integer w = v; return fmi2SetInteger(c, &r, 1, &w); }
#else
static int set_real(Instance c, unsigned vr, double v) { fmi3ValueReference r = vr; return fmi3SetFloat64(c, &r, 1, &v, 1); }
static int set_integer(Instance c, unsigned vr, int v) { fmi3ValueReference r = vr; fmi3Int64 w = v; return fmi3SetInt64(c, &r, 1, &w, 1); }
#endif
int main(void) {
    Instance c = instantiate("@IDENTITY@");
    CHECK(c != NULL);
    /* initial = calculated: the initial equations fix them, not the importer */
    CHECK(set_real(c, @VR_HELD@, 4.0) != 0);
    CHECK(set_integer(c, @VR_N@, 9) != 0);
    CHECK(initialize(c));
    double x = -1, derivative = 0;
    CHECK(states(c, &x) == 0 && x == 1);
    /* der(x) = -held * n * x from held = 0.3 and n = pre(n) = n0 = 5 */
    CHECK(derivatives(c, &derivative) == 0 && fabs(derivative + 1.5) < 1e-12);
    CHECK(set_states(c, &x) == 0);
    release(c);
    return 0;
}
"#;

const HOMOTOPY_DRIVER: &str = r#"
#include <math.h>
#include <stdio.h>
@ABI@
#define CHECK(c) do { if (!(c)) { printf("failed at %d\n", __LINE__); return 1; } } while (0)
int main(void) {
    Instance c = instantiate("@IDENTITY@");
    CHECK(c != NULL);
    for (int run = 0; run < 2; ++run) {
        CHECK(initialize(c));
        double s = -1, derivative = 0;
        CHECK(states(c, &s) == 0 && s == 0);
        /* der(s) = x, x the root the path reaches */
        CHECK(derivatives(c, &derivative) == 0 && fabs(derivative - 2.1149075414767555) < 1e-9);
        s = 0;
        CHECK(set_states(c, &s) == 0);
        CHECK(reset(c) == 0);
    }
    release(c);
    return 0;
}
"#;

const FMI2: &str = r#"
#define FMI2_FUNCTION_PREFIX @IDENTIFIER@_
#include "fmi2Functions.h"
typedef fmi2Component Instance;
static Instance instantiate(const char* id) {
    fmi2CallbackFunctions callbacks = { NULL, calloc, free, NULL, NULL };
    return fmi2Instantiate("initial", fmi2ModelExchange, id, NULL, &callbacks, 0, 0);
}
static int initialize(Instance c) {
    if (fmi2SetupExperiment(c, 0, 0, 0, 1, 1) != fmi2OK ||
        fmi2EnterInitializationMode(c) != fmi2OK || fmi2ExitInitializationMode(c) != fmi2OK) return 0;
    fmi2EventInfo event = {0};
    do { if (fmi2NewDiscreteStates(c, &event) != fmi2OK) return 0; } while (event.newDiscreteStatesNeeded);
    return fmi2EnterContinuousTimeMode(c) == fmi2OK;
}
static int states(Instance c, double* x) { return fmi2GetContinuousStates(c, x, 1); }
static int set_states(Instance c, const double* x) { return fmi2SetContinuousStates(c, x, 1); }
static int derivatives(Instance c, double* dx) { return fmi2GetDerivatives(c, dx, 1); }
#define reset fmi2Reset
#define release fmi2FreeInstance
"#;

const FMI3: &str = r#"
#define FMI3_FUNCTION_PREFIX @IDENTIFIER@_
#include "fmi3Functions.h"
typedef fmi3Instance Instance;
static Instance instantiate(const char* id) {
    return fmi3InstantiateModelExchange("initial", id, NULL, 0, 0, NULL, NULL);
}
static int initialize(Instance c) {
    if (fmi3EnterInitializationMode(c, 0, 0, 0, 1, 1) != fmi3OK ||
        fmi3ExitInitializationMode(c) != fmi3OK) return 0;
    fmi3Boolean again, terminate, nominals, states, next;
    fmi3Float64 time;
    do {
        if (fmi3UpdateDiscreteStates(c, &again, &terminate, &nominals, &states, &next, &time) != fmi3OK) return 0;
    } while (again);
    return fmi3EnterContinuousTimeMode(c) == fmi3OK;
}
static int states(Instance c, double* x) { return fmi3GetContinuousStates(c, x, 1); }
static int set_states(Instance c, const double* x) { return fmi3SetContinuousStates(c, x, 1); }
static int derivatives(Instance c, double* dx) { return fmi3GetContinuousStateDerivatives(c, dx, 1); }
#define reset fmi3Reset
#define release fmi3FreeInstance
"#;

/// `edge(b)` and a latch on its own `pre` outside a `when` are discrete rows
/// whose `pre` the event passes advance (`Fixed`): the C profile executes them.
#[test]
fn fmi_targets_admit_discrete_rows_that_read_pre() {
    let result = rumoca::Compiler::new()
        .model("EdgeLatch")
        .compile_str(
            "model EdgeLatch\n Real x(start=0, fixed=true);\n Boolean b = x > 0.5;\n\
             Boolean on(start=false, fixed=true);\n equation\n der(x) = 1;\n\
             on = edge(b) or pre(on);\n end EdgeLatch;",
            "EdgeLatch.mo",
        )
        .unwrap();
    for target in ["fmi2", "fmi3"] {
        let rendered = rumoca::render_target_files(&result, "EdgeLatch", target, None);
        assert!(rendered.is_ok(), "{target}: {:?}", rendered.err());
    }
}

/// A clocked producer reads another's value of the same tick through an alias
/// that a discrete row owns: the C settle reaches the ordered schedule's value.
#[test]
fn fmi_targets_admit_computed_clock_intermediates() {
    let result = rumoca::Compiler::new()
        .model("SameTickAlias")
        .compile_str(
            "model SameTickAlias\n discrete Integer a(start=0, fixed=true);\n Integer alias;\n\
             discrete Integer b(start=0, fixed=true);\n equation\n\
             when sample(0, 0.1) then a = pre(a) + 1; end when;\n alias = a;\n\
             when sample(0, 0.1) then b = 10 * alias; end when;\n end SameTickAlias;",
            "SameTickAlias.mo",
        )
        .unwrap();
    for target in ["fmi2", "fmi3"] {
        let rendered = rumoca::render_target_files(&result, "SameTickAlias", target, None);
        assert!(rendered.is_ok(), "{target}: {:?}", rendered.err());
    }
}

#[test]
fn fmi_targets_admit_exact_integer_relation_initialization() {
    let result = rumoca::Compiler::new()
        .model("IntegerPrecision")
        .compile_str(
            "model IntegerPrecision input Integer n(start=0); output Integer y;\n\
         equation y=if n<0 then -2147483648+n+1 else 2147483647+n; end IntegerPrecision;",
            "IntegerPrecision.mo",
        )
        .unwrap();
    let package = rumoca_sim::lower_solve_package(&result.dae).unwrap();
    for target in ["fmi2", "fmi3"] {
        let rendered = rumoca::render_target_files(&result, "IntegerPrecision", target, None);
        assert!(
            rendered.is_ok(),
            "{target}: {rendered:?}\nInteger relation programs: {:?}\nTyped owners: {:?}",
            package.problem.discrete.rhs.programs(),
            package
                .pure_calls
                .owners()
                .iter()
                .map(|owner| owner.body())
                .collect::<Vec<_>>()
        );
    }
}
