use super::*;

#[test]
fn native_fmi3_restores_a_retained_state_across_instances() {
    let model = "FmiRetainedStateTransfer";
    let result = rumoca::Compiler::new()
        .model(model)
        .compile_str(
            include_str!("../../../fixtures/FmiRetainedStateTransfer.mo"),
            "FmiRetainedStateTransfer.mo",
        )
        .expect("compile retained state fixture");
    let work = tempdir().expect("retained state work directory");
    let target = custom_target(
        work.path(),
        "",
        concat!(
            "[fmi_deployment]\ninterfaces = \"co-simulation\"\n",
            "variable_kinds = [\"Real\"]\nfmu_state = true\nserialize_fmu_state = true\n",
        ),
    );
    let published = rumoca::compile_packaged_target(
        &result,
        model,
        target.to_str().unwrap(),
        work.path().join("out"),
    )
    .expect("publish retained state FMU");
    let (package, _) = published_fmu_paths(&published);
    let xml = fs::read_to_string(package.join("modelDescription.xml")).unwrap();
    assert!(xml.contains("canGetAndSetFMUState=\"true\""));
    assert!(xml.contains("canSerializeFMUState=\"true\""));
    let mut driver = include_str!("retained_state_driver.c")
        .replace("@TOKEN@", lifecycle::attribute(&xml, "instantiationToken"));
    for (placeholder, name) in [
        ("@COMMAND@", "command"),
        ("@X@", "x"),
        ("@HELD@", "held"),
        ("@COUNT@", "count"),
        ("@VOLTAGE@", "voltage"),
    ] {
        let declaration = xml
            .lines()
            .find(|line| line.contains(&format!("name=\"{name}\"")))
            .unwrap_or_else(|| panic!("missing FMI variable {name}"));
        driver = driver.replace(
            placeholder,
            lifecycle::attribute(declaration, "valueReference"),
        );
    }
    let path = package.join("retained_state_driver.c");
    fs::write(&path, driver).unwrap();
    run_fmi_driver(package, &path, model);
}

/// A serialized state's delay history count indexes the channel's fixed
/// history: an image whose count claims more points than the history holds
/// is refused, as its other structural fields are. It was accepted, and the
/// next delayed read ran past the history.
#[test]
fn native_fmi3_refuses_a_state_whose_delay_history_count_overruns_it() {
    let model = "DelayedState";
    let result = rumoca::Compiler::new()
        .model(model)
        .compile_str(
            "model DelayedState\n  Real x(start = 0, fixed = true);\n  Real d = delay(x, 0.5);\n\
             equation\n  der(x) = 1 + d;\nend DelayedState;\n",
            "DelayedState.mo",
        )
        .expect("compile delayed state fixture");
    let work = tempdir().expect("delayed state work directory");
    let target = custom_target(
        work.path(),
        "",
        concat!(
            "[fmi_deployment]\ninterfaces = \"co-simulation\"\n",
            "variable_kinds = [\"Real\"]\nfmu_state = true\nserialize_fmu_state = true\n",
        ),
    );
    let published = rumoca::compile_packaged_target(
        &result,
        model,
        target.to_str().unwrap(),
        work.path().join("out"),
    )
    .expect("publish delayed state FMU");
    let (package, _) = published_fmu_paths(&published);
    let xml = fs::read_to_string(package.join("modelDescription.xml")).unwrap();
    let driver =
        DELAY_COUNT_DRIVER.replace("@TOKEN@", lifecycle::attribute(&xml, "instantiationToken"));
    let path = package.join("delay_count_driver.c");
    fs::write(&path, driver).unwrap();
    run_fmi_driver(package, &path, model);
}

const DELAY_COUNT_DRIVER: &str = r#"
#include "sources/model.h"
#include <assert.h>

/* The checksum over a forged payload, so the structural check decides. */
static void resign(fmi3Byte* bytes, size_t size) {
    uint64_t hash = UINT64_C(14695981039346656037);
    for (size_t i = 0; i < size - 8; ++i) hash = (hash ^ bytes[i]) * UINT64_C(1099511628211);
    for (size_t i = 0; i < 8; ++i) bytes[size - 8 + i] = (fmi3Byte)(hash >> (8*i));
}

int main(void) {
    ModelInstance* m = fmi3InstantiateCoSimulation("delay", "@TOKEN@", NULL, false,
        false, false, false, NULL, 0, NULL, NULL, NULL);
    assert(m != NULL);
    assert(fmi3EnterInitializationMode(m, false, 0, 0, false, 0) == fmi3OK);
    assert(fmi3ExitInitializationMode(m) == fmi3OK);
    fmi3Boolean event, terminate, early;
    double last;
    assert(fmi3DoStep(m, 0, 0.25, false, &event, &terminate, &early, &last) == fmi3OK);
    fmi3FMUState state = NULL;
    assert(fmi3GetFMUState(m, &state) == fmi3OK);
    size_t size = 0;
    assert(fmi3SerializedFMUStateSize(m, state, &size) == fmi3OK);
    fmi3Byte* image = malloc(size);
    fmi3Byte* moved = malloc(size);
    assert(image && moved);
    assert(fmi3SerializeFMUState(m, state, image, size) == fmi3OK);
    /* The count's place in the image: the first byte one point less moves. */
    ModelInstance* held = state;
    assert(held->rmc_delay_n[0] > 0);
    held->rmc_delay_n[0] -= 1;
    assert(fmi3SerializeFMUState(m, state, moved, size) == fmi3OK);
    size_t at = 0;
    while (at < size && image[at] == moved[at]) ++at;
    assert(at + 8 <= size);
    fmi3FMUState decoded = NULL;
    assert(fmi3DeserializeFMUState(m, image, size, &decoded) == fmi3OK);
    assert(fmi3FreeFMUState(m, &decoded) == fmi3OK);
    /* One point more than a channel holds (RMC_DELAY_CAP, 1024). */
    const uint64_t count = 1025;
    for (size_t byte = 0; byte < 8; ++byte) image[at + byte] = (fmi3Byte)(count >> (8*byte));
    resign(image, size);
    assert(fmi3DeserializeFMUState(m, image, size, &decoded) == fmi3Error);
    assert(decoded == NULL);
    assert(fmi3FreeFMUState(m, &state) == fmi3OK);
    free(image);
    free(moved);
    fmi3FreeInstance(m);
    return 0;
}
"#;
