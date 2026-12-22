//! SPEC_0044 ME-EVENT-002: the packaged FMI 2 and 3 components execute the
//! events `rumoca sim` executes, and their Model Exchange and Co-Simulation
//! traces agree with the reference at every output point.
//!
//! Each case is one Modelica model, a reference trace, and the trace FMPy
//! records from the packaged FMU in both interfaces. The reference is the
//! simulation's own trace or, for a model driven by an importer-supplied
//! input, its closed form. The value at an event instant is its right limit
//! in every trace.

use super::*;

const SOURCE: &str = r#"
block RelationOnInput
  input Real u = 0;
  output Real y;
equation
  y = if u > 0 then u else 0;
end RelationOnInput;

model DiscreteFromState
  Real x(start = 0, fixed = true);
  Boolean b;
equation
  der(x) = 1;
  b = noEvent(x > 0.5);
end DiscreteFromState;

block RelationOnTime
  parameter Real startTime = 0.5;
  output Real y;
equation
  y = if time < startTime then 0 else 1;
end RelationOnTime;

model WhenTime
  Real x(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
equation
  der(x) = 1;
  when time > 0.5 then
    n = pre(n) + 1;
  end when;
end WhenTime;

model WhenSample
  Real x(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
equation
  der(x) = 1;
  when sample(0, 0.1) then
    n = pre(n) + 1;
  end when;
end WhenSample;

model SampleAndStateEvents
  Real x(start = 0, fixed = true);
  Real held(start = 0, fixed = true);
  Integer ticks(start = 0, fixed = true);
  Integer crossings(start = 0, fixed = true);
equation
  der(x) = 1;
  when sample(0.05, 0.1) then
    ticks = pre(ticks) + 1;
    held = x;
  end when;
  when x > 0.43 then
    crossings = pre(crossings) + 1;
  end when;
end SampleAndStateEvents;

model WhenRelation
  Real x(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
equation
  der(x) = 1;
  when x > 0.5 then
    n = pre(n) + 1;
  end when;
end WhenRelation;

model CoincidentStateAndTimeEvents
  Real x(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
  Integer m(start = 0, fixed = true);
  Integer s(start = 0, fixed = true);
equation
  der(x) = 1;
  when x >= 0.5 then
    n = pre(n) + 1;
  end when;
  when time >= 0.5 then
    m = pre(m) + 1;
  end when;
  s = n + 10 * m;
end CoincidentStateAndTimeEvents;

model RootJustBeforeTimeEvent
  Real x(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
  Integer m(start = 0, fixed = true);
equation
  der(x) = 1;
  when x >= 0.499999999999997 then
    n = pre(n) + 1;
  end when;
  when sample(0.5, 1) then
    m = pre(m) + 1;
  end when;
end RootJustBeforeTimeEvent;

model WhenInitial
  parameter Real k = 2;
  Real x(start = 1, fixed = true);
  discrete Real x0;
equation
  der(x) = 1;
  when initial() then
    x0 = k * x;
  end when;
end WhenInitial;

model InitialInWhenList
  Real x(start = 0, fixed = true);
  Boolean u = x > 0.45;
  discrete Real held(start = 0, fixed = true);
equation
  der(x) = 1;
  when {initial(), edge(u)} then
    held = if initial() then -1 else x;
  end when;
end InitialInWhenList;

model InitialOutsideWhen
  Integer k = if initial() then 1 else 2;
  Boolean go = initial();
  Real x(start = 0, fixed = true);
  Integer n(start = 0, fixed = true);
equation
  der(x) = k;
  when {go, x > 0.45} then
    n = pre(n) + 1;
  end when;
end InitialOutsideWhen;

model EdgeOutsideWhen
  Real x(start = 0, fixed = true);
  Boolean b = x > 0.45;
  Boolean on(start = false, fixed = true);
  Integer n(start = 0, fixed = true);
equation
  der(x) = 1;
  on = edge(b) or pre(on);
  when edge(b) then
    n = pre(n) + 1;
  end when;
end EdgeOutsideWhen;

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

model DelayedRamp
  parameter Real T = 0.3;
  Real x(start = 0, fixed = true);
  Real u = if time < 0.45 then 0 else 1;
  Real xd = delay(x, T);
  Real ud = delay(u, T);
  Real z(start = 0, fixed = true);
equation
  der(x) = u;
  der(z) = ud;
end DelayedRamp;

model DelayArrivesAtTimeEvent
  Real u = if time < 1 then 0 else 1;
  Real d = delay(u, 1);
  discrete Real m(start = -1, fixed = true);
equation
  when time >= 2 then
    m = d;
  end when;
end DelayArrivesAtTimeEvent;

model DelayArrivesAtDynamicEvent
  Real u = if time < 1 then 0 else 1;
  Real d = delay(u, 1);
  discrete Real due(start = 2, fixed = true);
  discrete Real m(start = -1, fixed = true);
equation
  when time >= due then
    m = d;
    due = pre(due) + 10;
  end when;
end DelayArrivesAtDynamicEvent;

model DelayDense
  Real x(start = 0, fixed = true);
  Real d = delay(x, 1);
  discrete Real s(start = 0, fixed = true);
equation
  der(x) = 1;
  when sample(0, 0.0005) then
    s = x;
  end when;
end DelayDense;

model DelayStartTick
  Integer c(start = 0, fixed = true);
  Real xr;
  Real d;
  Integer y;
equation
  when sample(0, 1) then
    c = 1 - pre(c);
  end when;
  xr = pre(c);
  d = delay(xr, 0.1);
  y = integer(delay(xr, 0.1));
end DelayStartTick;

model DelayStartTickWithState
  Real s(start = 0, fixed = true);
  discrete Real c(start = 2, fixed = true);
  Real d;
  Integer y;
equation
  der(s) = 1;
  when sample(0, 1) then
    c = pre(c) + 1;
  end when;
  d = delay(c, 0.1);
  y = integer(delay(c, 0.1));
end DelayStartTickWithState;

model DelayInitialAndTick
  Real s(start = 0, fixed = true);
  discrete Real c(start = 2, fixed = true);
  discrete Real e(start = 1, fixed = true);
  Real d;
  Real f;
equation
  der(s) = 1;
  when initial() then
    c = 5;
  end when;
  when sample(0, 1) then
    e = pre(e) + 1;
  end when;
  d = delay(c, 0.1);
  f = delay(e, 0.1);
end DelayInitialAndTick;

model DelayLagSquare
  input Real u(start = 0);
  Real s = if u > 5 then u else 0;
  Real d = delay(s, 0.001);
  Real x(start = 0, fixed = true);
equation
  der(x) = (d - x) / 0.2;
end DelayLagSquare;

model DelayWideMax
  Real s(start = 0, fixed = true);
  Real u = time * time;
  Real d = delay(u, 1, 1000);
equation
  der(s) = 1;
end DelayWideMax;

model DelayedSwitch
  Boolean on;
  Real x(start = 40, fixed = true);
  Real u = delay(x, 1);
  Real o = if on then 1 else 0;
equation
  on = pre(on) and u < 41 or u < 39;
  der(x) = if on then 1 else -1;
end DelayedSwitch;

model DiscreteStarts
  parameter Integer n0 = 5;
  Boolean on;
  Boolean pulse = time >= pulseStart and time < pulseStart + 0.5;
  discrete Real pulseStart;
  Integer n;
  discrete Integer count;
  discrete Real tStart;
  Real x(start = 40, fixed = true);
  Real o = if on then 1 else 0;
  Real p = if pulse then 1 else 0;
  Real c = n;
  Real w = if time < tStart + 0.5 then 3 else 0;
initial equation
  pre(on) = true;
  pulseStart = 0.3;
  pre(n) = n0;
initial algorithm
  count := integer((time + 0.25) / 1);
  tStart := -0.25 + count;
equation
  on = pre(on) and x < 41 or x < 39;
  der(x) = if on then 4 else -4;
  when sample(0.3, 1) then
    pulseStart = time;
  end when;
  when pulse then
    n = pre(n) + 2;
  end when;
  when integer((time + 0.25) / 1) > pre(count) then
    count = pre(count) + 1;
    tStart = time;
  end when;
end DiscreteStarts;

model HeldInit
  parameter Real pv0(fixed = false);
  Real x(start = 10, fixed = true);
  Real y = x + pv0;
  Boolean on = y < 30;
  Real pv = x + (if on then 5 else 0);
  Real o = if on then 1 else 0;
  Real p0 = pv0;
equation
  der(x) = if on then 1 else -1;
initial equation
  pv0 = pv;
end HeldInit;

model BranchJacobian
  function guarded
    input Real x;
    output Real y;
  algorithm
    assert(x > -1e9, "in range");
    y := x;
  end guarded;
  Real level(start = 2, fixed = true);
  Real p(start = 1e5);
  Boolean regular = level >= 1.1;
equation
  der(level) = -0.5;
  if regular then
    p + 1e-6 * p ^ 2 = 1.2e5 + guarded(1000 * level);
  else
    p = 1e5;
  end if;
end BranchJacobian;

model Xorshift
  pure function x64
    input Integer stateIn[2];
    output Real result;
    output Integer stateOut[2];
  external "C" ModelicaRandom_xorshift64star(stateIn, stateOut, result);
  end x64;
  pure function x128
    input Integer stateIn[4];
    output Real result;
    output Integer stateOut[4];
  external "C" ModelicaRandom_xorshift128plus(stateIn, stateOut, result);
  end x128;
  pure function x1024
    input Integer stateIn[33];
    output Real result;
    output Integer stateOut[33];
  external "C" ModelicaRandom_xorshift1024star(stateIn, stateOut, result);
  end x1024;
  parameter Integer seed = -7;
  parameter Real p = x64({seed, 3});
  discrete Real r64(start = 0, fixed = true);
  discrete Real r128(start = 0, fixed = true);
  discrete Real r1024(start = 0, fixed = true);
  discrete Integer s64[2](start = {seed, 3}, each fixed = true);
  discrete Integer s128[4](start = {1, -2, 2147483647, -2147483648}, each fixed = true);
  discrete Integer s1024[33](start = cat(1, {k*7919 - 100000 for k in 1:32}, {13}), each fixed = true);
  Real x(start = 0, fixed = true);
  Real q = p;
equation
  der(x) = r64 + r128 + r1024 - x;
  when sample(0, 0.25) then
    (r64, s64) = x64(pre(s64));
    (r128, s128) = x128(pre(s128));
    (r1024, s1024) = x1024(pre(s1024));
  end when;
end Xorshift;

model ImpureStream
  impure function setState
    input Integer state[33];
    input Integer id;
  external "C" ModelicaRandom_setInternalState_xorshift1024star(state, size(state, 1), id);
  end setState;
  impure function draw
    input Integer id;
    output Real y;
  external "C" y = ModelicaRandom_impureRandom_xorshift1024star(id);
  end draw;
  discrete Real r(start = 0, fixed = true);
  discrete Integer id(start = 0, fixed = true);
algorithm
  when initial() then
    setState({k*31 for k in 1:33}, 5);
    id := 5;
  elsewhen sample(0.1, 0.25) then
    r := draw(pre(id));
  end when;
end ImpureStream;

model SlowSettle
  discrete Real d(start = 0);
  Real y(start = 1);
  Real x(start = 0, fixed = true);
equation
  y + 1e-3 * y ^ 3 = 0.4 * d + 1 + x;
  der(x) = 1;
  when {initial(), time >= 0.5} then
    d = y;
  end when;
end SlowSettle;

function RangedRoot "a square root that asserts its range, as a medium's function does"
  input Real x;
  output Real y;
algorithm
  assert(x > 0, "RangedRoot: x outside its range");
  y := sqrt(x);
end RangedRoot;

model StartingStep
  Real x(start = 1, fixed = true);
equation
  der(x) = -8 * (RangedRoot(x) ^ 2 - 0.2);
end StartingStep;

model HomotopyRoot
  Real x(start = -2);
  Real s(start = 0, fixed = true);
equation
  0 = homotopy(actual = x ^ 3 - 4 * x - 1, simplified = x - 2);
  der(s) = x;
end HomotopyRoot;

model AssertOnTime
  Real x(start = 0, fixed = true);
equation
  der(x) = 1;
  assert(time < 0.5, "late");
end AssertOnTime;

model AssertOnState
  Real x(start = 0, fixed = true);
equation
  der(x) = 1;
  assert(x < 0.5, "late");
end AssertOnState;
"#;

/// FMPy's rows of one interface, `interface,time,value...` per line.
const DRIVER: &str = r#"
import sys
import numpy as np
from fmpy import simulate_fmu
archive, stop, interval, names = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4].split(",")
signal = None
if len(sys.argv) > 5 and sys.argv[5]:
    points = [tuple(float(v) for v in point.split(":")) for point in sys.argv[5].split(",")]
    signal = np.array(points, dtype=[("time", np.float64), ("u", np.float64)])
for interface in ["ModelExchange", "CoSimulation"]:
    rows = simulate_fmu(archive, fmi_type=interface, stop_time=stop, output_interval=interval, output=names, input=signal)
    for row in rows:
        print(interface + "," + ",".join(repr(float(value)) for value in row))
"#;

/// The value of every compared variable at one output point.
type Point = Vec<f64>;
/// `(time, values)` rows in recording order.
type Rows = Vec<(f64, Point)>;

/// What the traces of a case are compared with.
enum Reference {
    /// The trace `rumoca sim` records.
    Simulation,
    /// The closed form of a model driven by the input signal: the values at
    /// an output point in Model Exchange and, in Co-Simulation, whose steps
    /// hold the input set at their start, the values of a step starting at
    /// `start`.
    ClosedForm {
        at: fn(time: f64) -> Point,
        held: fn(start: f64) -> Point,
    },
}

struct Case {
    model: &'static str,
    variables: &'static [&'static str],
    stop: f64,
    interval: f64,
    /// Points `(time, value)` of the input `u` the importer applies.
    input: &'static [(f64, f64)],
    reference: Reference,
}

impl Case {
    fn input_argument(&self) -> String {
        self.input
            .iter()
            .map(|(time, value)| format!("{time}:{value}"))
            .collect::<Vec<_>>()
            .join(",")
    }

    fn output_times(&self) -> Vec<f64> {
        (0..=(self.stop / self.interval).round() as usize)
            .map(|point| point as f64 * self.interval)
            .collect()
    }
}

fn simulated(compiled: &rumoca::CompilationResult, case: &Case) -> Rows {
    let result = rumoca_sim::simulate_dae_with_diagnostics(
        &compiled.dae,
        &rumoca_sim::SimOptions {
            t_end: case.stop,
            dt: Some(case.interval),
            ..rumoca_sim::SimOptions::default()
        },
    )
    .unwrap_or_else(|error| panic!("{} simulates: {error}", case.model));
    let columns: Vec<&Vec<f64>> = case
        .variables
        .iter()
        .map(|name| {
            let index = result
                .names
                .iter()
                .position(|candidate| candidate == name)
                .unwrap_or_else(|| panic!("{name} is recorded by the simulation"));
            &result.data[index]
        })
        .collect();
    result
        .times
        .iter()
        .enumerate()
        .map(|(row, time)| (*time, columns.iter().map(|column| column[row]).collect()))
        .collect()
}

fn fmu_driver(driver: &Path, archive: &Path, case: &Case) -> Command {
    let mut command = Command::new("python3");
    command
        .arg(driver)
        .arg(archive)
        .arg(case.stop.to_string())
        .arg(case.interval.to_string())
        .arg(case.variables.join(","))
        .arg(case.input_argument());
    command
}

fn fmu_rows(driver: &Path, archive: &Path, case: &Case) -> [Rows; 2] {
    let output = checked_output(
        &mut fmu_driver(driver, archive, case),
        &format!("{} FMPy trace", case.model),
    );
    let mut interfaces: [Rows; 2] = [Vec::new(), Vec::new()];
    for line in String::from_utf8_lossy(&output.stdout).lines() {
        let (interface, values) = line.split_once(',').expect("an interface-tagged row");
        let values: Vec<f64> = values
            .split(',')
            .map(|value| value.parse().expect("a numeric FMPy value"))
            .collect();
        let slot = usize::from(interface == "CoSimulation");
        interfaces[slot].push((values[0], values[1..].to_vec()));
    }
    interfaces
}

/// The last row recorded at output point `time`: an event instant is recorded
/// before and after its event, and the later row is the right limit.
fn last_row_at(rows: &Rows, time: f64) -> &Point {
    rows.iter()
        .rev()
        .find(|(candidate, _)| (candidate - time).abs() <= 1.0e-9)
        .map(|(_, values)| values)
        .unwrap_or_else(|| panic!("no row is recorded at t = {time}"))
}

fn assert_trace_agrees(case: &Case, label: &str, expected: impl Fn(f64) -> Point, actual: &Rows) {
    for time in case.output_times() {
        let (want, got) = (expected(time), last_row_at(actual, time));
        for ((name, want), got) in case.variables.iter().zip(&want).zip(got) {
            assert!(
                (want - got).abs() <= 1.0e-6,
                "{} {label} {name} at t = {time}: reference {want}, FMU {got}",
                case.model
            );
        }
    }
}

fn assert_cases_agree(cases: &[Case]) {
    if !conformance_prerequisites_are_available() {
        return;
    }
    assert_pinned_fmpy();
    let standards = standard_roots();
    let work = tempdir().expect("event FMI work directory");
    let driver = work.path().join("events.py");
    fs::write(&driver, DRIVER).expect("write the FMPy event driver");
    for case in cases {
        let compiled = rumoca::Compiler::new()
            .model(case.model)
            .compile_str(SOURCE, "Events.mo")
            .unwrap_or_else(|error| panic!("compile {}: {error:?}", case.model));
        let simulation = match case.reference {
            Reference::Simulation => simulated(&compiled, case),
            Reference::ClosedForm { .. } => Vec::new(),
        };
        for (target, standard) in [("fmi2", &standards.0), ("fmi3", &standards.1)] {
            let importer = tempdir().expect("create FMI importer work directory");
            let fmu = imported_fmu(
                work.path(),
                importer.path(),
                &compiled,
                case,
                target,
                standard,
            );
            let [exchange, co_simulation] = fmu_rows(&driver, &fmu.archive, case);
            let label = |interface| format!("{target} {interface}");
            match case.reference {
                Reference::ClosedForm { at, held } => {
                    assert_trace_agrees(case, &label("ModelExchange"), at, &exchange);
                    let interval = case.interval;
                    assert_trace_agrees(
                        case,
                        &label("CoSimulation"),
                        |time| held((time - interval).max(0.0)),
                        &co_simulation,
                    );
                }
                Reference::Simulation => {
                    let reference = |time| last_row_at(&simulation, time).clone();
                    assert_trace_agrees(case, &label("ModelExchange"), reference, &exchange);
                    assert_trace_agrees(case, &label("CoSimulation"), reference, &co_simulation);
                }
            }
        }
    }
}

/// The packaged FMU of `case`, validated against `standard`, as an
/// importer-owned copy in `importer`: FMPy adds binaries to its input archive,
/// so another cadence can rebuild the intact compiler output at the same path.
fn imported_fmu(
    work: &Path,
    importer: &Path,
    compiled: &rumoca::CompilationResult,
    case: &Case,
    target: &'static str,
    standard: &FmiStandard,
) -> BuiltFmu {
    let fmu = build_named_fmu(&work.join(case.model), compiled, target, case.model);
    let archive = importer.join(fmu.archive.file_name().unwrap());
    fs::copy(&fmu.archive, &archive).expect("copy source FMU for the importer");
    let fmu = BuiltFmu { archive, ..fmu };
    validate_source_package(&fmu, standard);
    fmu
}

#[test]
fn packaged_fmi_when_clauses_on_state_relations_match_the_simulation() {
    assert_cases_agree(&[Case {
        model: "WhenRelation",
        variables: &["x", "n"],
        stop: 1.0,
        interval: 0.2,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// A relation on time and a `when` on time are time events: Model Exchange
/// announces the instant as `nextEventTime`, and a Co-Simulation step ends at
/// it, so the discontinuity falls on a step boundary (FMI 2.0.4 section 3.2.2,
/// FMI 3.0 event mode).
#[test]
fn packaged_fmi_time_events_are_announced_and_stepped_to() {
    assert_cases_agree(&[
        Case {
            model: "RelationOnTime",
            variables: &["y"],
            stop: 1.0,
            interval: 0.25,
            input: &[],
            reference: Reference::Simulation,
        },
        Case {
            model: "WhenTime",
            variables: &["n"],
            stop: 1.0,
            interval: 0.2,
            input: &[],
            reference: Reference::Simulation,
        },
    ]);
}

/// A periodic clock is a stream of time events: the tick at the start instant
/// is the first event after initialization, and each later tick advances the
/// counter once, alone and beside state events.
#[test]
fn packaged_fmi_sample_clocks_tick_like_the_simulation() {
    assert_cases_agree(&[
        Case {
            model: "WhenSample",
            variables: &["n"],
            stop: 1.0,
            interval: 0.25,
            input: &[],
            reference: Reference::Simulation,
        },
        Case {
            model: "SampleAndStateEvents",
            variables: &["x", "held", "ticks", "crossings"],
            stop: 1.0,
            interval: 0.2,
            input: &[],
            reference: Reference::Simulation,
        },
    ]);
}

/// A discrete variable defined by a continuous-time expression is recomputed
/// when the importer reads it (SPEC_0022 EXPR-012), with no event in between.
#[test]
fn packaged_fmi_discrete_equations_over_states_are_observed_at_each_read() {
    assert_cases_agree(&[Case {
        model: "DiscreteFromState",
        variables: &["x", "b"],
        stop: 1.0,
        interval: 0.2,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// The input steps from -1 to 2 at t = 0.5, and `y` is the input when positive.
fn input_and_relation(time: f64) -> Point {
    let u = if time >= 0.5 { 2.0 } else { -1.0 };
    vec![u, u.max(0.0)]
}

#[test]
fn packaged_fmi_relations_on_inputs_follow_the_importer_supplied_signal() {
    assert_cases_agree(&[Case {
        model: "RelationOnInput",
        variables: &["u", "y"],
        stop: 1.0,
        interval: 0.25,
        input: &[(0.0, -1.0), (0.5, -1.0), (0.5, 2.0), (1.0, 2.0)],
        reference: Reference::ClosedForm {
            at: input_and_relation,
            held: input_and_relation,
        },
    }]);
}

/// A coincident state event and time event are one event iteration (MLS
/// section 8.5): the state crossing `x >= 0.5` and the time event at 0.5 both
/// fire at the instant, in every interface, though a Co-Simulation substep
/// integrator reaches the instant with `x` a rounding short of 0.5.
#[test]
fn packaged_fmi_coincident_state_and_time_events_share_one_iteration() {
    assert_cases_agree(&[
        Case {
            model: "CoincidentStateAndTimeEvents",
            variables: &["x", "n", "m", "s"],
            stop: 1.0,
            interval: 0.25,
            input: &[],
            reference: Reference::Simulation,
        },
        Case {
            model: "RootJustBeforeTimeEvent",
            variables: &["n", "m"],
            stop: 1.0,
            interval: 0.25,
            input: &[],
            reference: Reference::Simulation,
        },
        Case {
            model: "CoincidentStateAndTimeEvents",
            variables: &["n", "m", "s"],
            stop: 1.0,
            interval: 0.3,
            input: &[],
            reference: Reference::Simulation,
        },
    ]);
}

/// `initial()` is true at the initial event only (MLS §8.6): a `when
/// initial()` body runs there, a `when` list fires once for it, and an
/// equation that reads it outside a `when` holds its later value from the
/// start of the transient analysis on.
#[test]
fn packaged_fmi_authored_initial_holds_at_the_initial_event_only() {
    let case = |model, variables| Case {
        model,
        variables,
        stop: 1.0,
        interval: 0.2,
        input: &[],
        reference: Reference::Simulation,
    };
    assert_cases_agree(&[
        case("WhenInitial", &["x", "x0"]),
        case("InitialInWhenList", &["x", "held"]),
        case("InitialOutsideWhen", &["x", "k", "n"]),
    ]);
}

/// A discrete equation outside a `when` that reads `pre()` (`edge(b)`, a
/// latch on its own `pre`) reads the event entry in the first pass of an
/// event iteration and the pass before it after that, as every row does.
#[test]
fn packaged_fmi_discrete_rows_reading_pre_match_the_simulation() {
    assert_cases_agree(&[Case {
        model: "EdgeOutsideWhen",
        variables: &["x", "on", "n"],
        stop: 1.0,
        interval: 0.2,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// A discrete equation over a whole array (an array equation, a `for` over
/// every element) runs as one scalar row per element in the generated C, as
/// the simulation's scalar adapter runs it.
#[test]
fn packaged_fmi_whole_array_discrete_equations_match_the_simulation() {
    assert_cases_agree(&[Case {
        model: "ArrayLatch",
        variables: &[
            "x", "held[1]", "held[2]", "held[3]", "seen[1]", "seen[2]", "seen[3]",
        ],
        stop: 1.0,
        interval: 0.2,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// A clocked producer that reads another's value of the same tick through an
/// alias sees this tick's value, as the ordered schedule of the simulation
/// gives it.
#[test]
fn packaged_fmi_same_tick_reads_through_an_alias_match_the_simulation() {
    assert_cases_agree(&[Case {
        model: "SameTickAlias",
        variables: &["a", "alias", "b"],
        stop: 1.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// A time event whose instant each event moves (`time >= entered + wait`) is
/// announced as `nextEventTime` and ends a Co-Simulation step, as a static
/// instant is.
#[test]
fn packaged_fmi_dynamic_time_events_match_the_simulation() {
    assert_cases_agree(&[Case {
        model: "DynamicDeadline",
        variables: &["entered", "n"],
        stop: 1.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// A model with `homotopy` starts on the root the path from the simplified
/// system reaches, as the simulation does.
#[test]
fn packaged_fmi_homotopy_initialization_matches_the_simulation() {
    assert_cases_agree(&[Case {
        model: "HomotopyRoot",
        variables: &["x", "s"],
        stop: 1.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// `delay(x, T)` (MLS §3.7.2.1) reads the source's accepted history: a
/// ramp's delayed state follows it, and the step its input takes at a time
/// event arrives T later, at 0.75, as a time event of its own. Every
/// solution is piecewise linear, so the integrators reproduce it, and the
/// ramp starts exactly at 0.45 only where the steps to that time event read
/// its left limit.
#[test]
fn packaged_fmi_delays_match_the_simulation() {
    assert_cases_agree(&[Case {
        model: "DelayedRamp",
        variables: &["x", "xd", "ud", "z"],
        stop: 2.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// A jump `delay(u, 1)` transports arrives at t = 2, the instant a `when` on
/// time fires, static or dynamic (`time >= due`): the `when` reads the jump's
/// right side, `m = 1`. The event is observed at its right limit, which starts
/// again from the event's entry, captured before the jump was crossed; it read
/// the left side there, `m = 0`, while `d` was already 1.
#[test]
fn packaged_fmi_a_delayed_jump_arriving_at_a_time_event_is_read_on_its_right_side() {
    let case = |model, variables| Case {
        model,
        variables,
        stop: 3.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    };
    assert_cases_agree(&[
        case("DelayArrivesAtTimeEvent", &["d", "m"]),
        case("DelayArrivesAtDynamicEvent", &["d", "m"]),
    ]);
}

/// SPEC_0022 EXPR-027: `delay(u, d)` is `u(time.start)` up to `time.start +
/// d`, the solution of the initialization problem, `when initial()` included.
/// A clock ticking at the start instant changes `u` in the first event
/// iteration of the transient analysis: a jump at `time.start` the delay
/// transports to `time.start + d`, where the `integer` of the delayed value
/// switches too. The models of `suite_core/delay_event_jumps.rs`, and one
/// whose `when initial()` source holds from the start beside a ticking one.
/// The history started from the initial event's settled values, so the tick's
/// change reached the delay at once and the `integer` of it never switched.
#[test]
fn packaged_fmi_a_start_tick_jump_reaches_a_delay_one_delay_later() {
    let case = |model, variables| Case {
        model,
        variables,
        stop: 0.5,
        interval: 0.05,
        input: &[],
        reference: Reference::Simulation,
    };
    assert_cases_agree(&[
        case("DelayStartTick", &["d", "y"]),
        case("DelayStartTickWithState", &["d", "y"]),
        case("DelayInitialAndTick", &["d", "f"]),
    ]);
}

/// `delay(u, 1, 1000)` of `u = time^2` reads its history at the delay time in
/// effect, 1 s: accepted points are kept delayTime / 256 apart, not delayMax /
/// 256. They were kept 3.9 s apart, so within the run the history held its
/// first point alone and every read interpolated toward the current value:
/// d(3) = 6 for 4.
#[test]
fn packaged_fmi_a_delay_keeps_its_history_at_the_delay_time_not_delay_max() {
    assert_cases_agree(&[Case {
        model: "DelayWideMax",
        variables: &["u", "d"],
        stop: 3.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// A Co-Simulation step's substeps can sum to a rounding short of its end
/// (ten of 1 ms from 9.24 reached 9.2499999999999947). The delay's history then
/// held a point there, beside the next step's jump recorded at the step's end,
/// and its cubic read spanned the two, 5e-15 apart: 1e11 for a jump of 4, and a
/// lag behind the delay ran to 3e8 (fabelica's laboratory rig as an FMU). A
/// square wave of 0 and 10 jumping at communication points, through a switch
/// (`if u > 5 then u else 0`: its event records the jump's two sides, the left
/// one at the new input, 0 where it fell) under `delay(s, 0.001)`, whose bound
/// makes ten substeps a step: the lag behind it stays within 0 and 10, and the
/// delay reads its input.
#[test]
fn packaged_fmi_a_delay_read_never_spans_a_jump_a_rounding_away() {
    if !conformance_prerequisites_are_available() {
        return;
    }
    assert_pinned_fmpy();
    let standards = standard_roots();
    let work = tempdir().expect("delay jump FMI work directory");
    let driver = work.path().join("events.py");
    fs::write(&driver, DRIVER).expect("write the FMPy event driver");
    let square: Vec<(f64, f64)> = (0..40)
        .flat_map(|k| {
            let (at, level) = (k as f64 * 0.05, if k % 2 == 0 { 0.0 } else { 10.0 });
            [(at, level), (at + 0.05, level)]
        })
        .collect();
    let case = Case {
        model: "DelayLagSquare",
        variables: &["u", "d", "x"],
        stop: 2.0,
        interval: 0.01,
        input: Box::leak(square.into_boxed_slice()),
        reference: Reference::Simulation,
    };
    let compiled = rumoca::Compiler::new()
        .model(case.model)
        .compile_str(SOURCE, "Events.mo")
        .expect("compile DelayLagSquare");
    for (target, standard) in [("fmi2", &standards.0), ("fmi3", &standards.1)] {
        let importer = tempdir().expect("create FMI importer work directory");
        let fmu = imported_fmu(work.path(), importer.path(), &compiled, &case, target, standard);
        let [_, co_simulation] = fmu_rows(&driver, &fmu.archive, &case);
        for (time, row) in &co_simulation {
            let (d, x) = (row[1], row[2]);
            assert!((-1.0e-9..=10.0 + 1.0e-9).contains(&x), "{target} CoSimulation x at t = {time}: {x}");
            // (the input 1 ms before: the level of the 50 ms it falls in)
            let level = if ((time - 0.001).max(0.0) / 0.05).floor() as i64 % 2 == 0 { 0.0 } else { 10.0 };
            assert!((d - level).abs() <= 1.0e-9 || (time - 0.001).rem_euclid(0.05) < 1.0e-6, "{target} CoSimulation d at t = {time}: {d}, not {level}");
        }
    }
}

/// A delay keeps at most 1024 history points within its delayMax, and every
/// event records two (its left and right limit). A clock ticking every 0.5 ms
/// under `delay(x, 1)` needs about 4000: the run fails with an error instead
/// of dropping points a later read still needs (it dropped the oldest and read
/// d(4) = 3.7445 for 3).
#[test]
fn packaged_fmi_a_delay_history_past_its_capacity_fails_instead_of_dropping_points() {
    if !conformance_prerequisites_are_available() {
        return;
    }
    assert_pinned_fmpy();
    let standards = standard_roots();
    let work = tempdir().expect("delay history FMI work directory");
    let driver = work.path().join("events.py");
    fs::write(&driver, DRIVER).expect("write the FMPy event driver");
    let case = Case {
        model: "DelayDense",
        variables: &["x", "d"],
        stop: 2.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    };
    let compiled = rumoca::Compiler::new()
        .model(case.model)
        .compile_str(SOURCE, "Events.mo")
        .unwrap_or_else(|error| panic!("compile {}: {error:?}", case.model));
    for (target, standard) in [("fmi2", &standards.0), ("fmi3", &standards.1)] {
        let importer = tempdir().expect("create FMI importer work directory");
        let fmu = imported_fmu(
            work.path(),
            importer.path(),
            &compiled,
            &case,
            target,
            standard,
        );
        let output = fmu_driver(&driver, &fmu.archive, &case)
            .output()
            .expect("run the FMPy delay driver");
        let log = format!(
            "{}{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
        assert!(
            !output.status.success() && log.contains("more than 1024 history points"),
            "{target}: a delay history past its capacity fails the run:\n{log}"
        );
    }
}

/// MLS §8.6 starts of discretes: `pre(on) = true`, a discrete a sampled `when`
/// owns, `pre(n) = n0`, and an initial algorithm that reads time, each holding
/// until that discrete's own event; and a discrete equation that reads a
/// delayed value while initializing, where `delay(x, 1) = x` (§3.7.2).
#[test]
fn packaged_fmi_discrete_starts_match_the_simulation() {
    let case = |model, variables| Case {
        model,
        variables,
        stop: 3.0,
        interval: 0.1,
        input: &[],
        reference: Reference::Simulation,
    };
    assert_cases_agree(&[
        case("DiscreteStarts", &["x", "o", "p", "c", "w"]),
        case("DelayedSwitch", &["x", "u", "o"]),
    ]);
}

/// MLS §8.6 mixed initialization: the projected `pv0` reads the switch `on`
/// through `pv`, and `on` reads `pv0`. Held at its start (false) the
/// projection gives `pv0 = 10` (`p0` publishes it); alternated with the switch to their fixed
/// point it gives `pv0 = 15`, as the simulation does.
#[test]
fn packaged_fmi_initialization_iterates_held_discretes_like_the_simulation() {
    assert_cases_agree(&[Case {
        model: "HeldInit",
        variables: &["x", "o", "p0"],
        stop: 4.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// An if-equation branch that calls a checked function lowers to a lazy
/// conditional, so its unknown `p` is read inside the arm alone. Its Newton
/// needs the arm's derivative: a zero one leaves `p` at its start and the
/// initialization fails.
#[test]
fn packaged_fmi_unknowns_read_inside_a_conditional_arm_are_solved() {
    assert_cases_agree(&[Case {
        model: "BranchJacobian",
        variables: &["level", "p"],
        stop: 3.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// MLS 3.7 §12.9: the cataloged foreign bodies, MSL `ModelicaRandom.c`'s
/// xorshift generators and its impure xorshift1024* stream, run in the FMU's
/// own C and draw what the simulation draws, in a parameter binding and at
/// events alike (C `int` states at both ends of their range included).
#[test]
fn packaged_fmi_draws_the_cataloged_random_generators_like_the_simulation() {
    assert_cases_agree(&[
        Case {
            model: "Xorshift",
            variables: &["r64", "r128", "r1024", "q"],
            stop: 3.0,
            interval: 0.25,
            input: &[],
            reference: Reference::Simulation,
        },
        Case {
            model: "ImpureStream",
            variables: &["r"],
            stop: 2.0,
            interval: 0.25,
            input: &[],
            reference: Reference::Simulation,
        },
    ]);
}

/// `d = y` with `y` about `0.4 d` closes a loop through the discrete. Its
/// iteration contracts by 0.4 a pass and still moves each last bit when the
/// fixed-point cap ends it, as the simulation's own does; the coupled Newton
/// solve both recover with takes the point, its residual within the
/// tolerance, at the initial event and at the time event alike.
#[test]
fn packaged_fmi_event_iterations_stopped_within_the_tolerance_match_the_simulation() {
    assert_cases_agree(&[Case {
        model: "SlowSettle",
        variables: &["d", "y"],
        stop: 1.0,
        interval: 0.25,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// `x` settling from 1 to 0.2 through a function that asserts `x > 0`. A
/// first substep over the whole scan interval (a second, of a stop time of 8)
/// would take its first trial stage to `x = -0.28`; the Co-Simulation
/// integrator starts with a step that moves the state by about a hundredth of
/// itself, as an adaptive solver does, so its stages stay inside the
/// function's range. (Sampled where `x` has settled: FMPy's own Model
/// Exchange tolerance is looser than the comparison's.)
#[test]
fn packaged_fmi_co_simulation_starts_with_a_step_inside_a_function_range() {
    assert_cases_agree(&[Case {
        model: "StartingStep",
        variables: &["x"],
        stop: 8.0,
        interval: 2.0,
        input: &[],
        reference: Reference::Simulation,
    }]);
}

/// An assertion whose predicate reads time or a state is admitted through the
/// scalar event profile: it holds while the predicate does, and fails with the
/// simulation's own error once it stops holding.
#[test]
fn packaged_fmi_assertions_on_time_and_states_hold_and_fail_like_the_simulation() {
    let held = |model| Case {
        model,
        variables: &["x"],
        stop: 0.4,
        interval: 0.1,
        input: &[],
        reference: Reference::Simulation,
    };
    assert_cases_agree(&[held("AssertOnTime"), held("AssertOnState")]);
    if !conformance_prerequisites_are_available() {
        return;
    }
    assert_pinned_fmpy();
    let work = tempdir().expect("assertion FMI work directory");
    let driver = work.path().join("events.py");
    fs::write(&driver, DRIVER).expect("write the FMPy event driver");
    for model in ["AssertOnTime", "AssertOnState"] {
        let case = Case {
            stop: 1.0,
            interval: 0.25,
            ..held(model)
        };
        let compiled = rumoca::Compiler::new()
            .model(model)
            .compile_str(SOURCE, "Events.mo")
            .unwrap_or_else(|error| panic!("compile {model}: {error:?}"));
        let simulation = rumoca_sim::simulate_dae_with_diagnostics(
            &compiled.dae,
            &rumoca_sim::SimOptions {
                t_end: case.stop,
                dt: Some(case.interval),
                ..rumoca_sim::SimOptions::default()
            },
        );
        assert!(
            simulation.is_err(),
            "{model}: the simulation fails its assertion"
        );
        for target in ["fmi2", "fmi3"] {
            let fmu = build_named_fmu(&work.path().join(model), &compiled, target, model);
            let output = fmu_driver(&driver, &fmu.archive, &case)
                .output()
                .expect("run the FMPy assertion driver");
            assert!(
                !output.status.success(),
                "{model} {target}: the FMU fails the assertion the simulation fails"
            );
        }
    }
}
