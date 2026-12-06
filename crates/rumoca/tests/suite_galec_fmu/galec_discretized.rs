//! A continuous-time model discretized for the GALEC targets (Compiler::compile_str_discretized).
use rumoca::{Compiler, render_target_files};

const MODEL: &str = r#"
model Plant "a lag, a PI, an event, a start, the time"
  input Real w;
  input Real y;
  output Real u;
  output Boolean alarm;
  output Integer trips(start = 0);
  parameter Real T = 2;
  parameter Real k = 3;
  parameter Real x0 = 1;
  Real lag;
  Real integral(start = 0);
  Real seen;
  discrete Real t0(start = 0);
  output Boolean h "a hysteresis, as the MSL's";
  parameter Boolean h0 = true;
  Real ramp "from its input at the start";
  output Real late "the input 0.3 s ago";
initial equation
  ramp = w;
  lag = x0;
  pre(h) = h0;
equation
  der(lag) = (y - lag)/T;
  der(integral) = w - lag;
  u = k*(w - lag) + integral;
  alarm = lag > 5 or time > 7;
  when alarm then
    trips = pre(trips) + 1;
  end when;
  when {initial(), edge(alarm)} then
    t0 = time;
  end when;
  seen = if initial() then 0 else 1;
  h = not pre(h) and y > 6 or pre(h) and y >= 4;
  der(ramp) = 0.5;
  late = delay(w, 0.3);
end Plant;
"#;

#[test]
fn a_continuous_model_discretized_goes_through_the_galec_targets() {
    let c = Compiler::new().model("Plant").compile_str_discretized(MODEL, "plant.mo", 0.1).unwrap_or_else(|e| panic!("{e}"));
    for target in ["galec", "embedded-c-galec"] {
        let files = render_target_files(&c, "Plant", target, None).unwrap_or_else(|e| panic!("{target}: {e:#}"));
        assert!(!files.is_empty(), "{target}");
        if target == "galec" {
            let alg = &files.iter().find(|f| f.path.ends_with(".alg")).unwrap().content;
            if std::env::var_os("SHOW_ALG").is_some() {
                println!("{alg}");
            }
            // (each state one Euler step from its value at the tick's start; its start of parameters
            // from its initial equation; the events as rises since the last tick; time 0 at the first)
            for want in [
                "self.lag := self.'previous(lag)' + (0.1 * ((self.y - self.'previous(lag)') / self.T));",
                "self.integral := self.'previous(integral)' + (0.1 * (self.w - self.'previous(lag)'));",
                "self.lag := 1.0;",
                "self.'time.ticks' := -1;",
                "self.'time.ticks' := self.'previous(time.ticks)' + 1;",
                ":= self.'previous(trips)' + 1;",
                "self.'pre.when' := self.alarm;",
                "self.'pre.of.h' := true;",
                "self.'pre.of.h' := self.h;",
                "self.'pre.delayed' := ",
                "self.'pre.delay3'",
                "self.late := self.'pre.delayed';",
            ] {
                assert!(alg.contains(want), "{want}\n{alg}");
            }
        }
    }
}

/// A binding of what varies is an equation too: read at the tick, its time the tick's (no time
/// event, which GALEC refuses) and a state its value at the tick's start.
#[test]
fn a_binding_over_time_or_a_state_is_read_at_the_tick() {
    const BOUND: &str = r#"
model Bound
  input Real y;
  output Boolean after = time > 1 "on from the first tick past 1 s";
  output Real twice = 2*lag;
  Real lag(start = 0);
equation
  der(lag) = y - lag;
end Bound;
"#;
    let c = Compiler::new().model("Bound").compile_str_discretized(BOUND, "bound.mo", 0.1).unwrap_or_else(|e| panic!("{e}"));
    let files = render_target_files(&c, "Bound", "galec", None).unwrap_or_else(|e| panic!("{e:#}"));
    let alg = &files.iter().find(|f| f.path.ends_with(".alg")).unwrap().content;
    if std::env::var_os("SHOW_ALG").is_some() {
        println!("{alg}");
    }
    for want in ["self.after := (real(self.'time.ticks') * 0.1) > real(1);", "self.twice := real(2) * self.'previous(lag)';"] {
        assert!(alg.contains(want), "{want}\n{alg}");
    }
}

/// A String parameter or constant has no GALEC type: left out of the projection (a text a tool keeps
/// beside the code), not a reason to refuse the model; one an equation reads is still refused.
#[test]
fn a_string_parameter_is_left_out_of_the_galec_targets() {
    let texts = r#"
model Texts
  block B
    parameter String Label = "a valve" "its text";
    parameter String Answers[2] = {"Yes", "No"};
    constant String Unit = "%";
    input Real u;
    output Real y;
  equation
    y = 2*u;
  end B;
  B b(Label = "the feed valve");
  input Real u;
  output Real y;
  Real x(start = 0) "a lag: the clock the discretization gives";
equation
  der(x) = u - x;
  b.u = u;
  y = b.y + x;
end Texts;
"#;
    let c = Compiler::new().model("Texts").compile_str_discretized(texts, "texts.mo", 0.1).unwrap_or_else(|e| panic!("{e}"));
    for target in ["galec", "embedded-c-galec"] {
        let files = render_target_files(&c, "Texts", target, None).unwrap_or_else(|e| panic!("{target}: {e:#}"));
        // (the code itself: the C's tool files, its .clang-format, say other things)
        let all: String = files.iter().filter(|f| [".alg", ".c", ".h"].iter().any(|e| f.path.ends_with(e))).map(|f| f.content.as_str()).collect();
        assert!(!all.contains("Label") && !all.contains("Answers") && (target != "galec" || all.contains("'b.y' := real(2) * 'b.u'")), "{target}:\n{all}");
    }
    let read = texts.replace("y = 2*u;", "y = if Label == \"a valve\" then u else 2*u;");
    let c = Compiler::new().model("Texts").compile_str_discretized(&read, "texts.mo", 0.1);
    assert!(c.is_err() || render_target_files(&c.unwrap(), "Texts", "galec", None).is_err(), "a String an equation reads");
}
