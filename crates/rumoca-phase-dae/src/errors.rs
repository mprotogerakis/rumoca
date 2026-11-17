//! Typed, provenance-bearing failures for Flat-to-DAE construction.

use miette::Diagnostic;
use rumoca_core::{
    BoxedResult, Diagnostic as CommonDiagnostic, Label, PhaseError, Span,
    miette_phase_error_to_diagnostic,
};
use rumoca_ir_dae as dae;
use thiserror::Error;

use crate::balance::{BalanceBreakdown, BalanceDetail, BalanceLeftover};

pub type ToDaeResult<T> = BoxedResult<T, ToDaeError>;

#[derive(Debug, Clone, Error, Diagnostic)]
pub enum ToDaeError {
    #[error(
        "unbalanced model: {equations} equations, {unknowns} unknowns (balance = {balance}); {detail}{leftover}"
    )]
    #[diagnostic(
        code(rumoca::todae::ED001),
        help("MLS §4.9 requires a balanced non-partial model; breakdown: {detail}")
    )]
    Unbalanced {
        equations: usize,
        unknowns: usize,
        balance: i64,
        detail: BalanceBreakdown,
        /// What a maximum matching leaves over, named; empty when not computed.
        leftover: Box<BalanceLeftover>,
    },

    #[error("internal ToDAE error: {detail}")]
    #[diagnostic(code(rumoca::todae::ED003))]
    Internal { detail: String },

    #[error("reinit() can only be applied to state variables: {name} is not a state")]
    #[diagnostic(
        code(rumoca::todae::ED004),
        help("MLS §8.3.6 requires the first reinit argument to have a constructor-proven StateId")
    )]
    ReinitNonState {
        name: String,
        #[label("reinit applied to non-state variable here")]
        span: Span,
    },

    #[error("`{name}` is an input of the simulated model, but the model defines it")]
    #[diagnostic(
        code(rumoca::todae::ED025),
        help(
            "an input of the simulated model receives its value from outside the model, so no equation or assignment of the model may define it; bind it where the model is used, or declare it without `input` (a redeclaration keeps the original declaration's `input`)"
        )
    )]
    InputDefinedByModel {
        name: String,
        #[label("defines the input here")]
        span: Span,
    },

    #[error("Flat semantic owner is missing source provenance: {owner}")]
    #[diagnostic(
        code(rumoca::todae::ED007),
        help(
            "every declaration, expression, subscript, and semantic owner must retain a source-backed span"
        )
    )]
    MissingProvenance { owner: String },

    #[error("Flat semantic identity is missing: {identity}")]
    #[diagnostic(
        code(rumoca::todae::ED021),
        help("Flat IR must carry exact predefined identities across its phase boundary")
    )]
    MissingSemanticIdentity { identity: String },

    #[error("invalid Appendix B discrete solved form: {detail}")]
    #[diagnostic(
        code(rumoca::todae::ED010),
        help(
            "discrete-valued equations must be explicit assignments with an acyclic current-value dependency order"
        )
    )]
    DiscreteSolvedFormViolation {
        detail: String,
        #[label("invalid discrete solved-form equation")]
        span: Span,
    },

    #[error("unresolved Flat reference `{name}`")]
    #[diagnostic(
        code(rumoca::todae::ED008),
        help("Flat IR must carry a declared, fully resolved coordinate identity")
    )]
    UnresolvedReference {
        name: String,
        #[label("undefined reference used here")]
        span: Span,
    },

    #[error("unsupported {section} algorithm in canonical DAE: {origin}")]
    #[diagnostic(
        code(rumoca::todae::ED013),
        help(
            "the statement must be lowered to a supported declarative owner before DAE construction"
        )
    )]
    UnsupportedAlgorithm {
        section: String,
        origin: String,
        #[label("unsupported algorithm owner")]
        span: Span,
    },

    #[error("unsupported runtime operator `{operator}`: {detail}")]
    #[diagnostic(
        code(rumoca::todae::ED018),
        help("Rumoca rejects runtime semantics that are not represented by a checked DAE owner")
    )]
    UnsupportedRuntimeOperator {
        operator: String,
        detail: String,
        #[label("unsupported runtime operator")]
        span: Span,
    },

    #[error("unresolved clock schedule for `{owner}`: {detail}")]
    #[diagnostic(
        code(rumoca::todae::ED009),
        help(
            "SPEC_0022 §4.16.1: a Clock coordinate must resolve to a static schedule through `Clock(period)`, `Clock(intervalCounter, resolution)`, an alias, or a sub/super/shift/back-sample composition of one"
        )
    )]
    UnresolvedClockSchedule {
        owner: String,
        detail: String,
        #[label("clock constructor without a static schedule")]
        span: Span,
    },

    #[error("unsupported Flat semantic owner `{feature}`: {detail}")]
    #[diagnostic(
        code(rumoca::todae::ED019),
        help(
            "this construct is rejected before simulation until its checked DAE representation is implemented"
        )
    )]
    UnsupportedFlatSemantics {
        feature: String,
        detail: String,
        #[label("unsupported semantic owner")]
        span: Span,
    },

    #[error("function value is used or returned uninitialized: {detail}")]
    #[diagnostic(
        code(rumoca::todae::ED022),
        help(
            "MLS 3.7 §12.4.4: it is an error to use or return an uninitialized variable; assign the value or give its type a default"
        )
    )]
    UninitializedFunctionValue {
        detail: String,
        #[label("never assigned and without a default")]
        span: Span,
    },

    #[error("discrete-valued definition is not a discrete-time expression: {detail}")]
    #[diagnostic(
        code(rumoca::todae::ED023),
        help(
            "MLS 3.7 §3.8.5: a Boolean, Integer, String, or enumeration variable changes only at events; define it from relations, pre(), sample(), or other discrete-time expressions, or inside a when-clause"
        )
    )]
    ContinuousDiscreteDefinition {
        detail: String,
        #[label("continuous-time definition of a discrete-valued variable")]
        span: Span,
    },

    #[error("declared discrete Real `{name}` has no when-clause owner")]
    #[diagnostic(
        code(rumoca::todae::ED024),
        help("MLS 3.7 §4.5.3: assign a declared discrete Real in a when-clause")
    )]
    DiscreteRealWithoutWhen {
        name: String,
        #[label("discrete Real declared without a when owner")]
        span: Span,
    },

    #[error("canonical DAE construction rejected an invalid operation: {source}")]
    #[diagnostic(
        code(rumoca::todae::ED020),
        help("the checked DAE constructor rejected this operation at its semantic owner")
    )]
    Construction {
        source: dae::DaeConstructionError,
        #[label("invalid DAE operation")]
        span: Span,
    },

    /// A construction check that the earlier phases are meant to make
    /// impossible (see `invariant_kind`), so a failure is a defect in rumoca,
    /// or, for a shape or type check, possibly an ill-formed expression those
    /// phases let through. Named by the model part construction was building.
    #[error("{}", invariant_message(.source, .building))]
    #[diagnostic(
        code(rumoca::todae::ED020),
        help("the checked DAE constructor rejected this operation at its semantic owner")
    )]
    ConstructionInvariant {
        source: dae::DaeConstructionError,
        #[label("invalid DAE operation")]
        span: Span,
        /// The flat variable, equation, or function specialization construction
        /// was building, named, with its source span; `None` when unknown.
        building: Option<Box<(String, Span)>>,
    },
}

/// Who is at fault when a construction check fails: `Some(true)` for checks of the
/// constructor's own bookkeeping (identities, scopes, certificates, owners),
/// which fail only when rumoca is wrong; `Some(false)` for shape and type
/// checks, which also reject ill-formed source expressions; `None` for checks
/// that refuse the model itself or a feature rumoca does not support.
fn invariant_kind(source: &dae::DaeConstructionError) -> Option<bool> {
    use dae::DaeConstructionError as E;
    match source {
        E::InvalidArity { .. }
        | E::UnknownId { .. }
        | E::CapacityExceeded { .. }
        | E::InvalidBinderScope { .. }
        | E::InvalidFunctionScope { .. }
        | E::InvalidModelActivationScope { .. }
        | E::MissingFunctionCallCertificate { .. }
        | E::MissingHistoryOperatorCertificate { .. }
        | E::InvalidCallProjectionOwner { .. }
        | E::DuplicateRuntimeQuotientOwner { .. }
        | E::InvalidQuotientReplayStage { .. }
        | E::UnconsumedQuotientReplay { .. }
        | E::InvalidVariableRole { .. }
        | E::InvalidDiscreteTopologyPlan { .. }
        | E::InvalidDiscreteElementSelection { .. }
        | E::InvalidDiscreteTargetOrder { .. }
        | E::InvalidEffectiveTypeId { .. }
        | E::ConflictingEffectiveType { .. }
        | E::MissingProvenance { .. }
        | E::UnknownSource { .. }
        | E::InvalidSourceRange { .. }
        | E::DuplicateTopology { .. }
        | E::MissingPredefinedString { .. }
        | E::ConflictingPredefinedString { .. }
        | E::InvalidRecursiveFunctionGroup { .. }
        | E::InvalidFunctionDependency { .. }
        | E::MissingClockDomainOwner { .. } => Some(true),
        E::ShapeMismatch { .. }
        | E::TypeMismatch { .. }
        | E::ExpectedScalar { .. }
        | E::ExpectedNumeric { .. }
        | E::ExpectedPrimitiveRelation { .. }
        | E::InvalidSubscript { .. } => Some(false),
        _ => None,
    }
}

fn invariant_message(
    source: &dae::DaeConstructionError,
    building: &Option<Box<(String, Span)>>,
) -> String {
    let internal = invariant_kind(source) == Some(true);
    let mut message = format!(
        "{}canonical DAE construction rejected an invalid operation: {source}",
        if internal {
            "internal compiler error: "
        } else {
            ""
        }
    );
    if let Some(owner) = building {
        message.push_str(&format!(" while building {}", owner.0));
    }
    message.push_str(if internal {
        "; this is a defect in rumoca, not in your model"
    } else {
        "; if the marked expression is valid Modelica, this is an internal compiler error \
         (a defect in rumoca, not in your model)"
    });
    message
}

impl ToDaeError {
    pub fn unbalanced_from_detail(detail: BalanceDetail) -> Self {
        let (equations, unknowns) = detail.equations_unknowns();
        let balance = detail.balance();
        Self::Unbalanced {
            equations,
            unknowns,
            balance,
            detail: detail.into(),
            leftover: Box::default(),
        }
    }

    /// Name what the model's maximum matching leaves over (ED001).
    #[must_use]
    pub fn with_balance_leftover(mut self, named: BalanceLeftover) -> Self {
        if let Self::Unbalanced { leftover, .. } = &mut self {
            **leftover = named;
        }
        self
    }

    /// Name the model part DAE construction was building when it failed.
    #[must_use]
    pub fn while_building(mut self, owner: Option<(String, Span)>) -> Self {
        match &mut self {
            Self::ConstructionInvariant { building, .. } => *building = owner.map(Box::new),
            Self::Internal { detail } => {
                if let Some((owner, _)) = owner {
                    detail.push_str(&format!(" while building {owner}"));
                }
            }
            _ => {}
        }
        self
    }

    pub fn balance_detail(&self) -> Option<&BalanceDetail> {
        match self {
            Self::Unbalanced { detail, .. } => Some(detail),
            _ => None,
        }
    }

    pub fn internal(detail: impl Into<String>) -> Self {
        Self::Internal {
            detail: detail.into(),
        }
    }

    pub fn unresolved_reference(name: impl Into<String>, span: Span) -> Self {
        Self::UnresolvedReference {
            name: name.into(),
            span,
        }
    }

    pub fn input_defined_by_model(name: impl Into<String>, span: Span) -> Self {
        Self::InputDefinedByModel {
            name: name.into(),
            span,
        }
    }

    pub fn reinit_non_state(name: impl Into<String>, span: Span) -> Self {
        Self::ReinitNonState {
            name: name.into(),
            span,
        }
    }

    pub fn discrete_solved_form_violation(detail: impl Into<String>, span: Span) -> Self {
        Self::DiscreteSolvedFormViolation {
            detail: detail.into(),
            span,
        }
    }

    pub fn unsupported_algorithm(
        section: impl Into<String>,
        origin: impl Into<String>,
        span: Span,
    ) -> Self {
        Self::UnsupportedAlgorithm {
            section: section.into(),
            origin: origin.into(),
            span,
        }
    }

    pub fn unsupported_runtime_operator(
        operator: impl Into<String>,
        detail: impl Into<String>,
        span: Span,
    ) -> Self {
        Self::UnsupportedRuntimeOperator {
            operator: operator.into(),
            detail: detail.into(),
            span,
        }
    }

    pub fn unsupported_flat(
        feature: impl Into<String>,
        detail: impl Into<String>,
        span: Span,
    ) -> Self {
        Self::UnsupportedFlatSemantics {
            feature: feature.into(),
            detail: detail.into(),
            span,
        }
    }

    /// Name the function whose body raised this refusal, unless its detail
    /// already does (SPEC_0008: every refusal carries its provenance).
    #[must_use]
    pub fn within_function(self, function: &str) -> Self {
        match self {
            Self::UnsupportedFlatSemantics {
                feature,
                detail,
                span,
            } if !detail.contains(function) => Self::UnsupportedFlatSemantics {
                feature,
                detail: format!("in function `{function}`: {detail}"),
                span,
            },
            other => other,
        }
    }

    /// SPEC_0022 §4.16.1 attributes every clock coordinate that reaches DAE
    /// construction without a static schedule to its own code, `ED009`, so the
    /// clock constructor stays the first owner of the failure instead of the
    /// generic unsupported-semantics bucket.
    pub fn unresolved_clock_schedule(
        owner: impl Into<String>,
        detail: impl Into<String>,
        span: Span,
    ) -> Self {
        Self::UnresolvedClockSchedule {
            owner: owner.into(),
            detail: detail.into(),
            span,
        }
    }

    pub fn source_span(&self) -> Option<Span> {
        self.diagnostic_source_spans().first().copied()
    }

    fn diagnostic_source_spans(&self) -> &[Span] {
        match self {
            Self::UnresolvedReference { span, .. }
            | Self::ReinitNonState { span, .. }
            | Self::InputDefinedByModel { span, .. }
            | Self::DiscreteSolvedFormViolation { span, .. }
            | Self::UnsupportedAlgorithm { span, .. }
            | Self::UnsupportedRuntimeOperator { span, .. }
            | Self::UnresolvedClockSchedule { span, .. }
            | Self::UnsupportedFlatSemantics { span, .. }
            | Self::UninitializedFunctionValue { span, .. }
            | Self::ContinuousDiscreteDefinition { span, .. }
            | Self::DiscreteRealWithoutWhen { span, .. }
            | Self::Construction { span, .. }
            | Self::ConstructionInvariant { span, .. } => std::slice::from_ref(span),
            Self::Unbalanced { .. }
            | Self::Internal { .. }
            | Self::MissingProvenance { .. }
            | Self::MissingSemanticIdentity { .. } => &[],
        }
    }
}

impl From<dae::DaeConstructionError> for ToDaeError {
    fn from(source: dae::DaeConstructionError) -> Self {
        if let dae::DaeConstructionError::UnissuedDiscreteDependency {
            target,
            dependency,
            span,
        } = source
        {
            return Self::discrete_solved_form_violation(
                format!(
                    "target identity {target} reads discrete-value identity {dependency} before \
                     its semantic owner"
                ),
                span,
            );
        }
        if let dae::DaeConstructionError::NonStaticDiscontinuity { operator, span } = source {
            return Self::unsupported_runtime_operator(
                operator,
                "dynamic quotient semantics require a checked discontinuity owner",
                span,
            );
        }
        if let dae::DaeConstructionError::UndefinedBuiltinDomain { operator, span } = source {
            return Self::unsupported_runtime_operator(
                operator,
                "the quotient must have a finite result and a nonzero divisor",
                span,
            );
        }
        match source.source_span() {
            Some(span) if !span.is_dummy() && invariant_kind(&source).is_some() => {
                Self::ConstructionInvariant {
                    source,
                    span,
                    building: None,
                }
            }
            Some(span) if !span.is_dummy() => Self::Construction { source, span },
            _ => Self::internal(source.to_string()),
        }
    }
}

impl PhaseError for ToDaeError {
    fn to_diagnostic(&self) -> CommonDiagnostic {
        let mut diagnostic = miette_phase_error_to_diagnostic(self, self.diagnostic_source_spans());
        let secondary = match self {
            Self::Unbalanced { leftover, .. } => leftover.listed.clone(),
            Self::ConstructionInvariant {
                building: Some(owner),
                span,
                ..
            } if owner.1 != *span => vec![(format!("while building {}", owner.0), owner.1)],
            _ => Vec::new(),
        };
        diagnostic.labels.extend(
            secondary
                .into_iter()
                .filter(|(_, span)| !span.is_dummy())
                .map(|(text, span)| Label {
                    span,
                    message: Some(text),
                    primary: false,
                }),
        );
        diagnostic
    }
}

#[cfg(test)]
mod tests {
    use rumoca_core::SourceMap;

    use super::*;

    #[test]
    fn an_invariant_failure_is_a_rumoca_defect_named_by_its_model_part() {
        let mut sources = SourceMap::new();
        let source = sources.add("Plant.mo", "model Plant Real cooling = f(1); end Plant;");
        let operation = Span::from_offsets(source, 27, 31);
        let declaration = Span::from_offsets(source, 12, 31);
        let error = ToDaeError::from(dae::DaeConstructionError::InvalidArity {
            expected: 2,
            found: 1,
            span: operation,
        })
        .while_building(Some((
            "the declaration of `col.cooling`".to_string(),
            declaration,
        )));
        assert_eq!(
            error.to_string(),
            "internal compiler error: canonical DAE construction rejected an invalid operation: \
             invalid expression arity: expected 2, found 1 while building the declaration of \
             `col.cooling`; this is a defect in rumoca, not in your model"
        );
        let diagnostic = error.to_diagnostic();
        assert_eq!(diagnostic.code.as_deref(), Some("ED020"));
        let labels = diagnostic
            .labels
            .iter()
            .map(|label| (label.span, label.message.as_deref(), label.primary))
            .collect::<Vec<_>>();
        assert_eq!(
            labels,
            [
                (operation, Some("invalid DAE operation"), true),
                (
                    declaration,
                    Some("while building the declaration of `col.cooling`"),
                    false
                ),
            ]
        );
    }

    #[test]
    fn a_refusal_of_the_model_itself_claims_no_defect() {
        let mut sources = SourceMap::new();
        let source = sources.add("Steps.mo", "model Steps Real x[0] = 1:0:3; end Steps;");
        let error = ToDaeError::from(dae::DaeConstructionError::ZeroRangeStep {
            span: Span::from_offsets(source, 24, 29),
        });
        assert_eq!(
            error.to_string(),
            "canonical DAE construction rejected an invalid operation: range step cannot be zero"
        );
    }
}
