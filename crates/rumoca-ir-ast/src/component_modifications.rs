//! A component's modification fields derived from its source modifier
//! arguments (MLS 3.7 §7.2): the one deriver for every phase that builds or
//! rewrites a component's `(...)` modifiers.
//!
//! `source_modifications` holds what was written; `modifications`, `start`
//! and their `each`/`final` sets are derived from it here, so a phase
//! that rewrites the source arguments re-derives the rest instead of keeping
//! several copies in step.

use std::sync::Arc;

use crate::{Component, ComponentReference, Expression};

/// Why a modifier argument cannot be applied to its component. It carries the
/// data; the caller words the diagnostic.
#[derive(Debug, Clone, PartialEq)]
pub enum ModificationDeriveError {
    /// The same element is modified twice (`x(a = 1, a = 2)`).
    Duplicate {
        name: String,
        target: ComponentReference,
    },
}

/// The result of deriving a modification; the error is boxed, being large.
pub type DeriveResult<T> = Result<T, Box<ModificationDeriveError>>;

impl Component {
    /// Apply one modifier argument (`start = 1`, `field(...)`, `x = e`) to the
    /// derived modification fields, as the declaration `T c(arg)` does.
    pub fn derive_modification(
        &mut self,
        arg: &Expression,
        has_each: bool,
        has_final: bool,
        is_redeclare: bool,
    ) -> DeriveResult<()> {
        // The parser gives every modifier argument as a value modification
        // (`x = e`), a class modification (`x(...)`), or a class modification
        // with a binding (`x(...) = e`); the attribute names of a predefined
        // type are checked once, where the component is typechecked.
        if let Expression::Modification {
            target,
            value: mod_value,
            ..
        } = arg
        {
            let param_name = modifier_target_name(target, is_redeclare);
            self.derive_value_modification(&param_name, mod_value, (has_each, has_final), target)?;
        }

        // MLS §7.2: `field(start = X)` arrives as a class modification, and
        // `field(start = X) = expr` as `Binary { Assign, ClassModification, rhs }`;
        // either is stored whole, so its nested modifications and binding both
        // reach instantiation.
        let nested_target = match arg {
            Expression::ClassModification { target, .. } => Some(target),
            Expression::Binary {
                op: rumoca_core::OpBinary::Assign,
                lhs,
                ..
            } => match &**lhs {
                Expression::ClassModification { target, .. } => Some(target),
                _ => None,
            },
            _ => None,
        };
        if let Some(target) = nested_target {
            let param_name = target.to_string();
            let merged = match self.modifications.get(&param_name) {
                Some(existing) => merged_modification(existing, arg).ok_or_else(|| {
                    Box::new(ModificationDeriveError::Duplicate {
                        name: param_name.clone(),
                        target: target.clone(),
                    })
                })?,
                None => arg.clone(),
            };
            self.modifications.insert(param_name.clone(), merged);
            if has_each {
                self.each_modifications.insert(param_name.clone());
            }
            if has_final {
                self.final_attributes.insert(param_name);
            }
        }

        Ok(())
    }

    /// A value modification (`x = e`, or `start = e`) of the component.
    fn derive_value_modification(
        &mut self,
        param_name: &str,
        mod_value: &Expression,
        (has_each, has_final): (bool, bool),
        target: &ComponentReference,
    ) -> DeriveResult<()> {
        if param_name != "start" {
            return self.store_modification(param_name, mod_value, has_each, has_final, target);
        }
        // MLS §7.2: alias-backed component declarations still carry `start`
        // as a component-style modifier.
        self.start = mod_value.clone();
        if rumoca_core::is_predefined_component_type(&self.type_name.to_string()) {
            self.start_is_modification = true;
            self.start_has_each = has_each;
        } else {
            self.store_modification(param_name, mod_value, has_each, false, target)?;
        }
        if has_final {
            self.final_attributes.insert("start".to_string());
        }
        Ok(())
    }

    fn store_modification(
        &mut self,
        param_name: &str,
        rhs: &Expression,
        has_each: bool,
        has_final: bool,
        target: &ComponentReference,
    ) -> DeriveResult<()> {
        let merged = match self.modifications.get(param_name) {
            Some(existing) => merged_modification(existing, rhs).ok_or_else(|| {
                Box::new(ModificationDeriveError::Duplicate {
                    name: param_name.to_string(),
                    target: target.clone(),
                })
            })?,
            None => rhs.clone(),
        };
        self.modifications.insert(param_name.to_string(), merged);
        if has_each {
            self.each_modifications.insert(param_name.to_string());
        }
        if has_final {
            self.final_attributes.insert(param_name.to_string());
        }
        Ok(())
    }
}

/// A second modifier argument for an element merged with the first one stored for it. MLS 3.7
/// §7.2.4 forbids two arguments that designate the same primitive attribute of an element, not
/// two for the element: `x(each start = true), x = {…}` is `x(each start = true) = {…}`, in
/// either order, and two class modifications of distinct attributes are one. `None`: both give
/// the element a value, or both modify one attribute, a duplicate.
fn merged_modification(existing: &Expression, new: &Expression) -> Option<Expression> {
    // (the class modification and the value of an argument: `x(…)`, `x(…) = e`, `e`)
    fn split(e: &Expression) -> (Option<&Expression>, Option<&Expression>) {
        match e {
            Expression::ClassModification { .. } => (Some(e), None),
            Expression::Binary {
                op: rumoca_core::OpBinary::Assign,
                lhs,
                rhs,
                ..
            } if matches!(**lhs, Expression::ClassModification { .. }) => (Some(lhs), Some(rhs)),
            _ => (None, Some(e)),
        }
    }
    // (the attribute an argument of a class modification designates)
    fn attribute(e: &Expression) -> Option<String> {
        match e {
            Expression::Modification { target, .. }
            | Expression::ClassModification { target, .. } => Some(target.to_string()),
            Expression::Binary {
                op: rumoca_core::OpBinary::Assign,
                lhs,
                ..
            } => attribute(lhs),
            _ => None,
        }
    }
    let ((class_a, value_a), (class_b, value_b)) = (split(existing), split(new));
    if value_a.is_some() && value_b.is_some() {
        return None;
    }
    let class = match (class_a, class_b) {
        (
            Some(Expression::ClassModification {
                target,
                modifications,
                each_flags,
                final_flags,
                redeclare_flags,
                span,
            }),
            Some(Expression::ClassModification {
                modifications: more,
                each_flags: more_each,
                final_flags: more_final,
                redeclare_flags: more_redeclare,
                ..
            }),
        ) => {
            let named: Vec<String> = modifications.iter().filter_map(attribute).collect();
            if more
                .iter()
                .filter_map(attribute)
                .any(|n| named.contains(&n))
            {
                return None;
            }
            // (each flag list as long as its modifications, then the second's after it)
            let joined = |a: &Vec<bool>, b: &Vec<bool>| {
                let mut flags = a.clone();
                flags.resize(modifications.len(), false);
                let mut tail = b.clone();
                tail.resize(more.len(), false);
                flags.extend(tail);
                flags
            };
            Some(Expression::ClassModification {
                target: target.clone(),
                modifications: modifications.iter().chain(more).cloned().collect(),
                each_flags: joined(each_flags, more_each),
                final_flags: joined(final_flags, more_final),
                redeclare_flags: joined(redeclare_flags, more_redeclare),
                span: *span,
            })
        }
        (a, b) => a.or(b).cloned(),
    };
    Some(match (class, value_a.or(value_b)) {
        (Some(class), Some(value)) => Expression::Binary {
            op: rumoca_core::OpBinary::Assign,
            span: class.span(),
            lhs: Arc::new(class),
            rhs: Arc::new(value.clone()),
        },
        (Some(class), None) => class,
        (None, Some(value)) => value.clone(),
        (None, None) => return None,
    })
}

/// MLS §7.3: a redeclaration's subscripts declare the replacement's
/// dimensions; they do not select an element for its nested value modifiers.
fn modifier_target_name(target: &ComponentReference, is_redeclare: bool) -> String {
    if is_redeclare && let [part] = target.parts.as_slice() {
        part.ident.text.to_string()
    } else {
        target.to_string()
    }
}
