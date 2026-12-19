//! The generated scalar C kernel executes scalar discrete rows only.
//!
//! A B.1c owner over a whole array (`next = {..}`, `for i in 1:n loop act[i] =
//! pre(next[i]); end for`) is lowered once, as a compact Map in
//! `structured_rhs`. The scalar runtime executes it through the scalar adapter
//! of that Map (`to_scalar_program_block`, one row per output lane); the C
//! kernel takes the same rows over as ordinary scalar discrete rows, each with
//! its owner's role, `pre` mode, observation policy and integrator effect.

use rumoca_ir_solve as solve;

/// Take every structured B.1c owner of `model` over as scalar discrete rows.
///
/// The model is left as it is when an owner does not fit: a clock-owned owner
/// (the C profile executes clocks only through guarded assignments), a
/// non-dense program block, or an output lane without exactly one target. The
/// C profile then refuses the structured owner as before.
pub(super) fn absorb_structured_rows(model: &mut solve::SolveModel) {
    if let Some((discrete, artifacts)) =
        absorbed(&model.problem.discrete, &model.artifacts.discrete)
    {
        model.problem.discrete = discrete;
        model.artifacts.discrete = artifacts;
    }
}

fn absorbed(
    source: &solve::DiscreteSolveSystem,
    source_artifacts: &solve::DiscreteSolveArtifacts,
) -> Option<(solve::DiscreteSolveSystem, solve::DiscreteSolveArtifacts)> {
    let updates = &source.structured_updates;
    if updates.is_empty()
        || updates.iter().any(|update| update.clock_owner.is_some())
        || source
            .clock_partition_order
            .iter()
            .any(|step| matches!(step, solve::ClockPartitionStep::StructuredUpdate { .. }))
    {
        return None;
    }
    let scalar = rumoca_eval_solve::to_scalar_program_block(&source.structured_rhs).ok()?;
    // Each output lane of the adapter is one row: its target and its owner.
    let mut lanes = vec![None; scalar.len()];
    for update in 0..updates.len() {
        for (target, lane) in source.structured_assignments(update).ok()? {
            if lanes.get_mut(lane)?.replace((target, update)).is_some() {
                return None;
            }
        }
    }
    let mut discrete = source.clone();
    let base = discrete.rhs.len();
    let row_aligned = [
        discrete.update_targets.len(),
        discrete.row_roles.len(),
        discrete.pre_modes.len(),
        discrete.observation_refresh.len(),
        discrete.integrator_history_effects.len(),
        discrete.clock_owners.len(),
    ];
    if row_aligned.iter().any(|len| *len != base) {
        return None;
    }
    discrete.rhs = concatenated(&discrete.rhs, &scalar)?;
    let mut first_rows = vec![usize::MAX; updates.len()];
    for (lane, row) in lanes.into_iter().enumerate() {
        let (target, index) = row?;
        let update = &updates[index];
        discrete.update_targets.push(target);
        discrete.row_roles.push(update.role);
        discrete.pre_modes.push(update.pre_mode);
        discrete
            .observation_refresh
            .push(update.observation_refresh);
        discrete
            .integrator_history_effects
            .push(update.integrator_history_effect);
        discrete.clock_owners.push(None);
        // (an observation row may read Y storage: the conservative certificate)
        discrete.observation_refresh_reads_y |= update.observation_refresh;
        first_rows[index] = first_rows[index].min(base + lane);
    }
    let owner = |owner| match owner {
        solve::EventIterationOwner::StructuredUpdate { update_index } => {
            solve::EventIterationOwner::ScalarRows {
                start_row: first_rows[update_index],
            }
        }
        owner => owner,
    };
    let plan = &mut discrete.event_iteration_plan;
    for run in &mut plan.runs {
        run.owner = owner(run.owner);
    }
    for partition in &mut plan.partitions {
        partition.owner = owner(partition.owner);
    }
    discrete.structured_rhs = solve::ComputeBlock::default();
    discrete.structured_updates.clear();
    let mut artifacts = source_artifacts.clone();
    artifacts.rhs_jacobian_v = match (
        artifacts.rhs_jacobian_v.take(),
        artifacts.structured_jacobian_v.take(),
    ) {
        (Some(rows), Some(structured)) => Some(concatenated(&rows, &structured)?),
        (None, None) => None,
        _ => return None,
    };
    Some((discrete, artifacts))
}

/// `head`'s programs, then `tail`'s, both with dense outputs.
fn concatenated(
    head: &solve::ScalarProgramBlock,
    tail: &solve::ScalarProgramBlock,
) -> Option<solve::ScalarProgramBlock> {
    let dense = |block: &solve::ScalarProgramBlock| {
        matches!(
            block.output_placements(),
            solve::ScalarOutputPlacementView::Dense { .. }
        )
    };
    if !dense(head) || !dense(tail) {
        return None;
    }
    let programs = head
        .programs()
        .iter()
        .chain(tail.programs())
        .cloned()
        .collect();
    let spans = head
        .program_spans()
        .iter()
        .chain(tail.program_spans())
        .copied()
        .collect();
    let block = solve::ScalarProgramBlock::with_program_spans(programs, spans).ok()?;
    (block.len() == head.len() + tail.len()).then_some(block)
}
