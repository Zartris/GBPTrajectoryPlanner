---
name: verify-interrobot-factor-indices
description: Verify that inter-robot factor graph indices remain correct after add, swap-remove, and robot teardown operations. Use when changing InterRobotFactorSet, FactorGraph removal behavior, RobotAgent factor lifecycle code, or their capacities.
user-invocable: true
disable-model-invocation: true
---

# Verify inter-robot factor index integrity

## Property

After every inter-robot factor add or removal, every `(robot_id, timestep)` entry in
`InterRobotFactorSet` must name the exact factor that it identified before the
operation. If this breaks, RobotAgent can update another robot's factor or subtract
the wrong collision-avoidance message from a cavity belief.

## Covered code

The checker calls the real implementations of:

- `crates/gbp-agent/src/interrobot_set.rs`: `insert`, `remove_single`,
  `remove_robot`, and `remove_all`
- `crates/gbp-core/src/factor_graph.rs`: `add_factor`, `remove_factor`,
  `get_factor_kind`, and `factor_count`
- `crates/gbp-agent/src/robot_agent.rs`: the index-consuming IR lifecycle and
  cavity-update contract (contractual coverage only; not executed by this check)

## Run

From the repository root:

```bash
rtk cargo test -p gbp-agent --test interrobot_index_bound -- --exact swap_remove_index_invariant_holds_for_all_bounded_lifecycles
```

The test has no optional dependencies and should complete in a few seconds.

## Method

`crates/gbp-agent/tests/interrobot_index_bound.rs` is a bounded exhaustive
enumerator. It adds two permanent dynamics factors plus four uniquely marked
inter-robot factors, then checks every insertion order and every four-action
sequence over:

- remove one of four `(robot, timestep)` factors,
- remove one of three robots,
- remove all IR factors,
- re-add one of four factors,
- do nothing.

That is 24 insertion orders and 13^4 action words. After each action it compares
the real graph and set with an independent reference model of slot order and
swap-remove patching. The factor markers are real fields read through the real
graph API, so a stale index is visible as an identity mismatch.

Use the printed insertion order, action word, step, and mapping assertion as the
counterexample. Distinguish a real failure from a checker error:

- A factor-count or slot-identity mismatch is an implementation bug.
- A test panic while constructing capacity or a model token is a checker/model
  bug; do not weaken the index property to make it pass.

When intentionally changing index representation or removal semantics, update the
independent model and assertions together, then prove the check catches a
scratch break in the real covered code before accepting the change.

## Scope and assumptions

- Exhaustive for four tracked factors, three robots, two timesteps, four lifecycle
  actions after the insertion prefix, and every insertion permutation.
- Assumes `FactorGraph` starts with two permanent factors, as the RobotAgent
  topology does, and that each tracked factor occupies one graph slot.
- Does not cover the production `MAX_HORIZON = 12`, `MAX_NEIGHBOURS = 8`
  capacities, numeric GBP behavior, concurrent access, or RobotAgent broadcast
  geometry. This is a stateful index-invariant proof within the stated finite
  scope, not an unbounded proof of the whole agent.
- The implementation is `#![no_std]`; the integration checker itself uses the
  Rust test harness and standard `Vec` only for exhaustive model state.

## Coverage record and synchronization

- Last sync commit: `0c33450f8553a716cf4b6781b554c1bb041f9974`
- Last checked: 2026-12-18
- Last clean result: PASS (before the negative-control run)
- Scratch negative control: disabling swap-index patching in
  `InterRobotFactorSet::remove_single` caused this check to fail with a stored
  index identity mismatch.
- Final-state clean rerun: PASS after restoring the negative-control mutation.
- The checked implementation was that commit's code plus a pre-existing
  uncommitted, behavior-preserving refactor of `interrobot_set.rs`.

After either covered file changes, compare the production operations with the
independent model, rerun the check, rerun a negative control, and only then move
the sync commit forward. Do not silently advance it just because the command
passes.
