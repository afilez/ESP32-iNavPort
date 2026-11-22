# Archive — frozen historical records

This directory holds documents that were superseded by the current FC
documentation set. It is not a second authority, and nothing here describes
current behaviour.

## Frozen-record rule

- An archived file is frozen. Its content is not edited to reflect later
  state; the only change applied on archive was a one-line header
  (`> Historical record. Superseded; not a current source.`).
- To correct or extend a fact, edit the current contract and, if the fact is
  measurable, add an evidence record. Do not update the archive.
- A current document may cite an archived file by its `docs/archive/...` path
  to explain provenance. Such a citation is a pointer to history, not an
  authority.
- Do not add new files here except a document explicitly retired from the
  active set.

Current entry point: [`docs/fc/README.md`](../fc/README.md).
Engineering rules remain [`docs/fc/engineering-rules.md`](../fc/engineering-rules.md).

## What is archived and why

Programme, component and milestone plans — replaced by
[`03-interface-and-acceptance.md`](../fc/03-interface-and-acceptance.md),
[`components/`](../fc/components/README.md) and
[`acceptance.yaml`](../fc/acceptance.yaml) as the live contract and ledger:

- `fc_development_scheme.md` — the old programme scheme.
- `fc/01-component-plan.md` — component breakdown and layer gates.
- `fc/04-foundation-bootstrap.md` — L-1 bootstrap runbook.
- `fc/05-single-session-generation.md` — generation protocol and budget.
- `fc/06-generation-runbook.md` — parallel dispatch runbook.
- `fc/07-plan-convergence.md` — plan checker description (checker output is gone).
- `fc/PLAN-full-alignment.md`, `fc/inav-port-scheme.md` — alignment and port
  schemes; the ported surface now lives in the component contracts.
- `fc/v0-bringup.md`, `fc/v1-attitude.md`, `fc/v2-params.md`,
  `fc/v3-calibration.md`, `fc/v4-control.md`, `fc/v5-navigation.md` —
  per-milestone schemes superseded by the component contracts and evidence.
- `fc/advanced-tuning-repair-plan.md`, `fc/repair-plan-2026-11-07.md`,
  `fc/repair-plan-2026-11-08.md` — repair plans that have been executed or
  replaced by [port-fidelity findings](../fc/port-fidelity-findings.md).

Audits and analysis records — conclusions absorbed into the current contracts
or into [fix-list](../fc/fix-list.md):

- `fc/alignment-audit.md`, `fc/alignment-report.md` — MSP surface audits.
- `fc/port-audit-2026-11-06.md` — port/binding audit.
- `fc/inav-provenance-audit.md` — provenance audit of the public surface.
- `fc/control-chain-audit.md`, `fc/control-chain-remediation.md` — control
  chain audit and remediation record.
- `fc/failsafe-chain-review.md` — failsafe difference analysis; the target
  design is [`failsafe-chain-design.md`](../fc/failsafe-chain-design.md).
- `fc/requirements-msp.md`, `fc/requirements-output-feature.md`,
  `fc/requirements-sensor-config.md` — earlier requirement inventories,
  superseded by the conformance matrices and component contracts.

Design and analysis schemes — implemented, withdrawn, or superseded by the
runtime port model:

- `crsf_pwm_target_design.md` — legacy target and pin-map design; the current
  board map is [`hardware_design.md`](../hardware_design.md) and the pin model
  is [`pin-resource-architecture.md`](../fc/pin-resource-architecture.md).
- `ibus_master_slave_target_design.md` — IBUS master/slave target scheme.
- `esp32c6_fixed_point_fc_feasibility.md` — fixed-point feasibility study; the
  S3 counterpart is [`s3-float-kernel-feasibility.md`](fc/s3-float-kernel-feasibility.md) (archived in this pass).
- `fc/kernel-model.md` — kernel input/state/output model.
- `fc/sensor-sampling-loop-decoupling.md` — sampling/loop decoupling analysis;
  the applied task map is [`task-scheduling-remediation.md`](../fc/task-scheduling-remediation.md).
- `fc/sensor-transport.md`, `fc/output-provider.md`, `fc/hil.md` — transport,
  output-sink and HIL provider schemes.

Logs, issue records, memos and platform evaluations — history only:

- `fc/bench-issues.md` — 2026-10-28 bench hardware observations; the live
  board is described by `docs/hardware_design.md`.
- `fc/cli-issues.md` — iNav 7.1.0-RC1-era CLI deviations; current CLI
  compatibility is in `docs/fc/inav-cli-compat.md` and the component contracts.
- `fc/configurator-issues.md` — 2026-10-28 `ESP32C6_4UART` Configurator page
  observations; current MSP evidence is in `docs/fc/msp-conformance.md`.
- `fc/inter-board-link-notes.md`, `fc/ble-msp-transport-memo.md` — unimplemented
  transport/board-interconnect discussion memos.
- `fc/s3-float-kernel-feasibility.md` — pre-plan S3 feasibility study; the
  applied plan is `docs/fc/s3-platform-float-kernel-plan.md`.
- `fc/round-2026-11-13-rules-and-scope.md`,
  `fc/failsafe-chain-implementation-plan.md` — historical round scope and
  implementation plan; current failsafe contract is
  `docs/fc/failsafe-chain-design.md`.
- `numeric_kernel_memo.md` — parked numeric-kernel memo.
- `w806_ag32vf407_platform_evaluation.md` — rejected/conditional platform
  evaluation.

Logs and handoffs — history only:

- `fc/TASKS.md` — the merged task ledger.
- `fc/HANDOFF-2026-10-28.md`,
  `fc/HANDOFF-2026-11-02-surface-alignment.md` — handoff notes, including
  hypotheses later refuted.

## Removed, not archived

- `fc/PLAN-STATUS.md` — generated by `tools/check_plan.sh`; the acceptance
  ledger is [`acceptance.yaml`](../fc/acceptance.yaml).
- `fc/PROGRESS.md` — generated progress summary; superseded by the ledger.

Historical evidence is not archived here: the evidence store
([`docs/fc/evidence/`](../fc/evidence/README.md)), `docs/fc/logic-audit/` and
`docs/fc/alignment/` remain in place as records.