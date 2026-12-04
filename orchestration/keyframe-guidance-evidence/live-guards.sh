#!/usr/bin/env bash
# PRIVATE validation predicates. EvidenceLog events are finalization-only.
# Use existing controller console output. Do not change production logging.
joint_default_complete() {
  [ -f "$1" ] && grep -Fq '[JOINT_DEFAULT] trajectory complete.' "$1"
}
live_fault_present() {
  [ -f "$1" ] && grep -Eq '\[safety\] LATCH:|\[(ERROR|FATAL)\]|D5 (policy request|activation|guided preparation|guidance reference menu) refused:|D5 switch refused:|\[D5\] lane stopped:|\[sim\] failed to release the harness:|terminate called|Segmentation fault' "$1"
}
