#!/bin/bash
# DDS interface resolution shared by the SIMULATION diagnostic drivers only.
#
# Why the default is loopback: on the host Wi-Fi interface the simulator's DDS publisher
# threads block in sendmsg once the socket send buffer is full.  Measured on 2026-10-18
# (+08): 25 send episodes over 5 ms, max send 108,502 us, tx_queue 215,104 B against
# SO_SNDBUF 212,992 B.  No datagram is created, all six sensor topics go silent together,
# and the controller reports sensor_stale.  The same harness and binary on lo had 1 send
# episode over 5 ms and no sensor_stale.  See docs/reports/REPORT-sensor-stale.md section 10.
#
# Default: pin lo.  A run that really needs the host network opts out explicitly.
#
# Inputs (environment):
#   X2_DDS_IFACE=NAME   pin that one interface (empty or unset: lo)
#   X2_DDS_IFACE=host   no restriction this run generates: the host network (opt-out)
#   CYCLONEDDS_URI      inherited value; refused unless X2_DDS_URI_ACCEPT=1
#   X2_DDS_URI_ACCEPT=1 accept the inherited CYCLONEDDS_URI unchanged (host mode only)
#
# Outputs of dds_resolve, which every caller uses instead of re-deriving them:
#   DDS_MODE          pinned | host
#   DDS_IFACE         pinned interface name; empty in host mode
#   DDS_IFACE_SOURCE  default | X2_DDS_IFACE
#   DDS_RESTRICTION   enabled | disabled | inherited   (the run-summary value;
#                     "inherited" means this run forwards a caller-supplied URI)
#   DDS_FORWARD_URI   value that every child must receive; empty means forward nothing.
#                     A pinned caller sets it after it generates the XML.
#   DDS_REFUSAL       refusal text when dds_resolve returns 1
dds_resolve() {
  local requested="${X2_DDS_IFACE:-}"
  local accept="${X2_DDS_URI_ACCEPT:-0}"
  local inherited="${CYCLONEDDS_URI:-}"

  DDS_MODE=""; DDS_IFACE=""; DDS_IFACE_SOURCE=""; DDS_RESTRICTION=""
  DDS_FORWARD_URI=""; DDS_REFUSAL=""

  case "$accept" in
    0|1) ;;
    *) DDS_REFUSAL="X2_DDS_URI_ACCEPT must be 0 or 1 (got '$accept')"
       return 1 ;;
  esac

  if [ -z "$requested" ]; then
    DDS_IFACE_SOURCE=default
    DDS_MODE=pinned
    DDS_IFACE=lo
  elif [ "$requested" = host ]; then
    DDS_IFACE_SOURCE=X2_DDS_IFACE
    DDS_MODE=host
  else
    DDS_IFACE_SOURCE=X2_DDS_IFACE
    DDS_MODE=pinned
    DDS_IFACE="$requested"
  fi

  if [ "$DDS_MODE" = host ]; then
    if [ -n "$inherited" ]; then
      if [ "$accept" != 1 ]; then
        DDS_REFUSAL="refusing X2_DDS_IFACE=host with an inherited CYCLONEDDS_URI='$inherited': the inherited value still restricts the DDS interface, so it disagrees with the host network. Unset CYCLONEDDS_URI, or set X2_DDS_URI_ACCEPT=1 to use it unchanged."
        return 1
      fi
      DDS_RESTRICTION=inherited
      DDS_FORWARD_URI="$inherited"
      return 0
    fi
    if [ "$accept" = 1 ]; then
      DDS_REFUSAL="refusing X2_DDS_URI_ACCEPT=1 with no inherited CYCLONEDDS_URI: there is no value to accept."
      return 1
    fi
    DDS_RESTRICTION=disabled
    return 0
  fi

  if [ -n "$inherited" ]; then
    DDS_REFUSAL="refusing X2_DDS_IFACE=$DDS_IFACE with an inherited CYCLONEDDS_URI='$inherited': the two disagree. Unset CYCLONEDDS_URI (this run generates its own pin), or set X2_DDS_IFACE=host X2_DDS_URI_ACCEPT=1 to accept the inherited value."
    return 1
  fi
  if [ "$accept" = 1 ]; then
    DDS_REFUSAL="refusing X2_DDS_URI_ACCEPT=1 with X2_DDS_IFACE=$DDS_IFACE and no inherited CYCLONEDDS_URI: there is no value to accept."
    return 1
  fi
  DDS_RESTRICTION=enabled
  return 0
}
