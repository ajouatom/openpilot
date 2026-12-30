CARD_DIAG_LOOP_WARN_US = 50_000
CARD_DIAG_PROCESS_WARN_US = 20_000


def should_log_card_diagnostics(loop_max_us: int, process_max_us: int, can_timeouts: int) -> bool:
  """Only surface diagnostics for a CAN timeout or a severe card-loop stall."""
  return (can_timeouts > 0 or
          loop_max_us >= CARD_DIAG_LOOP_WARN_US or
          process_max_us >= CARD_DIAG_PROCESS_WARN_US)


def invalid_can_messages(can_parsers) -> str:
  """Names of timed-out CAN messages for the canError alert text2 (at most 2, one line)."""
  # shortcut: names timed-out messages only (valid()); counter/checksum faults leave it blank, add counter_fail if those show up
  names = []
  for cp in can_parsers:
    bus_timeout = cp.bus_timeout  # property loops over every message; read once per parser
    names += [f"{s.name} 0x{s.address:X}" for s in cp.message_states.values() if not s.valid(cp._last_update_nanos, bus_timeout)]
  return ", ".join(names[:2])


def report_card_stages(report):
  timeouts, loop_max, process_max, slow_loop, slow_process, frames, sums, maxima = report

  def stage(name, label=None):
    label = label or name
    return f"{label}_avg_us={sums[name] // frames}, {label}_max_us={maxima[name]}"

  print(f"card_sendcan_diag: can_timeouts={timeouts}, loop_max_us={loop_max}, process_max_us={process_max}, "
        f"loop_over_12ms={slow_loop}, process_over_5ms={slow_process}")
  print(f"card_stage_state_diag: {stage('decode')}, {stage('ci_update', 'ci')}, {stage('sm_update', 'sm')}, "
        f"{stage('vision')}, {stage('state_tail', 'tail')}, {stage('state_total', 'state')}")
  print(f"card_stage_send_diag: {stage('publish')}, {stage('apply')}, {stage('sendcan')}, {stage('total')}")
