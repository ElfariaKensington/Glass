<!-- SPDX-License-Identifier: MIT -->
# Drift-free VSync schedule: failure modes (written before the code)

## Facts this rests on

- DCP has no VBlank interrupt (VSYNC-DECISION.md §6). Between swap
  completions, `DXGK_INTERRUPT_CRTC_VSYNC` comes from a software timer.
- That timer was a high-resolution **periodic** `ExTimer` at the mode period
  (83333 x 100 ns at 120 Hz). Measured on J316c (M1 Max, 120 Hz internal
  panel) over several panel checks: steady intervals 8.4-8.9 ms, mean
  8.56-8.76 ms (114-117 Hz) instead of 8.333 ms. The VSync worker is not the
  cause: wake latency mean ~0.11 ms, 9 coalesced ticks in 14655.
- Hypothesis consistent with the numbers: the periodic timer re-queues from
  its late expiry, so each tick's lateness is added to the next.

## Change

A one-shot timer armed for an absolute due point on the performance counter
(`AgxwQpcAnyIrql`, safe at any IRQL): next = previous due + period; if that
is already past, skip whole periods. Swap-completion re-phase and
`DxgkDdiControlInterrupt(enable)` use the same arm helper. The due point is
converted to a relative 100 ns delay, because high-resolution timers do not
accept an absolute due time.

## Failure modes

- **V1** the re-arm races disable/stop: the timer keeps firing after
  `DxgkDdiControlInterrupt(disable)` or StopDevice. Guard: arm only while
  `DisplayVsyncEnabled`; re-check after `ExSetTimer` and cancel (the pattern
  the swap-completion path already used). Sign: callback count keeps rising
  after disable.
- **V2** the callback stops re-arming (an early return before the arm):
  VSync stops, DWM stalls, the desktop freezes. Guard: the arm is the first
  thing after the rundown check, before every early return.
- **V3** re-arm in the past or with zero delay: a storm of DPC callbacks.
  Guard: delay clamped to >= 0.1 ms; a past due point skips whole periods;
  a schedule more than 4 periods off (unset or stale) restarts one period
  from now.
- **V4** Finalize deletes the timer while a callback re-arms. Finalize clears
  `DisplayVsyncEnabled` and flushes DPCs before `ExDeleteTimer(Wait=TRUE)`,
  which waits out a callback that already passed the check. Same window as
  the existing swap-completion re-arm.
- **B1** wrong time source: `KeQueryInterruptTimePrecise` takes a mandatory
  out-pointer; passing NULL writes to address 0 from a DPC (kernel-safety
  check bans it since #105). This change uses the performance counter.
- **B2** bad QPC-to-100 ns conversion: frequency 0 means no arm (VSync off,
  no crash); the delay is clamped to one second before the multiply, so it
  cannot overflow.
- **V5** pacing does not improve: the timer is not the cause. Measured: it
  does (see PR evidence).
- **V6** tearing or double frames from the new phase: not expected; the timer
  only paces notifications, scanout retirement is unchanged.
