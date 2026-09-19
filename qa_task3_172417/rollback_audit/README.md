# Zero-feedforward execution audit

Current rollback firmware was not modified or flashed during this audit.

`execution_test.c` contains angle-control blocks extracted from the current
rollback `balance_pid.c` and the saved `rollback/balance_pid.c.ff02`.
The actual feedforward helper is used with gain zero. Motor calls are stubbed
to model the source driver's stop/direction/start state changes, not hardware
timing or STEP edges. Run with `python qa_task3_172417/rollback_audit/run.py`.

TI ARM O0 compilation and Unicorn execution passed 416052 combinations:
stopped/running, both directions, 200–800 Hz in 50 Hz increments, and
angle errors -40 to +40 degrees in 0.01-degree increments. Running state,
active direction/frequency and PWM start count match. This is a one-step
execution-state check, not a full firmware or physical plant simulation.

Source differences remain:

- Old code returns without touching the driver inside the stopped deadband;
  new code calls Motor_Stop again.
- Old code explicitly stops/sets direction before calling StartContinuous on
  a direction change; new code uses the stop/set already inside StartContinuous.
- New code still evaluates/filters target rate at gain zero, adding execution
  work. The test does not measure timing, interrupts, GPIO setup time, or pulses.

No evidence of a zero-gain sign/frequency/PWM-restart-count defect was found.
Rollback restoring the trajectory is real observational evidence, but cannot
alone separate firmware changes from reset-related state changes. A specific
root cause remains unconfirmed. Keep rollback firmware as the baseline; do not
claim that redundant stop calls or direction setup timing caused the 30 mm bias.
