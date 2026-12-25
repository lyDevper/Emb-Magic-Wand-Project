# Bench verification record

All items below require the physical assembly. Record board revision, port, date and observed result beside each item.

- [ ] Inspect v2 linkage limits and the actual motor channel order. Verify the existing dedicated servo supply and common ground. SDA 19, SCL 23, PCA9685 address 0x40, LED GPIO 25. Keep linkages clear during reset. Initial firmware testing can use the driver with motors disconnected.
- [ ] Boot with no dashboard. Observe sequential home writes spaced 150 ms apart, then idle. No Wi-Fi AP should appear.
- [ ] Test USB open and close with motion isolated. Check telemetry uptime for a reset. DTR and RTS are requested low before open, but host drivers can toggle them.
- [ ] Verify a missing driver produces a rapid LED blink and fault telemetry. Correct wiring with power removed and reset. A driver fault does not guarantee PWM shutoff.
- [ ] Test a small manual change on one free channel. Verify row order, hold after 500 ms and synchronized home. Check for binding before increasing travel.
- [ ] Test each pattern at minimum amplitude. At 1× the wave, plus/cross, ripple and spiral cycles last 2.6, 4.0, 2.1 and 7.4 seconds. Confirm one-shot home and repeated playback.
- [ ] Close the dashboard mid-pattern with independent board power. Confirm ongoing playback, reconnect without target changes and check uptime.
- [ ] Check Release with the mechanism supported. Verify blocked movement until Resume. The actual axis may drift during release.
- [ ] Check Assembly down, rejection of play in setup, and Return to run. Do not attempt Assembly Up. v2 displayed 70° but commanded 0°. Resolve linkage travel before adding this operation.
- [ ] Exercise short, oversized and out-of-range messages using the protocol examples. Verify no unexpected motion. Check CSV channel order against the grid.

