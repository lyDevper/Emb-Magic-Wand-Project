# USB serial protocol v1

115200 baud, 8N1. One UTF-8 JSON object per line. Terminate with LF. At most 512 bytes before LF. Send a numeric v of 1 and an unsigned 32-bit id, or seq for frames. All ids are correlations only. There is no deduplication. Do not replay old motion requests when reconnecting.

## Session

```jsonl
{"v":1,"type":"hello","id":0}
{"v":1,"type":"ping","id":0}
```

hello returns info with device MagicalTheaterStage, firmware, rows, cols and patterns. It enables 10 Hz telemetry. Send ping every second to receive pong. More than 3.5 seconds of silence from hello/ping ends telemetry only. An independent client may send commands without subscribing. Wait for holding or moving before requesting motion. Ignore boot text. Reopen and handshake after a reset.

## Operator input

```jsonl
{"v":1,"type":"cmd","id":1,"cmd":"play","pattern":"ripple","speed":1.0,"max_h":80,"repeat":false}
{"v":1,"type":"cmd","id":2,"cmd":"stop"}
{"v":1,"type":"frame","seq":3,"h":[0,0,0,0,0,50,0,0,0,0,0,0,0,0,0,0]}
{"v":1,"type":"cmd","id":4,"cmd":"home"}
{"v":1,"type":"cmd","id":5,"cmd":"release"}
{"v":1,"type":"cmd","id":6,"cmd":"resume"}
{"v":1,"type":"cmd","id":7,"cmd":"setup_down"}
{"v":1,"type":"cmd","id":8,"cmd":"run"}
```

| Input | Effect |
|---|---|
| play | wave, plus, ripple or spiral. All fields required. Numeric speed 0.3–2.0, integer max_h 20–100 and Boolean repeat. A new play restarts the cycle. |
| frame | Send 16 integer percentages from 0 to 100 in row order. A valid frame interrupts playback and enters manual. Send changes at up to 20 Hz. After 500 ms without a frame hold the last commanded pose and enter idle. |
| stop | Cancel the current operation and hold the interpolated position. |
| home | Cancel and target 0% on all motors. |
| release | Cancel motion and disable PWM. Servo power remains connected. |
| resume | Reapply saved commanded angles while released. Does not restart a pattern. |
| setup_down | Target 0% and inhibit play and frame. |
| run | Leave setup and hold the current pose. Wait for holding before using this if full lowering is required. |

Commands use a shared eight-request FIFO with frames. The controller consumes one request per 20 ms tick. Never flood this queue. Release is a queued software operation. During initialization and driver fault all motion commands are rejected.

## Responses

```jsonl
{"v":1,"type":"ack","id":1,"ok":true}
{"v":1,"type":"error","id":5,"code":"RELEASED"}
{"v":1,"type":"telemetry","ms":5020,"mode":"idle","servo":"holding","driver_ok":true,"pattern":"","progress":0,"target":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],"current":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}
```

ack confirms engine acceptance only. Valid frames have no ack. Frame errors echo seq as id. Consult telemetry before assuming anything moved. Lost replies are possible under overload. If a reply is missing, inspect the state before deciding whether to send a new command.

- mode is idle, manual, pattern or setup. servo is initializing, holding, moving, released or fault. Check servo first. A fault freezes the last snapshot, including any pattern name.
- ms is device uptime at publication. progress is the fraction of a cycle. target and current are arrays of requested and interpolated percentages. No sensor measures the mechanism.
- JSON, TOO_LONG, VERSION, ID and TYPE indicate malformed packets. COMMAND, FRAME_SIZE, HEIGHT, PLAY_FIELDS and RANGE indicate unsupported or invalid input.
- BUSY means queue full. STALE means the manual frame expired. NOT_READY covers boot and driver failure. RELEASED requires resume. NOT_RELEASED means resume was unnecessary. IN_SETUP requires run or another explicit mode exit.

