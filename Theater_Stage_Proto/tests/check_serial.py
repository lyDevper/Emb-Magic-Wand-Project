"""Check S records offline or exercise a freshly reset full-simulation board."""
import math
import sys
import time


def check_line(line: str):
    """Verify field order, calibration and normal travel for the default stage."""
    fields = line.strip().split(",")
    assert fields[0] == "S" and len(fields) == 66
    timestamp = int(fields[1])
    assert 0 <= timestamp < 2**32
    values = list(map(float, fields[2:]))
    for angle, pct in zip(values[:32], values[32:]):
        assert 0 <= pct <= 100 and math.isclose(angle, 157 - 0.77 * pct, abs_tol=0.011)
    return timestamp, values[:16], values[16:32]


def offline():
    """Check a known first step and ensure corrupted lines fail."""
    line = "S,20" + ",80.00"*16 + ",151.00"*16 + ",100.00"*16 + ",7.79"*16
    assert check_line(line) == (20, [80]*16, [151]*16)
    for bad in (line + ",0", line.replace("151.00", "150.00"), line[:-5] + "nan"):
        try:
            check_line(bad)
        except (ValueError, AssertionError):
            continue
        raise AssertionError("Bad sample passed")


def bench(port: str):
    """Stream neutral then tilted input, stop, and check for a stationary tail."""
    import serial
    with serial.Serial(port, 460800, timeout=0.03) as link:
        time.sleep(3)
        link.reset_input_buffer()
        link.write(b"W,broken\n" + b"x"*150 + b"\n")
        start = time.monotonic()
        seq = 0
        targets, tail = set(), set()
        previous = None
        samples = 0
        while (elapsed := time.monotonic() - start) < 5:
            if elapsed < 3 and elapsed >= seq * .02:
                pose = "1,0,0,0" if elapsed < 1 else "0.965926,0.258819,0,0"
                seq += 1
                link.write(f"W,{seq},{seq*20000},1,1,{pose}\n".encode())
            line = link.readline()
            if not line.startswith(b"S,"):
                continue
            stamp, target, current = check_line(line.decode("ascii"))
            if previous and 15 <= stamp - previous[0] <= 25:
                assert max(abs(a-b) for a,b in zip(current, previous[1])) <= 6.01
            previous = stamp, current
            samples += 1
            if 0.5 < elapsed < 3:
                targets.add(tuple(target))
            if elapsed > 4:
                tail.add(tuple(current))
        assert samples >= 100 and len(targets) > 1 and len(tail) == 1
        print(f"{samples} samples, {len(targets)} distinct targets")


if __name__ == "__main__":
    offline()
    if len(sys.argv) > 1:
        bench(sys.argv[1])
    print("Passed")
