#!/usr/bin/env python3
"""FOC 자동 시험: 보드에 시험 명령을 보내고 로그를 받아 CSV와 그래프로 저장"""
import argparse
import csv
import json
import math
import statistics
import struct
import sys
import time
import zlib
from pathlib import Path

# auto_test.h의 FOC_Log_t와 같은 순서 (80바이트)
RECORD = struct.Struct("<IH2x18f")
FIELDS = ("timestamp", "raw_angle", "rpm", "iq_ref", "id", "iq",
          "electrical_angle", "vd", "vq", "rpm_ref", "id_avg", "iq_avg",
          "iq_ff", "speed_integral", "speed_error", "speed_dt",
          "position_ref", "position_deg", "position_error", "position_speed_ref")
LABELS = {1: "30rpm_forward", 2: "30rpm_reverse", 3: "100rpm_forward",
          4: "100rpm_reverse", 5: "200rpm_forward", 6: "200rpm_reverse",
          7: "position_forward", 8: "position_reverse"}
# 위치 시험은 원점 기준 -82도 -> +82도, 이동 164도 (auto_test.c의 AUTO_POSITION_HALF와 같은 값)
TARGETS = {1: 30, 2: -30, 3: 100, 4: -100, 5: 200, 6: -200, 7: 82, 8: -82}
CLOCK = 180_000_000
assert RECORD.size == 80

def read_exact(port, size, deadline):
    data = bytearray()
    while len(data) < size:
        if time.monotonic() > deadline:
            raise TimeoutError(f"Data timeout: {len(data)}/{size} bytes")
        data.extend(port.read(min(size - len(data), 4096)))
    return bytes(data)

def read_line(port, timeout, heartbeat=False):
    deadline, next_ping = time.monotonic()+timeout, time.monotonic()+0.25
    data = bytearray()
    while time.monotonic() < deadline:
        if heartbeat and time.monotonic() >= next_ping:
            port.write(b"K\n")
            next_ping = time.monotonic()+0.25
        x = port.read(1)
        if x == b"\n":
            return data.decode("ascii", errors="strict").strip()
        data.extend(x)
        if len(data) > 200:
            raise RuntimeError("Invalid firmware response")
    raise TimeoutError("Firmware response timeout")

def capture(port, code):
    port.write(f"RUN {code}\n".encode("ascii"))
    # 정지 확인 12초 + 시작 위치 이동 15초 + 기록 18초 + 정지 10초
    line = read_line(port, 70, heartbeat=True)
    parts = line.split()
    if len(parts) != 6 or parts[0] != "DATA":
        raise RuntimeError(f"Test rejected: {line}")
    received, status, count, origin_md, reason = int(parts[1]), parts[2], int(parts[3]), int(parts[4]), int(parts[5])
    if received != code or not 0 <= count <= 1024:
        raise RuntimeError(f"Bad frame header: {line}")
    data = read_exact(port, count * RECORD.size, time.monotonic()+35)
    crc, = struct.unpack("<I", read_exact(port, 4, time.monotonic()+5))
    if zlib.crc32(data) & 0xffffffff != crc:
        raise RuntimeError("CRC mismatch; data rejected, no further test started")
    return data, {"command": code, "name": LABELS[code], "status": status,
                  "count": count, "origin_deg": origin_md/1000,
                  "fault_reason": reason, "crc32": f"{crc:08x}",
                  "record_bytes": 80, "clock_hz": CLOCK}

def decode(data):
    rows = [dict(zip(FIELDS, row)) for row in RECORD.iter_unpack(data)]
    elapsed, previous = 0, None
    for row in rows:
        if previous is not None:
            elapsed += (row["timestamp"] - previous) % (1 << 32)
        previous = row["timestamp"]
        row["time_s"] = elapsed / CLOCK
    return rows

def settling_time(selected, target, tolerance):
    """범위에 들어온 뒤 끝까지 벗어나지 않은 시간. 마지막 1초 안에 들어오면 미정착"""
    outside = [i for i,r in enumerate(selected) if abs(r["position_deg"]-target) > tolerance]
    index = outside[-1]+1 if outside else 0
    if index < len(selected) and selected[-1]["time_s"]-selected[index]["time_s"] >= 1:
        return selected[index]["time_s"] - selected[0]["time_s"]
    return None

def arrival(selected, target, direction):
    """도착할 때 지나친 각도와, 한 번 되돌아온 뒤 가장 크게 벗어난 각도"""
    past = [(r["position_deg"]-target)*direction for r in selected]
    start = next((i for i,p in enumerate(past) if p >= 0), None)
    if start is None:
        return 0.0, None
    end = next((i for i in range(start, len(past)) if past[i] < 0), len(past))
    after = [abs(p) for p in past[end:]]
    return max(past[start:end]), max(after) if after else None

def analyze(rows, metadata):
    code = metadata["command"]
    result = {**metadata, "target": TARGETS[code], "units": "RPM" if code <= 6 else "deg",
              "step_time_s": None, "rise_time_s": None,
              "settling_time_s": None, "overshoot_pct": None,
              "final_mean": None, "final_error_abs": None,
              "final_std": None, "final_iq_rmse_a": None, "settled": False,
              "move_deg": None, "overshoot_deg": None, "after_arrival_max_deg": None,
              "settling_0p5deg_s": None, "settling_1deg_s": None, "settling_2deg_s": None,
              "analysis_valid": False}
    if metadata["status"] != "OK" or len(rows) < 20:
        return result
    refkey, valkey = ("rpm_ref", "rpm") if code <= 6 else ("position_ref", "position_deg")
    target = TARGETS[code] + (metadata["origin_deg"] if code > 6 else 0)
    ref0 = rows[0][refkey]
    direction = 1 if target > ref0 else -1
    amplitude = abs(target - ref0)
    if amplitude < 1:
        return result
    step = next((i for i, r in enumerate(rows) if abs(r[refkey] - target) < 0.02), None)
    if step is None or step < 1:
        return result
    selected = rows[step:]
    if len(selected) < 10 or not all(math.isfinite(r[k]) for r in selected for k in (valkey, "iq", "iq_ref")):
        return result
    t0 = selected[0]["time_s"]
    progress = [(r[valkey]-ref0)*direction/amplitude for r in selected]
    t10 = next((r["time_s"] for r,p in zip(selected,progress) if p >= .1), None)
    t90 = next((r["time_s"] for r,p in zip(selected,progress) if p >= .9), None)
    tolerance = max(2, abs(target)*.05) if code <= 6 else 2
    # 범위에 들어온 뒤 끝까지 벗어나지 않아야 정착으로 봄
    outside = [i for i,r in enumerate(selected) if abs(r[valkey]-target) > tolerance]
    settle_index = outside[-1]+1 if outside else 0
    settle = None
    if settle_index < len(selected) and selected[-1]["time_s"]-selected[settle_index]["time_s"] >= 1:
        settle = selected[settle_index]["time_s"] - t0
    final = [r for r in selected if r["time_s"] >= selected[-1]["time_s"]-2.0]
    vals = [r[valkey] for r in final]
    result.update(analysis_valid=True, step_time_s=t0,
                  rise_time_s=None if t10 is None or t90 is None else t90-t10,
                  settling_time_s=settle, settled=settle is not None,
                  overshoot_pct=max(0,(max(progress)-1)*100),
                  final_mean=statistics.fmean(vals) - (metadata["origin_deg"] if code > 6 else 0),
                  final_error_abs=statistics.fmean(abs(v-target) for v in vals),
                  final_std=statistics.pstdev(vals),
                  final_iq_rmse_a=math.sqrt(statistics.fmean((r["iq"]-r["iq_ref"])**2 for r in final)))
    if code > 6:
        over, after = arrival(selected, target, direction)
        result.update(move_deg=amplitude, overshoot_deg=over, after_arrival_max_deg=after,
                      settling_0p5deg_s=settling_time(selected, target, 0.5),
                      settling_1deg_s=settling_time(selected, target, 1.0),
                      settling_2deg_s=settling_time(selected, target, 2.0))
    return result

def print_position_result(results):
    rows = [r for r in results if r["command"] > 6 and r["analysis_valid"]]
    if not rows:
        return
    show = lambda v: "미정착" if v is None else f"{v:.2f}s"
    print("\n위치 시험 결과")
    for r in rows:
        print(f"  {r['file']}: 이동 {r['move_deg']:.0f}도, 오버슈트 {r['overshoot_deg']:.2f}도, "
              f"평균 오차 {r['final_error_abs']:.2f}도, 정착 ±0.5도 {show(r['settling_0p5deg_s'])} / "
              f"±1도 {show(r['settling_1deg_s'])} / ±2도 {show(r['settling_2deg_s'])}")
    over = [r["overshoot_deg"] for r in rows]
    print(f"  {len(rows)}회: 오버슈트 중앙값 {statistics.median(over):.2f}도 "
          f"({min(over):.2f}~{max(over):.2f}), "
          f"평균 오차 {statistics.fmean(r['final_error_abs'] for r in rows):.2f}도")

def save_capture(folder, name, data, metadata):
    stem = folder/name
    stem.with_suffix(".bin").write_bytes(data)
    stem.with_suffix(".json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    rows = decode(data)
    with stem.with_suffix(".csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=("time_s", *FIELDS))
        writer.writeheader()
        writer.writerows(rows)
    result = analyze(rows,metadata)
    if rows:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            t = [r["time_s"] for r in rows]
            fig, axes = plt.subplots(2 if metadata["command"]<=6 else 3, 1, figsize=(10,6.5), sharex=True)
            axes[0].plot(t,[r["rpm"] for r in rows],label="RPM",lw=.8)
            axes[0].plot(t,[r["rpm_ref"] for r in rows],label="RPM ref",lw=1.2)
            axes[0].set_ylabel("RPM")
            axes[1].plot(t,[r["iq_ref"] for r in rows],label="Iq ref",lw=1.2)
            axes[1].plot(t,[r["iq"] for r in rows],label="Iq",alpha=.65,lw=.8)
            axes[1].plot(t,[r["id"] for r in rows],label="Id",lw=.7)
            axes[1].set_ylabel("A")
            if metadata["command"] > 6:
                origin = metadata["origin_deg"]
                axes[2].plot(t,[r["position_deg"]-origin for r in rows],label="Position",lw=1)
                axes[2].plot(t,[r["position_ref"]-origin for r in rows],label="Position ref",lw=1.2)
                axes[2].set_ylabel("deg (relative)")
            for ax in axes:
                ax.grid(alpha=.25); ax.legend(loc="best")
                if result["step_time_s"] is not None:
                    ax.axvline(result["step_time_s"], color="gray", ls=":")
            axes[-1].set_xlabel("Time (s)")
            fig.suptitle(f"{name} — {metadata['status']}")
            fig.tight_layout()
            fig.savefig(stem.with_suffix(".png"),dpi=160)
            plt.close(fig)
        except ImportError:
            print("matplotlib not installed: BIN/CSV/JSON saved; plot skipped.")
        except Exception as exc:
            print(f"Plot skipped: {exc}",file=sys.stderr)
    return result

def write_summary(folder, results):
    if results:
        with (folder/"summary.csv").open("w", newline="", encoding="utf-8-sig") as f:
            writer=csv.DictWriter(f, fieldnames=list(results[0]))
            writer.writeheader()
            writer.writerows(results)
        with (folder/"summary_group.csv").open("w", newline="", encoding="utf-8-sig") as f:
            cols = ["name","target","units","total","valid","settled",
                    "mean_rise_time_s","mean_settling_time_s","mean_overshoot_pct",
                    "mean_final_error_abs","mean_final_std","mean_final_iq_rmse_a"]
            writer=csv.DictWriter(f,fieldnames=cols)
            writer.writeheader()
            for code in sorted({r["command"] for r in results}):
                subset=[r for r in results if r["command"]==code]
                valid=[r for r in subset if r["analysis_valid"]]
                row={"name":LABELS[code],"target":TARGETS[code],
                     "units":"RPM" if code<=6 else "deg","total":len(subset),
                     "valid":len(valid),"settled":sum(r["settled"] for r in valid)}
                for key in ("rise_time_s","settling_time_s","overshoot_pct",
                            "final_error_abs","final_std","final_iq_rmse_a"):
                    v=[r[key] for r in valid if r[key] is not None]
                    row["mean_"+key]=statistics.fmean(v) if v else None
                writer.writerow(row)

def plan(suite, repeats):
    ids = {"smoke": [1], "speed": [1,2,3,4,5,6],
           "position": [7,8], "all": list(range(1,9))}[suite]
    # 정방향, 역방향을 번갈아 시험하고 위치는 마지막
    if suite == "all":
        return [(i,r) for group in ([1,2],[3,4],[5,6],[7,8]) for r in range(1,repeats+1) for i in group]
    groups = [ids[j:j+2] for j in range(0,len(ids),2)]
    return [(i,r) for group in groups for r in range(1,repeats+1) for i in group]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list",action="store_true",help="list serial ports (does not move motor)")
    parser.add_argument("--port",help="e.g. COM5")
    parser.add_argument("--suite",choices=("smoke","speed","position","all"),default="smoke")
    parser.add_argument("--repeats",type=int,default=1)
    parser.add_argument("--out",type=Path,default=Path("results"))
    parser.add_argument("--arm",action="store_true",help="explicitly allow motor motion; interactive confirmation also required")
    args=parser.parse_args()
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.exit(2,"Install dependencies: py -m pip install pyserial matplotlib\n")
    if args.list:
        for p in list_ports.comports(): print(f"{p.device}: {p.description}")
        return 0
    if not args.port or not args.arm or args.repeats not in range(1,4):
        parser.error("Use --port COMx --arm and --repeats 1..3; try --list first")
    runs=plan(args.suite,args.repeats)
    print(f"Planned {len(runs)} tests: "+", ".join(f"{LABELS[i]}#{r}" for i,r in runs))
    print("Bench only: secure the unloaded motor, clear rotating parts, enable supply current limit and keep power cutoff accessible. Stay present.")
    if input("Type RUN to permit motion: ").strip() != "RUN":
        print("Cancelled; no run command sent.")
        return 1
    folder=args.out/time.strftime("%Y%m%d_%H%M%S")
    folder.mkdir(parents=True,exist_ok=False)
    results=[]
    with serial.Serial(args.port,115200,timeout=.08,write_timeout=.5) as port:
        try:
            port.reset_input_buffer()
            port.write(b"HELLO\n")
            if (reply:=read_line(port,5)) != "FOCAUTO 1 READY":
                raise RuntimeError(f"MCU not ready: {reply}. Stop any manual run; wait for initial calibration. After a failed auto test, inspect and reset.")
            for i,r in runs:
                name=f"FOC_{LABELS[i]}_{r}"
                print(f"Running {name}...",flush=True)
                data, metadata=capture(port,i)
                metadata["repeat"]=r
                result=save_capture(folder,name,data,metadata)
                results.append({"file":name,**result})
                write_summary(folder,results)
                print(f"  {metadata['status']}; {metadata['count']} records; saved",flush=True)
                if metadata["status"] != "OK":
                    raise RuntimeError(f"MCU aborted: {metadata['status']} (fault reason {metadata['fault_reason']}). No later tests will start.")
            print_position_result(results)
            print(f"Done: {folder.resolve()}")
            return 0
        except (KeyboardInterrupt, Exception) as exc:
            print(f"Stopped: {exc}",file=sys.stderr)
            try: port.write(b"X\n")
            except Exception: pass
            # X가 전달되지 않아도 연결이 끊기면 보드가 스스로 정지함
            time.sleep(1.4)
            print("Check motor is stopped. If not, cut motor supply immediately. Logs already saved remain in "+str(folder),file=sys.stderr)
            return 1

if __name__ == "__main__":
    raise SystemExit(main())
