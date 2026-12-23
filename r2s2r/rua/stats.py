"""Open-source benchmark success/failure statistics over recorded RUA episodes."""

from __future__ import annotations

import csv
import io
import json
import os
from datetime import datetime, timezone, timedelta
from pathlib import Path

TZ8 = timezone(timedelta(hours=8))


def _scan_errors(run_dir: Path, summary: dict):
    blobs = [str(e) for e in (summary.get("episode_errors") or [])]
    path = run_dir / "turns.jsonl"
    if path.exists():
        try:
            for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
                line = line.strip()
                if not line:
                    continue
                try:
                    turn = json.loads(line)
                except Exception:
                    continue
                if turn.get("error"):
                    blobs.append(str(turn.get("error")))
        except Exception:
            pass
    return "\n".join(blobs)


def _categorize(err_blob: str, end_reason: str, steps: int = 0) -> str:
    if "ik failed" in err_blob:
        return "ik_unreachable"
    if any(tok in err_blob for tok in ("TypeError", "ValueError", "AttributeError")):
        return "api_error"
    if end_reason in ("turn_limit", "step_limit") or steps >= 120:
        return "turn_or_step_limit"
    if end_reason in ("runner_error", "error"):
        return "runner_error"
    return "other"


def compute_benchmark_stats(records_dir) -> dict:
    records_dir = Path(records_dir)
    runs = []
    if records_dir.is_dir():
        for run_dir in sorted(records_dir.iterdir()):
            summary_path = run_dir / "summary.json"
            if not run_dir.is_dir() or not summary_path.exists():
                continue
            try:
                summary = json.loads(summary_path.read_text(encoding="utf-8", errors="replace"))
            except Exception:
                continue
            if summary.get("success") is None:
                continue  # pure manual recording
            turns = int(summary.get("turns") or 0)
            end_reason = str(summary.get("end_reason") or "")
            if turns == 0 and end_reason in ("", "not_started"):
                continue  # never actually started
            meta = {}
            meta_path = run_dir / "meta.json"
            if meta_path.exists():
                try:
                    meta = json.loads(meta_path.read_text(encoding="utf-8", errors="replace"))
                except Exception:
                    meta = {}
            success = bool(summary.get("success"))
            if not success and end_reason == "interrupted":
                status = "interrupted"
            elif success:
                status = "success"
            else:
                status = "failed"
            steps_val = int(summary.get("steps") or 0)
            failure_category = ""
            if status == "failed":
                failure_category = _categorize(_scan_errors(run_dir, summary), end_reason, steps=steps_val)
            runs.append({
                "run_id": str(summary.get("run_id") or run_dir.name),
                "task": str(summary.get("task") or meta.get("task") or "unknown"),
                "camera_mode": str(summary.get("camera_mode") or meta.get("camera_mode") or ""),
                "depth_mode": str(summary.get("depth_mode") or meta.get("depth_mode") or ""),
                "pose_source": str(summary.get("pose_source") or meta.get("pose_source") or ""),
                "instruction": str(summary.get("instruction") or meta.get("instruction") or ""),
                "status": status,
                "success": success,
                "turns": turns,
                "steps": int(summary.get("steps") or 0),
                "duration_s": round(float(summary.get("duration_s") or 0.0), 3),
                "avg_turn_latency_s": round(float(summary.get("avg_turn_latency_s") or 0.0), 3),
                "end_reason": end_reason,
                "failure_category": failure_category,
            })
    runs.sort(key=lambda r: r["run_id"], reverse=True)

    def _agg(rows):
        completed = [r for r in rows if r["status"] != "interrupted" and r["task"] != "unknown"]
        interrupted = [r for r in rows if r["status"] == "interrupted"]
        successes = [r for r in completed if r["status"] == "success"]
        failures = [r for r in completed if r["status"] == "failed"]

        def avg(key, rows2):
            vals = [r[key] for r in rows2]
            return round(sum(vals) / len(vals), 3) if vals else 0.0

        n = len(completed)
        return {
            "total_runs": len(rows),
            "interrupted_runs": len(interrupted),
            "completed_runs": n,
            "successes": len(successes),
            "failures": len(failures),
            "success_rate": round(len(successes) / n, 4) if n else 0.0,
            "failure_rate": round(1.0 - round(len(successes) / n, 4), 4) if n else 0.0,
            "avg_turns": avg("turns", completed),
            "avg_steps": avg("steps", completed),
            "avg_duration_s": avg("duration_s", completed),
            "avg_ok_turns": avg("turns", successes),
            "avg_ok_duration_s": avg("duration_s", successes),
        }

    overall = _agg(runs)

    def _group(key_fn, extra_fields):
        groups = {}
        for r in runs:
            groups.setdefault(key_fn(r), []).append(r)
        out = []
        for key in sorted(groups, key=str):
            rows = groups[key]
            agg = _agg(rows)
            agg.pop("total_runs", None)
            entry = {f: v for f, v in zip(extra_fields, key)}
            entry.update(agg)
            out.append(entry)
        return out

    by_task_mode = _group(
        lambda r: (r["task"], r["camera_mode"], r["depth_mode"]),
        ("task", "camera_mode", "depth_mode"))
    by_instruction = _group(
        lambda r: (r["task"], r["instruction"]),
        ("task", "instruction"))

    failure_causes = {}
    for r in runs:
        if r["status"] == "failed" and r["task"] != "unknown":
            failure_causes[r["failure_category"]] = failure_causes.get(r["failure_category"], 0) + 1

    return {
        "generated_at": datetime.now(TZ8).isoformat(timespec="seconds"),
        "overall": overall,
        "by_task_mode": by_task_mode,
        "by_instruction": by_instruction,
        "failure_causes": failure_causes,
        "runs": runs,
    }


def _csv_text(stats: dict) -> str:
    fields = ["run_id", "task", "camera_mode", "depth_mode", "pose_source", "instruction",
              "status", "success", "turns", "steps", "duration_s", "avg_turn_latency_s",
              "end_reason", "failure_category"]
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=fields)
    writer.writeheader()
    for r in sorted(stats["runs"], key=lambda x: x["run_id"]):
        writer.writerow({k: r.get(k, "") for k in fields})
    return buf.getvalue()


def _pct(x):
    return f"{100.0 * x:.2f}%"


def _md_text(stats: dict) -> str:
    o = stats["overall"]
    lines = [
        "# RUA Benchmark Statistics",
        "",
        f"Generated at: {stats['generated_at']}",
        "",
        "## Overall",
        "",
        "| metric | value |",
        "|---|---|",
        f"| total runs (incl. interrupted) | {o['total_runs']} |",
        f"| completed autonomous runs | {o['completed_runs']} |",
        f"| successes | {o['successes']} |",
        f"| failures | {o['failures']} |",
        f"| manually interrupted | {o['interrupted_runs']} |",
        f"| success rate | {_pct(o['success_rate'])} |",
        f"| failure rate | {_pct(o['failure_rate'])} |",
        f"| avg turns | {o['avg_turns']} |",
        f"| avg steps | {o['avg_steps']} |",
        f"| avg duration (s) | {o['avg_duration_s']} |",
        f"| avg turns (successful) | {o['avg_ok_turns']} |",
        f"| avg duration (successful, s) | {o['avg_ok_duration_s']} |",
        "",
        "## By task x camera mode x depth mode",
        "",
        "| task | camera | depth | completed | interrupted | success | failure | success rate | avg turns | avg duration (s) | avg ok turns | avg ok duration (s) |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for g in stats["by_task_mode"]:
        lines.append(
            f"| {g['task']} | {g['camera_mode']} | {g['depth_mode']} | {g['completed_runs']} | "
            f"{g['interrupted_runs']} | {g['successes']} | {g['failures']} | {_pct(g['success_rate'])} | "
            f"{g['avg_turns']} | {g['avg_duration_s']} | {g['avg_ok_turns']} | {g['avg_ok_duration_s']} |")
    lines += [
        "",
        "## By instruction",
        "",
        "| task | instruction | completed | interrupted | success | failure | success rate | avg turns | avg duration (s) |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for g in stats["by_instruction"]:
        lines.append(
            f"| {g['task']} | {g['instruction']} | {g['completed_runs']} | {g['interrupted_runs']} | "
            f"{g['successes']} | {g['failures']} | {_pct(g['success_rate'])} | {g['avg_turns']} | {g['avg_duration_s']} |")
    lines += [
        "",
        "## Failure causes",
        "",
        "| category | count |",
        "|---|---|",
    ]
    if stats["failure_causes"]:
        for cat in sorted(stats["failure_causes"]):
            lines.append(f"| {cat} | {stats['failure_causes'][cat]} |")
    else:
        lines.append("| (none) | 0 |")
    lines += [
        "",
        "## Runs",
        "",
        "| run_id | task | instruction | status | turns | steps | duration (s) | end_reason | failure_category |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for r in stats["runs"]:
        lines.append(
            f"| {r['run_id']} | {r['task']} | {r['instruction']} | {r['status']} | {r['turns']} | "
            f"{r['steps']} | {r['duration_s']} | {r['end_reason']} | {r['failure_category']} |")
    lines.append("")
    return "\n".join(lines)


def _atomic_write(path: Path, text: str):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def write_benchmark_stats(records_dir) -> dict:
    records_dir = Path(records_dir)
    stats = compute_benchmark_stats(records_dir)
    _atomic_write(records_dir / "benchmark_stats.json",
                json.dumps(stats, ensure_ascii=False, indent=2))
    _atomic_write(records_dir / "benchmark_stats.csv", _csv_text(stats))
    _atomic_write(records_dir / "benchmark_stats.md", _md_text(stats))
    return stats
