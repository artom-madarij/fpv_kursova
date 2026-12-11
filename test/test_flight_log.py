import csv
import math
import os

import pytest

from fpv_kursova.flight_log import FlightLog


def summary(log, **kw):
    args = dict(success=True, mission_time=42.0, distance=12.5, replans=1, min_dist=0.5,
                errors=[0.1, 0.2], n_wp=5)
    args.update(kw)
    return log.summary(**args)


def test_summary_totals_and_waypoint_errors():
    log = FlightLog("r1", "t2", 0.7)
    log.add_plan({"length": 3.0, "plan_ms": 10.0, "expanded": 100, "hv": 8, "diag": 1, "turns": 2})
    log.add_plan({"length": 2.0, "plan_ms": 5.0, "expanded": 50, "hv": 4, "diag": 0, "turns": 1})
    row = summary(log)
    assert row["planned_length_m"] == 5.0 and row["plan_count"] == 2
    assert row["expanded_total"] == 150 and row["hv_steps"] == 12 and row["turns"] == 3
    assert row["wp1_err_m"] == 0.1 and math.isnan(row["wp5_err_m"])
    assert row["mean_err_m"] == pytest.approx(0.15) and row["max_err_m"] == 0.2
    assert row["success"] == 1 and row["safe_margin"] == 0.7


def test_initial_route_counts_first_plan_per_waypoint():
    log = FlightLog("r3")
    plan = {"plan_ms": 1.0, "diag": 0}
    log.add_plan({**plan, "length": 9.0, "expanded": 900, "hv": 180, "turns": 6}, wp=1)
    log.add_plan({**plan, "length": 13.5, "expanded": 2000, "hv": 270, "turns": 8}, wp=1)
    log.add_plan({**plan, "length": 2.5, "expanded": 100, "hv": 50, "turns": 1}, wp=2)
    row = summary(log, errors=[])
    assert row["planned_length_m"] == pytest.approx(25.0)
    assert row["initial_planned_length_m"] == pytest.approx(11.5)
    assert (row["initial_hv_steps"], row["initial_turns"], row["initial_expanded"]) == \
        (230, 7, 1000)
    assert row["success"] == 1 and math.isnan(row["mean_err_m"])


def test_save_writes_both_csv(tmp_path):
    log = FlightLog("run_a", "t5", 0.6)
    log.event("mission_start")
    log.event("replan", "obstacle on path")
    run_dir = log.save(str(tmp_path), summary(log, min_dist=math.inf))
    assert run_dir == os.path.join(str(tmp_path), "run_a")
    header, values = list(csv.reader(open(os.path.join(run_dir, "summary.csv"))))
    rec = dict(zip(header, values))
    assert rec["scenario"] == "t5" and rec["min_obstacle_dist_m"] == "" and rec["wp3_err_m"] == ""
    events = list(csv.reader(open(os.path.join(run_dir, "events.csv"))))
    assert events[0] == ["t_s", "event", "detail"]
    assert [e[1] for e in events[1:]] == ["mission_start", "replan"]
