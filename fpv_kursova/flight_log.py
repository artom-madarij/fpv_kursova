import csv
import math
import os
import time

PLAN_KEYS = ("length", "plan_ms", "expanded", "hv", "diag", "turns")


def total(plans, key):
    return sum(plan[key] for plan in plans)


def format_value(v):
    if isinstance(v, float):
        return f"{v:.3f}" if math.isfinite(v) else ""
    return v


class FlightLog:
    def __init__(self, run_id, scenario="default", safe_margin=0.0):
        self.run_id = run_id
        self.scenario = scenario
        self.safe_margin = safe_margin
        self.plans = []
        self.first_plans = []
        self.events = []
        self.wps = set()
        self.start_time = time.monotonic()

    def add_plan(self, metrics, wp=None):
        plan = {key: metrics[key] for key in PLAN_KEYS}
        self.plans.append(plan)
        if wp not in self.wps:
            self.wps.add(wp)
            self.first_plans.append(plan)

    def event(self, name, detail=""):
        self.events.append((round(time.monotonic() - self.start_time, 3), name, detail))

    def summary(self, success, mission_time, distance, replans, min_dist, errors, n_wp=5):
        row = {
            "run_id": self.run_id,
            "scenario": self.scenario,
            "safe_margin": self.safe_margin,
            "success": int(success),
            "mission_time_s": mission_time,
            "actual_distance_m": distance,
            "planned_length_m": total(self.plans, "length"),
            "plan_count": len(self.plans),
            "plan_time_ms_total": total(self.plans, "plan_ms"),
            "expanded_total": total(self.plans, "expanded"),
            "hv_steps": total(self.plans, "hv"),
            "diag_steps": total(self.plans, "diag"),
            "turns": total(self.plans, "turns"),
            "initial_planned_length_m": total(self.first_plans, "length"),
            "initial_plan_time_ms": total(self.first_plans, "plan_ms"),
            "initial_expanded": total(self.first_plans, "expanded"),
            "initial_hv_steps": total(self.first_plans, "hv"),
            "initial_diag_steps": total(self.first_plans, "diag"),
            "initial_turns": total(self.first_plans, "turns"),
            "replan_count": replans,
            "min_obstacle_dist_m": min_dist,
        }
        for i in range(max(n_wp, len(errors))):
            row[f"wp{i + 1}_err_m"] = errors[i] if i < len(errors) else math.nan
        row["mean_err_m"] = sum(errors) / len(errors) if errors else math.nan
        row["max_err_m"] = max(errors) if errors else math.nan
        return row

    def save(self, results_dir, row):
        run_dir = os.path.join(results_dir, self.run_id)
        os.makedirs(run_dir, exist_ok=True)
        with open(os.path.join(run_dir, "summary.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(row.keys())
            w.writerow([format_value(v) for v in row.values()])
        with open(os.path.join(run_dir, "events.csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "event", "detail"])
            w.writerows(self.events)
        return run_dir
