#!/usr/bin/env python3
import argparse
import subprocess
import sys


LENGTH = 0.9
WIDTH = 0.3
HEIGHT = 2.5


def box_sdf(name, x, y, sx=LENGTH, sy=WIDTH, height=HEIGHT):
    geom = f"<geometry><box><size>{sx} {sy} {height}</size></box></geometry>"
    return (
        f'<sdf version="1.9"><model name="{name}"><static>true</static>'
        f"<pose>{x} {y} {height / 2} 0 0 0</pose><link name=\"link\">"
        f'<collision name="collision">{geom}</collision>'
        f'<visual name="visual">{geom}<material><ambient>0.05 0.05 0.05 1</ambient>'
        f"<diffuse>0.05 0.05 0.05 1</diffuse></material></visual>"
        f"</link></model></sdf>"
    )


def gz_call(service, reqtype, req):
    cmd = ["gz", "service", "-s", service, "--reqtype", reqtype,
           "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        print(f"{service}: {res.stderr.strip()}", file=sys.stderr)
        return False
    return "true" in res.stdout.lower()


def spawn_box(x, y, name="dynamic_obstacle", world="maze", sx=LENGTH, sy=WIDTH, height=HEIGHT):
    sdf = box_sdf(name, x, y, sx, sy, height).replace('"', '\\"')
    return gz_call(f"/world/{world}/create", "gz.msgs.EntityFactory", f'sdf: "{sdf}"')


def remove_box(name="dynamic_obstacle", world="maze"):
    return gz_call(f"/world/{world}/remove", "gz.msgs.Entity", f'name: "{name}" type: MODEL')


def facing(drone, point, length, width):
    if abs(point[0] - drone[0]) > abs(point[1] - drone[1]):
        return width, length
    return length, width


def main(args=None):
    ap = argparse.ArgumentParser(description="Перешкода у світі Gazebo")
    ap.add_argument("x", nargs="?", type=float, default=-6.45)
    ap.add_argument("y", nargs="?", type=float, default=5.2)
    ap.add_argument("--name", default="dynamic_obstacle")
    ap.add_argument("--world", default="maze")
    ap.add_argument("--sx", type=float, default=LENGTH)
    ap.add_argument("--sy", type=float, default=WIDTH)
    ap.add_argument("--height", type=float, default=HEIGHT)
    ap.add_argument("--remove", action="store_true")
    a = ap.parse_args(args)
    if a.remove:
        ok = remove_box(a.name, a.world)
    else:
        ok = spawn_box(a.x, a.y, a.name, a.world, a.sx, a.sy, a.height)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
