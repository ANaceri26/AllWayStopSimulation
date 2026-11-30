"""Generate and check the four-way stop OpenDRIVE road used for the RoadRunner replay.

    python make_intersection_xodr.py            # writes intersection.xodr next to this file and checks it
    python make_intersection_xodr.py --check    # only checks the existing file

Geometry matches aws_params.m defaults (lane width w = 3.5 m, stop line b = 6 m from the
centre, one lane per direction, right-hand traffic) and the car paths in aws_path.m.
Standard library only.
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
W, B, ARM = 3.5, 6.0, 46.0          # lane width, stop line distance, arm length (2 m past P.L = 50)
L_APPROACH, L_OUT, DS = 50.0, 35.0, 0.25   # aws_params: P.L, P.Lout, P.ds
CAR_LEN, CAR_WID = 4.5, 1.8
TURNS = {"S": 2, "R": 1, "L": 3}    # approach offset of the exit arm for each movement


def rot(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return x * c - y * s, x * s + y * c


# ---------------------------------------------------------------- road model
def arm(a):
    """Arm a (0 S, 1 E, 2 N, 3 W): reference line runs outward from the stop line.
    Lane -1 (right of reference) = outgoing traffic, lane +1 = incoming traffic."""
    x, y = rot(0.0, -B, a * math.pi / 2)
    return dict(id=a + 1, x=x, y=y, hdg=-math.pi / 2 + a * math.pi / 2, length=ARM, curv=0.0)


def connector(a, turn):
    x, y = rot(0.0, -B, a * math.pi / 2)
    hdg = math.pi / 2 + a * math.pi / 2
    if turn == "S":
        return dict(x=x, y=y, hdg=hdg, length=2 * B, curv=0.0)
    k = -1.0 / B if turn == "R" else 1.0 / B
    return dict(x=x, y=y, hdg=hdg, length=B * math.pi / 2, curv=k)


def ref_pose(g, s):
    """Point and heading on a line/arc reference geometry at arc length s."""
    if g["curv"] == 0.0:
        return g["x"] + s * math.cos(g["hdg"]), g["y"] + s * math.sin(g["hdg"]), g["hdg"]
    k = g["curv"]
    h = g["hdg"] + k * s
    return (g["x"] + (math.sin(h) - math.sin(g["hdg"])) / k,
            g["y"] - (math.cos(h) - math.cos(g["hdg"])) / k, h)


def fmt(v):
    return f"{v:.10f}".rstrip("0").rstrip(".") if abs(v) > 1e-12 else "0"


# ---------------------------------------------------------------- XML writer
def geometry_xml(g):
    shape = "<line/>" if g["curv"] == 0.0 else f'<arc curvature="{fmt(g["curv"])}"/>'
    return (f'<planView><geometry s="0" x="{fmt(g["x"])}" y="{fmt(g["y"])}" hdg="{fmt(g["hdg"])}" '
            f'length="{fmt(g["length"])}">{shape}</geometry></planView>')


def mark(kind, color):
    return f'<roadMark sOffset="0" type="{kind}" weight="standard" color="{color}" width="0.12"/>'


def lane(lid, link="", rm=""):
    return (f'<lane id="{lid}" type="driving" level="false"><link>{link}</link>'
            f'<width sOffset="0" a="{fmt(W)}" b="0" c="0" d="0"/>{rm}</lane>')


def build():
    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           '<OpenDRIVE>',
           f'<header revMajor="1" revMinor="4" name="All-way stop intersection" version="1.0" '
           f'date="2026-11-30" north="{fmt(B + ARM)}" south="{fmt(-B - ARM)}" east="{fmt(B + ARM)}" '
           f'west="{fmt(-B - ARM)}"/>']
    junction_id = 100
    obj_id = 500
    for a in range(4):                                   # four arms
        g = arm(a)
        out.append(f'<road name="Arm{"SENW"[a]}" length="{fmt(ARM)}" id="{g["id"]}" junction="-1">')
        out.append(f'<link><predecessor elementType="junction" elementId="{junction_id}"/></link>')
        out.append('<type s="0" type="town"><speed max="50" unit="km/h"/></type>')
        out.append(geometry_xml(g))
        out.append('<elevationProfile><elevation s="0" a="0" b="0" c="0" d="0"/></elevationProfile>'
                   '<lateralProfile/>')
        out.append('<lanes><laneOffset s="0" a="0" b="0" c="0" d="0"/><laneSection s="0">'
                   f'<left>{lane(1, rm=mark("solid", "white"))}</left>'
                   f'<center><lane id="0" type="none" level="false"><link/>{mark("solid", "yellow")}</lane></center>'
                   f'<right>{lane(-1, rm=mark("solid", "white"))}</right></laneSection></lanes>')
        # stop sign for incoming traffic (lane +1 drives towards s = 0), on that traffic's right
        obj_id += 1
        out.append(f'<objects/><signals><signal s="0.3" t="{fmt(W + 1.2)}" id="{obj_id}" name="Stop" '
                   'dynamic="no" orientation="-" zOffset="1.5" country="USA" type="R1-1" subtype="-1" '
                   'value="-1" height="0.75" width="0.75"/></signals>')
        out.append('</road>')

    conns = []
    rid = 10
    conn_lane = lane(-1, link='<predecessor id="1"/><successor id="-1"/>', rm=mark("none", "standard"))
    for a in range(4):                                   # twelve connecting roads
        for turn, off in TURNS.items():
            rid += 1
            g = connector(a, turn)
            dest = (a + off) % 4
            conns.append((rid, a + 1, dest + 1))
            out.append(f'<road name="Conn{"SENW"[a]}{turn}" length="{fmt(g["length"])}" id="{rid}" '
                       f'junction="{junction_id}">')
            out.append(f'<link><predecessor elementType="road" elementId="{a + 1}" contactPoint="start"/>'
                       f'<successor elementType="road" elementId="{dest + 1}" contactPoint="start"/></link>')
            out.append('<type s="0" type="town"><speed max="50" unit="km/h"/></type>')
            out.append(geometry_xml(g))
            out.append('<elevationProfile><elevation s="0" a="0" b="0" c="0" d="0"/></elevationProfile>'
                       '<lateralProfile/>')
            out.append('<lanes><laneOffset s="0" a="0" b="0" c="0" d="0"/><laneSection s="0">'
                       f'<center><lane id="0" type="none" level="false"><link/>{mark("none", "standard")}</lane></center>'
                       f'<right>{conn_lane}</right>'
                       '</laneSection></lanes>')
            if turn == "S":
                # zebra crosswalk across this approach, 4.7 m from the centre (where the
                # 'pedestrian' scenario walks), spanning both lanes of the arm
                obj_id += 1
                s0 = B - 4.7
                out.append(f'<objects><object type="crosswalk" name="Crosswalk" id="{obj_id}" s="{fmt(s0)}" '
                           f't="0" zOffset="0" validLength="0" orientation="none" hdg="0" pitch="0" roll="0" '
                           f'length="1.6" width="{fmt(2 * W)}">'
                           '<outline>'
                           + "".join(f'<cornerLocal u="{fmt(u)}" v="{fmt(v)}" z="0" height="0"/>'
                                     for u, v in ((-0.8, -W), (0.8, -W), (0.8, W), (-0.8, W)))
                           + '</outline></object></objects>')
            out.append('</road>')

    out.append(f'<junction name="AllWayStop" id="{junction_id}">')
    for cid, (rid_, inc, _) in enumerate(conns, start=1):
        out.append(f'<connection id="{cid}" incomingRoad="{inc}" connectingRoad="{rid_}" contactPoint="start">'
                   '<laneLink from="1" to="-1"/></connection>')
    out.append('</junction>')
    out.append('</OpenDRIVE>')
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------- checks
def aws_path(approach, turn):
    """Python copy of aws_path.m (centre line points of one movement)."""
    w, b, L, ds = W, B, L_APPROACH, DS
    n1 = round((L - b) / ds)
    pts = [(w / 2, -L + (L - b) * i / n1) for i in range(n1 + 1)]
    if turn == "S":
        nb = round(2 * b / ds)
        seg2 = [(w / 2, -b + 2 * b * i / nb) for i in range(1, nb + 1)]
        d = (0, 1)
    elif turn == "R":
        r = b - w / 2
        nb = math.ceil(r * math.pi / 2 / ds)
        th = [math.pi + (math.pi / 2 - math.pi) * i / nb for i in range(1, nb + 1)]
        seg2 = [(b + r * math.cos(t), -b + r * math.sin(t)) for t in th]
        d = (1, 0)
    else:
        r = b + w / 2
        nb = math.ceil(r * math.pi / 2 / ds)
        th = [(math.pi / 2) * i / nb for i in range(1, nb + 1)]
        seg2 = [(-b + r * math.cos(t), -b + r * math.sin(t)) for t in th]
        d = (-1, 0)
    n3 = round(L_OUT / ds)
    ex, ey = seg2[-1]
    seg3 = [(ex + i * ds * d[0], ey + i * ds * d[1]) for i in range(1, n3 + 1)]
    return [rot(x, y, approach * math.pi / 2) for x, y in pts + seg2 + seg3]


def parse_roads(text):
    root = ET.fromstring(text)
    roads = []
    for r in root.findall("road"):
        g = r.find("planView/geometry")
        arc = g.find("arc")
        geo = dict(x=float(g.get("x")), y=float(g.get("y")), hdg=float(g.get("hdg")),
                   length=float(g.get("length")), curv=float(arc.get("curvature")) if arc is not None else 0.0)
        left = len(r.findall("lanes/laneSection/left/lane")) * W
        right = len(r.findall("lanes/laneSection/right/lane")) * W
        link = r.find("link")
        pre = link.find("predecessor") if link is not None else None
        suc = link.find("successor") if link is not None else None
        roads.append(dict(id=r.get("id"), name=r.get("name"), geo=geo, left=left, right=right,
                          pre=pre.attrib if pre is not None else None,
                          suc=suc.attrib if suc is not None else None))
    return root, roads


def on_road(px, py, roads):
    """True if (px, py) lies on a driving lane of any road (line/arc projection)."""
    for rd in roads:
        g = rd["geo"]
        if g["curv"] == 0.0:
            dx, dy = px - g["x"], py - g["y"]
            s = dx * math.cos(g["hdg"]) + dy * math.sin(g["hdg"])
            t = -dx * math.sin(g["hdg"]) + dy * math.cos(g["hdg"])
        else:
            k = g["curv"]
            cx, cy = g["x"] - math.sin(g["hdg"]) / k, g["y"] + math.cos(g["hdg"]) / k
            r0 = 1 / abs(k)
            ang = math.atan2(py - cy, px - cx)
            ang0 = math.atan2(g["y"] - cy, g["x"] - cx)
            sweep = (ang - ang0) if k > 0 else (ang0 - ang)
            sweep = (sweep + math.pi) % (2 * math.pi) - math.pi
            s = sweep * r0
            dist = math.hypot(px - cx, py - cy)
            t = (r0 - dist) if k > 0 else (dist - r0)
        if -1e-6 <= s <= g["length"] + 1e-6 and -rd["right"] - 1e-6 <= t <= rd["left"] + 1e-6:
            return True
    return False


def check(text):
    root, roads = parse_roads(text)
    by_id = {r["id"]: r for r in roads}
    problems = []
    assert len(roads) == 16, f"expected 16 roads, got {len(roads)}"
    assert len(root.findall("junction/connection")) == 12
    # connecting roads start where their incoming arm starts (opposite heading) and end on the exit arm
    for rd in roads:
        if rd["name"].startswith("Conn"):
            pre, suc = by_id[rd["pre"]["elementId"]]["geo"], by_id[rd["suc"]["elementId"]]["geo"]
            x0, y0, h0 = ref_pose(rd["geo"], 0)
            x1, y1, h1 = ref_pose(rd["geo"], rd["geo"]["length"])
            if math.hypot(x0 - pre["x"], y0 - pre["y"]) > 1e-4 or abs(math.cos(h0 - pre["hdg"]) + 1) > 1e-9:
                problems.append(f"{rd['name']} start does not meet its incoming arm")
            if math.hypot(x1 - suc["x"], y1 - suc["y"]) > 1e-4 or abs(math.cos(h1 - suc["hdg"]) - 1) > 1e-9:
                problems.append(f"{rd['name']} end does not meet its exit arm")
    # every car centre point of every movement is on a driving lane; report how far body corners overhang
    worst_corner = 0.0
    n_pts = 0
    for a in range(4):
        for turn in "SLR":
            pts = aws_path(a, turn)
            for i, (x, y) in enumerate(pts):
                n_pts += 1
                if not on_road(x, y, roads):
                    problems.append(f"approach {a} turn {turn}: centre point {i} ({x:.2f}, {y:.2f}) is off the road")
                    break
                j0, j1 = max(i - 2, 0), min(i + 2, len(pts) - 1)
                yaw = math.atan2(pts[j1][1] - pts[j0][1], pts[j1][0] - pts[j0][0])
                for u, v in ((CAR_LEN / 2, CAR_WID / 2), (CAR_LEN / 2, -CAR_WID / 2),
                             (-CAR_LEN / 2, CAR_WID / 2), (-CAR_LEN / 2, -CAR_WID / 2)):
                    cx = x + u * math.cos(yaw) - v * math.sin(yaw)
                    cy = y + u * math.sin(yaw) + v * math.cos(yaw)
                    if not on_road(cx, cy, roads):
                        # how far the corner must move towards the car centre to be back on asphalt
                        f = next((k * 0.02 for k in range(1, 101)
                                  if on_road(cx + (x - cx) * k * 0.02 / math.hypot(x - cx, y - cy),
                                             cy + (y - cy) * k * 0.02 / math.hypot(x - cx, y - cy), roads)), 2.0)
                        worst_corner = max(worst_corner, f)
    return problems, n_pts, worst_corner


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="only check the existing file")
    ap.add_argument("--out", default=os.path.join(HERE, "intersection.xodr"))
    args = ap.parse_args()
    if not args.check:
        with open(args.out, "w", encoding="utf-8", newline="\n") as f:
            f.write(build())
        print(f"wrote {args.out}")
    with open(args.out, encoding="utf-8") as f:
        problems, n_pts, worst = check(f.read())
    for p in problems:
        print("PROBLEM:", p)
    print(f"checked 16 roads, 12 junction connections, {n_pts} car path points; "
          f"worst car-corner overhang past the lane edge: {worst:.2f} m")
    sys.exit(1 if problems else 0)


if __name__ == "__main__":
    main()
