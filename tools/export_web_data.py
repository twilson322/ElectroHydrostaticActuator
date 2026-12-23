"""Writes the actuator page's data, its registry entry and README.md from the saved studies.

    python3 tools/export_web_data.py <site page folder> <site projects.json>

Run from the repository root after the studies and tests. It stops if a study no longer supports a
sentence in the templates.
"""

import json
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from page_export import require, rounded, write

FORCE_LIMIT = 0.1  # of stall, what the lanes may spend on each other
FAULTS = {
    "runaway": "Motor out of control",
    "seized pump": "Pump stuck",
    "drive loss": "Motor without power",
    "seal leak": "Leaking piston seal",
    "oil loss": "Oil leaking out",
    "stuck sensor": "Stuck position sensor",
    "jumping sensor": "Jumping position sensor",
    "drifting sensor": "Drifting position sensor",
}
DANGEROUS = ("runaway", "seized pump", "drive loss")


def study(name):
    return json.loads(Path(f"results/{name}.json").read_text())


def pick(rows, **wanted):
    return next(row for row in rows if all((row[key] == value for key, value in wanted.items())))


def defaults():
    text = Path("engine/include/eha/parameters.hpp").read_text()
    found = dict(re.findall(r"double (\w+) = (-?[\d.][\d.e-]*|2 \* kPi \* [\d.]+);", text))
    return {
        name: 2 * math.pi * float(value.split("*")[-1]) if "kPi" in value else float(value)
        for name, value in found.items()
    }


def crossing(rows, key, level):
    """Where a falling curve passes a level, in log frequency."""
    for a, b in zip(rows, rows[1:]):
        if a[key] >= level > b[key]:
            share = (a[key] - level) / (a[key] - b[key])
            return a["frequency"] * (b["frequency"] / a["frequency"]) ** share
    sys.exit(f"{key} never falls to {level}")


def respond(response, lanes, amplitude):
    return [row for row in response if row["lanes"] == lanes and row["amplitude"] == amplitude]


def air(column, share, boost):
    return pick(column, air=share, boost=boost)["simulated"]


def line(x, x_label, y_label, series, **more):
    return {
        "type": "line",
        "x": rounded(x, 3),
        "xLabel": x_label,
        "yLabel": y_label,
        "digits": 0,
        "xDigits": 0,
        "markers": True,
        "series": [{"name": name, "y": rounded(y, 3)} for name, y in series],
        **more,
    }


def milliseconds(seconds):
    return f"{seconds:.1f}\xa0s" if seconds >= 1 else f"{1000 * seconds:.0f}\xa0ms"


def times(row):
    return (
        (milliseconds(row["seconds"]), milliseconds(row["slowest"]))
        if row["tripped"]
        else ("–", "–")
    )


def load_results():
    parameters = defaults()
    gain, column, response, stiffness, fight, faults, alarms, runaway, flight, hold = (
        study(name)
        for name in (
            "gain",
            "column",
            "response",
            "stiffness",
            "fight",
            "faults",
            "alarms",
            "runaway",
            "flight",
            "hold",
        )
    )
    alarms = alarms[0]
    fault = {row["fault"]: row for row in faults}
    draws = faults[0]["draws"]
    watched = pick(runaway, monitor=1)
    unwatched = pick(runaway, monitor=0)
    alone, equalized = (np.sort([row[key] for row in fight]) for key in ("alone", "equalized"))
    alone_moving, equalized_moving = (
        max(row[key] for row in fight) for key in ("alone_moving", "equalized_moving")
    )
    stall = parameters["area"] * parameters["relief_pressure"]
    chosen = pick(gain, feedback=parameters["pressure_feedback"])
    lost_with_stuck_valve = [
        row["frequency"] for row in respond(response, "locked", 2) if row["good_lane_lost"]
    ]
    longest_hold = pick(hold, lanes=1, moment=max(row["moment"] for row in hold))
    single = pick(flight, lanes=1)
    return SimpleNamespace(
        parameters=parameters,
        gain=gain,
        column=column,
        response=response,
        stiffness=stiffness,
        fight=fight,
        alarms=alarms,
        fault=fault,
        draws=draws,
        watched=watched,
        unwatched=unwatched,
        alone=alone,
        equalized=equalized,
        alone_moving=alone_moving,
        equalized_moving=equalized_moving,
        stall=stall,
        chosen=chosen,
        lost_with_stuck_valve=lost_with_stuck_valve,
        longest_hold=longest_hold,
        single=single,
    )


def runaway_chart(results, span):
    return {
        **line(
            [results.watched["time"][i] for i in span],
            "Seconds since lane A ran away",
            "Panel angle, degrees",
            [
                ("Without the check", [results.unwatched["angle"][i] for i in span]),
                ("With the check", [results.watched["angle"][i] for i in span]),
                ("Asked for", [results.watched["wanted"][i] for i in span]),
            ],
            xDigits=1,
            xTicks=[0, 0.4, 0.8, 1.2],
            digits=0,
        ),
        "markers": False,
    }


def faults_table(results):
    return {
        "type": "table",
        "columns": [
            "What breaks",
            f"Noticed, of {results.draws}",
            "Typical time",
            "Longest time",
            "Panel moves, with the check",
            "Panel moves, without it",
        ],
        "rows": [
            [
                label,
                str(results.fault[key]["noticed"]),
                *times(results.fault[key]),
                f"{results.fault[key]['worst']:.2f}°",
                f"{results.fault[key]['worst_unwatched']:.2f}°" if "sensor" not in key else "–",
            ]
            for key, label in FAULTS.items()
        ],
    }


def fight_chart(results):
    shares = np.linspace(0, 100, 41)
    return {
        **line(
            shares,
            "Share of the actuators, %",
            "Force wasted, kN",
            [
                ("Not equalized", np.percentile(results.alone, shares) / 1000),
                ("Equalized", np.percentile(results.equalized, shares) / 1000),
            ],
            xTicks=[0, 25, 50, 75, 100],
            yRange=[0, 5],
            yTicks=[0, 1, 2, 3, 4, 5],
            digits=1,
        ),
        "markers": False,
    }


def stuck_chart(results, slow):
    return line(
        slow,
        "How fast the panel swings, times per second",
        "Motion, 1 means as asked",
        [
            (
                "Both lanes",
                [pick(respond(results.response, "both", 2), frequency=f)["gain"] for f in slow],
            ),
            (
                "One lane, the other let go",
                [pick(respond(results.response, "one", 2), frequency=f)["gain"] for f in slow],
            ),
            (
                "One lane, the other's valve stuck shut",
                [pick(respond(results.response, "locked", 2), frequency=f)["gain"] for f in slow],
            ),
        ],
        xTicks=[1, 2, 4, 6, 8, 10, 12],
        yRange=[0, 1.25],
        yTicks=[0, 0.25, 0.5, 0.75, 1, 1.25],
        digits=2,
    )


def column_chart(results, boosts):
    return line(
        [b / 1e6 for b in boosts],
        "Oil pressure, MPa",
        "Bounces per second",
        [
            (f"{100 * a:g}% air", [air(results.column, a, b) for b in boosts])
            for a in (0.002, 0.005, 0.02)
        ],
        xTicks=[0.5, 1, 1.5, 2, 3],
        xDigits=1,
        yRange=[0, 80],
        yTicks=[0, 20, 40, 60, 80],
    )


def gain_chart(results):
    return line(
        [1e6 * row["feedback"] for row in results.gain],
        "How much it uses the oil pressure",
        "How hard it can correct before it shakes",
        [
            ("Both lanes", [row["two"] for row in results.gain]),
            ("One lane", [row["one"] for row in results.gain]),
        ],
        xTicks=[0, 10, 20, 30, 40],
        yRange=[0, 300],
        yTicks=[0, 100, 200, 300],
    )


def stiffness_chart(results):
    per_degree = math.pi / 180 / 1000
    return line(
        [row["frequency"] for row in results.stiffness if row["lanes"] == 2],
        "Frequency of the disturbance, Hz",
        "Stiffness, kN·m per degree",
        [
            (
                name,
                [
                    row["stiffness"] * per_degree
                    for row in results.stiffness
                    if row["lanes"] == lanes
                ],
            )
            for name, lanes in (("Both lanes", 2), ("One lane", 1))
        ],
        xTicks=[0, 10, 20, 30, 40, 50],
        yRange=[0, 20],
        yTicks=[0, 5, 10, 15, 20],
    )


def flight_chart(results, minutes):
    return {
        **line(
            [results.single["time"][i] for i in minutes],
            "Minutes since leaving the gate",
            "Temperature, °C",
            [
                ("Oil", [results.single["oil"][i] for i in minutes]),
                ("Air around it", [results.single["ambient"][i] for i in minutes]),
                ("Motor winding", [results.single["winding"][i] for i in minutes]),
            ],
            xTicks=[0, 30, 60, 90, 130],
            yRange=[-50, 50],
            yTicks=[-50, -25, 0, 25, 50],
        ),
        "markers": False,
    }


def check_claims(results):
    require(
        all(
            results.fault[name]["noticed"] == results.draws
            and results.fault[name]["other_lost"] == 0
            for name in FAULTS
            if name != "seal leak"
        ),
        "a fault was missed or took the good lane with it",
    )
    require(
        max(results.fault[name]["worst"] for name in FAULTS) < 0.5,
        "the surface moved more than half a degree with the monitor",
    )
    require(
        results.fault["runaway"]["worst_unwatched"] > 30
        and results.fault["drive loss"]["worst_unwatched"] < 1,
        "the faults without a monitor changed",
    )
    require(
        results.fault["seal leak"]["noticed"] >= 0.9 * results.draws
        and results.fault["seal leak"]["worst_unwatched"] < 0.3,
        "the seal leak text no longer holds",
    )
    require(results.alarms["false_alarms"] == 0, "the monitor raised false alarms")
    require(
        results.alone_moving > FORCE_LIMIT * results.stall > 5 * results.equalized_moving,
        "the force fight text no longer holds",
    )
    require(
        all(abs(row["simulated"] / row["computed"] - 1) < 0.04 for row in results.column),
        "the oil column no longer matches its formula",
    )
    require(
        results.chosen["two"] > 2 * results.parameters["position_gain"] > results.gain[0]["two"]
        and all(row["one"] > row["two"] for row in results.gain),
        "the gain margin text no longer holds",
    )
    require(
        max(row["gain"] for row in respond(results.response, "locked", 2)) > 1.1
        and min(results.lost_with_stuck_valve) <= 3,
        "the stuck valve text no longer holds",
    )
    require(
        results.longest_hold["seconds"] < 0 and max(results.single["oil"]) < 60,
        "the heat text no longer holds",
    )


def numbers_for_text(results):
    pump_rate = results.parameters["displacement"] / (2 * math.pi)
    reflected = results.parameters["rotor_inertia"] * (results.parameters["area"] / pump_rate) ** 2
    surface_mass = results.parameters["surface_inertia"] / results.parameters["horn"] ** 2
    return {
        "draws": str(results.draws),
        "runawayWorst": f"{results.fault['runaway']['worst']:.1f}",
        "runawayFree": f"{results.fault['runaway']['worst_unwatched']:.0f}",
        "runawayMs": f"{1000 * results.fault['runaway']['seconds']:.0f}",
        "tripMs": f"{1000 * results.watched['trip']:.0f}",
        "leakFree": f"{results.fault['seal leak']['worst_unwatched']:.2f}",
        "alarmHours": f"{results.alarms['draws'] * results.alarms['minutes'] / 60:g}",
        "alarmDraws": str(results.alarms["draws"]),
        "fightDraws": str(len(results.fight)),
        "fightAlone": f"{results.alone[-1] / 1000:.1f}",
        "fightEven": f"{results.equalized[-1]:.0f}",
        "stall": f"{results.stall / 1000:.0f}",
        "reflected": f"{reflected / 1000:.0f}",
        "surfaceMass": f"{surface_mass:.0f}",
        "boost": f"{results.parameters['boost'] / 1e6:g}",
        "gainMargin": f"{results.chosen['two'] / results.parameters['position_gain']:.1f}",
        "persistence": f"{1000 * results.parameters['persistence']:g}",
        "airShareHigh": "2",
        "motorSpeed": f"{round(results.parameters['max_speed'] * 30 / math.pi, -2):,.0f}",
        "stroke": f"{2000 * results.parameters['half_stroke']:g}",
        "pressureError": "1.5",
    }


def main(site_folder, registry_path):
    results = load_results()
    check_claims(results)
    numbers = numbers_for_text(results)
    span = [i for i, t in enumerate(results.watched["time"]) if -0.3 <= t <= 1.2 + 1e-09][::2]
    boosts = sorted({row["boost"] for row in results.column if row["boost"] >= 500000.0})
    slow = [
        row["frequency"] for row in respond(results.response, "both", 2) if row["frequency"] <= 12
    ]
    minutes = list(range(0, len(results.single["time"]), 3))
    charts = {
        "runaway": runaway_chart(results, span),
        "faults": faults_table(results),
        "fight": fight_chart(results),
        "stuck": stuck_chart(results, slow),
        "column": column_chart(results, boosts),
        "gain": gain_chart(results),
        "stiffness": stiffness_chart(results),
        "flight": flight_chart(results, minutes),
    }
    check = {
        "trip": 1000 * results.watched["trip"],
        "watched": max(
            (
                abs(a - w)
                for a, w, t in zip(
                    results.watched["angle"], results.watched["wanted"], results.watched["time"]
                )
                if t > 0
            )
        ),
        "free": max(
            (
                abs(a - w)
                for a, w, t in zip(
                    results.unwatched["angle"],
                    results.unwatched["wanted"],
                    results.unwatched["time"],
                )
                if t > 0
            )
        ),
    }
    stations = {
        "react": {
            "span": 4,
            "limit": 2.5,
            "monitorMs": round(1000 * results.fault["runaway"]["seconds"]),
        },
        "fight": {"shown": 15},
    }
    write(
        "electro-hydrostatic-actuator",
        site_folder,
        registry_path,
        numbers,
        charts,
        {**stations, "check": check},
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
