#!/usr/bin/env python3
"""Genera las tablas de la FSM de Core 1 a partir de fsm.json.

    python3 tools/fsm_gen/fsm_gen.py            valida y escribe los headers
    python3 tools/fsm_gen/fsm_gen.py --check    valida y falla si los headers no están al día
    python3 tools/fsm_gen/fsm_gen.py --format   además reescribe fsm.json con el formato canónico

fsm.json es la única fuente de estados, eventos, transiciones y detectores de sensores. Las actions
se arman con bloques o se escriben a mano en src/fsm_table.c, igual que los guards. Ver README.md.
"""

import json
import math
import re
import sys
import textwrap
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
MODEL = HERE / "fsm.json"
STATES_H = ROOT / "headers" / "fsm_states.h"
ROWS_H = ROOT / "headers" / "fsm_rows.h"
DETECTORS_H = ROOT / "headers" / "fsm_detectors.h"
ACTIONS_H = ROOT / "headers" / "fsm_actions.h"

# Archivos que repiten la lista de estados y se actualizan a mano
MIRRORS = ["ai_comm/MQTT_CONTRACT.md", "nodered/pump_simulator.py"]

# Acción de cmd_gate.c -> evento de la FSM. fsm_reset no está: se acepta en cualquier estado.
GATE_EVENTS = {
    "HOME": "EV_CMD_HOME", "SEARCH_SYRINGE": "EV_CMD_SEARCH_SYRINGE",
    "START_DISPENSE": "EV_CMD_START_DISPENSE", "SEARCH_EOT": "EV_CMD_SEARCH_EOT",
    "CONTINUE_DISPENSE": "EV_CMD_CONTINUE_DISPENSE", "OCC_RELEASE": "EV_CMD_OCC_RELEASE",
    "RESUME": "EV_CMD_RESUME_DISPENSE", "CALIBRATE": "EV_CMD_CALIBRATE", "START_KVO": "EV_CMD_START_KVO",
}

START, FAULT, RESET = "ST_UNHOMED", "ST_FAULT", "EV_CMD_RESET"
MOVE_END = "iEV_TARGET_REACHED"

# Protecciones: no dependen de fsm.json, para que editar el modelo no pueda quitarlas.
# Cambiarlas exige modificar este archivo y actualizar el registro de riesgos.
PROTECTED_GLOBAL = {
    ("iEV_LSW_START_HIT", "ST_BRAKING_LSW_START", "act_abort_brake_start", "guard_motor_moving"),
    ("iEV_LSW_START_HIT", "ST_RELEASING_LSW_START", "act_release_lsw_start", "guard_motor_stopped"),
    ("iEV_LSW_END_HIT", "ST_BRAKING_LSW_END", "act_abort_brake_end", "guard_motor_moving"),
    ("iEV_LSW_END_HIT", "ST_RELEASING_LSW_END", "act_release_lsw_end", "guard_motor_stopped"),
    ("iEV_ENCODER_FAULT", FAULT, "act_fault_stop", None),
    ("iEV_ENCODER_STALL", FAULT, "act_fault_stop", None),
    ("iEV_TIMEOUT", FAULT, "act_fault_stop", None),
}

# Sin detección de oclusión la presión no tiene límite (IEC 60601-2-24)
OCCLUSION = "iEV_OCCLUSION_DETECTED"
INFUSING = ("ST_DISPENSING", "ST_KVO")

# Sensores que puede usar un detector. "c" es DetInput_t (fsm_detect.h); el umbral va entre min y max.
SENSORS = {
    "force": {"c": "DET_FORCE_V", "name": "Fuerza", "unit": "V", "min": 0, "max": 3.3},
    "bubble": {"c": "DET_BUBBLE_V", "name": "Burbuja", "unit": "V", "min": 0, "max": 3.3},
    "supply": {"c": "DET_SUPPLY_V", "name": "Alimentación", "unit": "V", "min": 0, "max": 36},
    "position": {"c": "DET_POSITION_MM", "name": "Posición", "unit": "mm", "min": -1, "max": 110},
    "time": {"c": "DET_STATE_TIME_S", "name": "Tiempo en el estado", "unit": "s", "min": 0, "max": 86400},
}
# Umbrales que se cambian en marcha con el comando config_thresholds
THRESHOLDS = {
    "contact": {"c": "DET_THR_CONTACT", "name": "Umbral de contacto", "sensor": "force",
                "macro": "ADC_THRESH_SYRINGE_REACHED_V_DEFAULT"},
    "occlusion": {"c": "DET_THR_OCCLUSION", "name": "Umbral de oclusión", "sensor": "force",
                  "macro": "ADC_THRESH_OCCLUSION_V_DEFAULT"},
    "occ_release": {"c": "DET_THR_OCC_RELEASE", "name": "Umbral de alivio", "sensor": "force",
                    "macro": "ADC_THRESH_OCC_RELEASE_V_DEFAULT"},
}
MAX_DETECTORS, MAX_SAMPLES = 16, 200  # FSM_DETECT_MAX

# Bloques de una action. "moves": sentido; "brake" sigue en el que venía. "motor": orden al motor.
BLOCKS = {
    "stop": {"name": "Cortar los pulsos del motor", "motor": True},
    "brake": {"name": "Frenar con rampa", "motor": True, "moves": "brake"},
    "move": {"name": "Mover", "motor": True, "args": {"mm": (-105, 105), "um_s": (1, 1500)}},
    "dispense_remaining": {"name": "Avanzar lo que falta de la dosis", "motor": True, "moves": "fwd"},
    "relieve": {"name": "Retroceder para aliviar la presión", "motor": True, "moves": "rev"},
    "alarm": {"name": "Emitir alarma", "args": {"alarm": ("occlusion", "eot"), "severity": (1, 3)}},
    "save_contact": {"name": "Guardar la posición como contacto"},
    "clear_contact": {"name": "Olvidar la posición de contacto"},
    "end_calibration": {"name": "Dar por terminada la calibración"},
}
ALARMS = {"occlusion": {"c": "EV_ALARM_OCCLUSION", "name": "Oclusión"},
          "eot": {"c": "EV_ALARM_EOT", "name": "Fin de recorrido"}}
MIN_MOVE_MM = 0.05

# Actions que solo son válidas con su condición. Sin ella, el motor retrocedería (no falta dosis),
# leería un tramo que no existe o quedaría detenido creyendo que infunde (KVO sin velocidad).
HAS_REMAINING = "guard_resume_has_remaining"
NEEDS_GUARD = {"act_resume_dispense": HAS_REMAINING, "act_next_segment": "guard_has_next_segment",
               "act_dose_to_kvo": "guard_kvo_enabled", "act_resume_kvo": "guard_paused_in_kvo"}

STATE_KEYS = {"id", "name", "desc", "external_entry"}
EVENT_KEYS = {"id", "name", "desc", "emitted_in"}
ACTION_KEYS = {"name", "desc", "moves", "steps"}
GUARD_KEYS = {"name", "desc"}
DETECTOR_KEYS = {"event", "sensor", "op", "threshold", "samples"}
ROW_KEYS = {"from", "event", "to", "action", "guard", "comment"}
TOP_KEYS = ["version", "retired_state_ids", "states", "events", "detectors", "actions", "guards", "global",
            "transitions"]


def row_name(r):
    guard = f" [{r['guard']}]" if r.get("guard") else ""
    return f"{r.get('from', 'global')} + {r['event']}{guard} -> {r['to']}"


def is_num(v):
    return type(v) in (int, float) and math.isfinite(v)


def action_moves(a):
    """'fwd', 'rev', 'brake' (sigue en el sentido que traía) o None si no deja el motor en marcha."""
    if "steps" not in a:
        return a.get("moves")
    for s in a["steps"]:
        if s["do"] == "move":
            return "fwd" if s["mm"] > 0 else "rev"
        if BLOCKS[s["do"]].get("moves"):
            return BLOCKS[s["do"]]["moves"]
    return None


def keeps_motor(a):
    """No le da ninguna orden al motor: si venía en marcha, sigue."""
    return a["name"] == "act_stub" or ("steps" in a and not any(BLOCKS[s["do"]].get("motor") for s in a["steps"]))


# --------------------------------------------------------------------------- validación

def check_shape(m):
    """Forma del JSON. Se detiene acá si falla: el resto supone que los campos existen."""
    err = []
    if not isinstance(m, dict) or set(m) != set(TOP_KEYS):
        return [f"claves de primer nivel: se esperaba {TOP_KEYS}"]
    for key in TOP_KEYS[1:]:
        item_type = int if key == "retired_state_ids" else dict
        if not isinstance(m[key], list) or any(type(x) is not item_type for x in m[key]):
            err.append(f"{key}: se esperaba una lista de {'números' if item_type is int else 'objetos'}")
    if err:
        return err
    if m["version"] != 2:
        err.append(f"version {m['version']!r} desconocida")
    spec = [("states", STATE_KEYS, {"id", "name", "desc"}), ("events", EVENT_KEYS, {"id", "name", "desc"}),
            ("detectors", DETECTOR_KEYS, DETECTOR_KEYS), ("actions", ACTION_KEYS, {"name", "desc"}), ("guards", GUARD_KEYS, {"name", "desc"}),
            ("global", ROW_KEYS - {"from"}, {"event", "to", "action"}),
            ("transitions", ROW_KEYS, {"from", "event", "to", "action"})]
    for key, allowed, needed in spec:
        for i, item in enumerate(m[key]):
            where = f"{key}[{i}]"
            if needed - set(item):
                err.append(f"{where}: falta {sorted(needed - set(item))}")
            if set(item) - allowed:
                err.append(f"{where}: campo desconocido {sorted(set(item) - allowed)}")
            for k, v in item.items():
                if k == "id":
                    ok = type(v) is int and 0 <= v <= 255
                elif k == "external_entry":
                    ok = type(v) is bool
                elif k == "moves":
                    ok = v in ("fwd", "rev")
                elif k == "emitted_in":
                    ok = isinstance(v, list) and all(isinstance(x, str) for x in v)
                elif k == "steps":
                    ok = isinstance(v, list) and all(isinstance(x, dict) and isinstance(x.get("do"), str) for x in v)
                elif k == "samples":
                    ok = type(v) is int and 1 <= v <= MAX_SAMPLES
                elif k == "op":
                    ok = v in (">", "<")
                elif k == "threshold" and not isinstance(v, str):
                    ok = is_num(v)
                else:
                    ok = isinstance(v, str) or (k == "guard" and v is None)
                if not ok:
                    err.append(f"{where}.{k}: valor inválido {v!r}")
                elif isinstance(v, str) and ("*/" in v or "/*" in v or not v.isprintable()):
                    err.append(f"{where}.{k}: no puede tener saltos de línea ni marcas de comentario")
    return err


def check_names(m):
    err = []
    patterns = {"states": r"ST_[A-Z][A-Z0-9_]*", "events": r"EV_NONE|EV_CMD_[A-Z0-9_]+|iEV_[A-Z0-9_]+",
                "actions": r"act_[a-z0-9_]+", "guards": r"guard_[a-z0-9_]+"}
    for key, pat in patterns.items():
        names = [x["name"] for x in m[key]]
        for n in sorted({n for n in names if names.count(n) > 1}):
            err.append(f"{key}: {n} repetido")
        err += [f"{key}: nombre inválido {n}" for n in names if not re.fullmatch(pat, n)]
        if key in ("states", "events"):
            ids = [x["id"] for x in m[key]]
            for i in sorted({i for i in ids if ids.count(i) > 1}):
                err.append(f"{key}: id {i} repetido")
    names = {x["name"]: x["id"] for x in m["states"]}
    if "ST_COUNT" in names:
        err.append("ST_COUNT está reservado")
    if names.get(START) != 0:
        err.append(f"{START} debe existir con id 0: es el estado de arranque")
    if FAULT not in names:
        err.append(f"falta {FAULT}")
    if {x["name"]: x["id"] for x in m["events"]}.get("EV_NONE") != 0:
        err.append("EV_NONE debe existir con id 0")
    return err


def header_names(header):
    """[(nombre, id)] de los estados y eventos del header ya generado."""
    enums = re.findall(r"typedef enum \{(.*?)\n\} Core1(?:State|Event)_t;", header or "", re.S)
    return [(n, int(i)) for e in enums for n, i in re.findall(r"^ +(\w+)\s*= (\d+)", e, re.M)
            if n not in ("ST_COUNT", "EV_COUNT")]


def check_ids(m, header):
    """El número de estado viaja por MQTT: no se puede renumerar ni reutilizar."""
    err, warn = [], []
    now = {s["name"]: s["id"] for s in m["states"]}
    retired = set(m["retired_state_ids"])
    err += [f"id {i} está retirado: {n} necesita otro" for n, i in now.items() if i in retired]
    for name, num in header_names(header):
        if not name.startswith("ST_"):
            continue
        if name in now and now[name] != num:
            err.append(f"{name} cambió de id {num} a {now[name]}: lo usan MQTT, el dashboard y el simulador")
        elif name not in now and num in now.values():
            warn.append(f"id {num}: deja de ser {name}. Válido solo si es un cambio de nombre")
        elif name not in now and num not in retired:
            err.append(f"se quitó {name}: agregar {num} a retired_state_ids para no reutilizarlo")
    return err, warn


def check_detectors(m, ctx):
    err, warn = [], []
    events = {e["name"]: e for e in m["events"]}
    rows = m["global"] + m["transitions"]
    protected = {p[0] for p in PROTECTED_GLOBAL} | {MOVE_END}
    if len(m["detectors"]) > MAX_DETECTORS:
        err.append(f"hay más de {MAX_DETECTORS} detectores: aumentar FSM_DETECT_MAX")
    for d in m["detectors"]:
        where, sensor, thr = f"detector de {d['event']}", SENSORS.get(d["sensor"]), d["threshold"]
        if d["event"] not in events:
            err.append(f"{where}: el evento no existe")
            continue
        if d["event"] in protected or not d["event"].startswith("iEV_"):
            err.append(f"{where}: lo emite core1_main.c y no se puede reemplazar por un sensor")
        elif re.search(rf"\bactive_event = {d['event']}\b", ctx["sources"].get("src/core1_main.c", "")):
            err.append(f"{where}: core1_main.c ya lo emite")
        elif "emitted_in" in events[d["event"]]:
            err.append(f"{where}: sobra emitted_in, se evalúa donde haya una transición")
        if not sensor:
            err.append(f"{where}: sensor {d['sensor']} no existe")
            continue
        if isinstance(thr, str):
            if thr not in THRESHOLDS or THRESHOLDS[thr]["sensor"] != d["sensor"]:
                err.append(f"{where}: umbral {thr} no existe para {sensor['name'].lower()}")
        elif not sensor["min"] < thr < sensor["max"]:
            err.append(f"{where}: el umbral tiene que estar entre {sensor['min']} y {sensor['max']} {sensor['unit']}")
        if d["sensor"] == "time" and (d["op"], d["samples"]) != (">", 1):
            err.append(f"{where}: el tiempo solo se compara con > y una lectura")
        if d["event"] == OCCLUSION and thr != "occlusion":
            warn.append(f"{where}: no usa el umbral de oclusión que se configura en el equipo")
    # Un sensor que se repite en cada ciclo taparía a Layer 2 y 3, que esperan un ciclo sin eventos.
    # Una fila global también se evalúa en su propio destino, salvo ST_FAULT.
    detected = {d["event"] for d in m["detectors"]}
    for r in rows:
        if r["event"] in detected and (r.get("from") == r["to"] or ("from" not in r and r["to"] != FAULT)):
            err.append(f"{row_name(r)}: se repetiría en cada ciclo mientras dure la condición y taparía las protecciones")
    if not any(d["event"] == OCCLUSION and (d["sensor"], d["op"]) == ("force", ">") for d in m["detectors"]):
        err.append(f"protección ausente: {OCCLUSION} necesita un detector de fuerza sobre un umbral")
    if not any(r["event"] == OCCLUSION for r in rows):
        err.append(f"protección ausente: ningún estado atiende {OCCLUSION}")
    handled = {r.get("from") for r in rows if r["event"] == OCCLUSION and not r.get("guard")}
    err += [f"protección ausente: {s['name']} infunde y no atiende {OCCLUSION}"
            for s in m["states"] if s["name"] in INFUSING and None not in handled and s["name"] not in handled]
    return err, warn


def check_steps(m):
    """Bloques de las actions que no están escritas a mano."""
    err = []
    for a in m["actions"]:
        if "steps" not in a:
            continue
        n = a["name"]
        if "moves" in a:
            err.append(f"{n}: sobra moves, sale de los bloques")
        if not a["steps"]:
            err.append(f"{n}: no tiene ningún bloque")
        for s in a["steps"]:
            block = BLOCKS.get(s.get("do"))
            if not block:
                err.append(f"{n}: bloque {s.get('do')!r} desconocido")
                continue
            args = block.get("args", {})
            if set(s) - {"do"} != set(args):
                err.append(f"{n}: el bloque {s['do']} lleva {sorted(args) or 'ningún dato'}")
                continue
            for k, limits in args.items():
                if k == "alarm":
                    ok = s[k] in limits
                else:
                    ok = is_num(s[k]) and limits[0] <= s[k] <= limits[1] and (k != "severity" or type(s[k]) is int)
                if k == "mm" and ok and abs(s[k]) < MIN_MOVE_MM:
                    err.append(f"{n}: el movimiento mínimo es {MIN_MOVE_MM} mm")
                elif not ok:
                    err.append(f"{n}: {k} fuera de rango ({s[k]!r})")
        kinds = [s.get("do") for s in a["steps"]]
        if sum(BLOCKS[k].get("motor", False) for k in kinds if k in BLOCKS) > 1:
            err.append(f"{n}: solo puede dar una orden al motor")
        if len({json.dumps(s, sort_keys=True) for s in a["steps"]}) < len(a["steps"]):
            err.append(f"{n}: tiene un bloque repetido")
    return err


def strip_comments(c):
    """Quita los comentarios sin cambiar los números de línea."""
    return re.sub(r"/\*.*?\*/|//[^\n]*", lambda x: "\n" * x.group(0).count("\n"), c, flags=re.S)


def gate_states(gate_c):
    """{evento: estados en los que cmd_gate.c acepta su comando}"""
    out = {}
    for action, body in re.findall(r"case PUMP_ACTION_(\w+):(.*?)(?=case PUMP_ACTION_|default:)", gate_c, re.S):
        if action in GATE_EVENTS:
            out[GATE_EVENTS[action]] = set(re.findall(r"st == (ST_\w+)", body))
    # La dosis en tramos tiene su propia función: rechaza si no es ninguno de estos estados
    plan = re.search(r"cmd_gate_start_dispense\(const DispensePlan_t \*plan\) \{(.*?)\n\}", gate_c, re.S)
    if plan:
        out["EV_CMD_START_DISPENSE"] = set(re.findall(r"st != (ST_\w+)", plan.group(1)))
    return out


def check_firmware(m, ctx):
    """Cruza el modelo con el código escrito a mano y con las listas de estados de otros archivos."""
    err, warn = [], []
    states = [s["name"] for s in m["states"]]
    events = {e["name"]: e for e in m["events"]}
    known = {n for n, _ in header_names(ctx["header"])}
    rows = m["transitions"]

    for name in sorted(known - set(states) - set(events)):
        uses = [f"{path}:{i}" for path, text in ctx["sources"].items()
                for i, line in enumerate(text.split("\n"), 1) if re.search(rf"\b{name}\b", line)]
        if uses:
            err.append(f"{name} todavía se usa en {', '.join(uses[:6])}{' y más' if len(uses) > 6 else ''}: "
                       "quitarlo de ahí antes de borrarlo")

    core1 = ctx["sources"].get("src/core1_main.c", "")
    for r in rows:
        where = events[r["event"]].get("emitted_in")
        if where is not None and r["from"] not in where:
            warn.append(f"{row_name(r)}: core1_main.c solo emite {r['event']} en "
                        f"{', '.join(where) or 'ningún estado'}. La fila no se ejecuta")
    detected = {d["event"] for d in m["detectors"]}
    for e in sorted({r["event"] for r in m["global"] + rows} - detected):
        if not re.search(rf"\bactive_event = {e}\b|\bfsm_dispatch\([^;]*\b{e}\)", core1):
            warn.append(f"{e}: nada lo emite. Agregarle un detector o emitirlo en core1_main.c")

    gate = gate_states(ctx["sources"].get("src/cmd_gate.c", ""))
    for event, accepted in gate.items():
        handled = {r["from"] for r in rows if r["event"] == event}
        warn += [f"{s} + {event}: cmd_gate.c rechaza el comando en ese estado" for s in states if s in handled - accepted]
        warn += [f"{s} + {event}: cmd_gate.c acepta el comando, pero no hay transición" for s in states if s in accepted - handled]

    for s in states:
        missing = [path for path, text in ctx["mirrors"].items() if not re.search(rf"\b{s}\b", text)]
        if missing:
            warn.append(f"{s}: agregarlo en {' y '.join(missing)}, y en las etiquetas del dashboard")
        if known and s not in known:
            warn.append(f"{s}: revisar si corresponde a state_is_infusion() (power_manager.c, bloquea el apagado) "
                        "y a fsm_state_is_motion_idle() (event_broker.c, permite escribir la flash)")
    for kind, pattern in (("actions", r"^static void (act_\w+)\(FsmCtx_t"), ("guards", r"^bool (guard_\w+)\(")):
        declared = {x["name"] for x in m[kind]}
        warn += [f"{n}: definida en fsm_table.c, pero no está en fsm.json"
                 for n in re.findall(pattern, ctx["sources"]["src/fsm_table.c"], re.M) if n not in declared]
    return err, warn


def check_rows(m, ctx):
    err, warn = [], []
    fsm_c = ctx["sources"]["src/fsm_table.c"]
    states = {s["name"] for s in m["states"]}
    events = {e["name"] for e in m["events"]} - {"EV_NONE"}
    actions = {a["name"]: a for a in m["actions"]}
    guards = {g["name"] for g in m["guards"]}
    rows = m["global"] + m["transitions"]

    for name, a in actions.items():
        in_c = re.search(rf"^static void {name}\(FsmCtx_t \*ctx\)", fsm_c, re.M)
        if "steps" in a and in_c:
            err.append(f"{name}: tiene bloques, pero también está escrita en src/fsm_table.c")
        elif "steps" not in a and not in_c:
            err.append(f"{name}() no está definida en src/fsm_table.c")
    for name in sorted(guards):
        if not re.search(rf"^bool {name}\(const FsmCtx_t \*ctx\)", fsm_c, re.M):
            err.append(f"{name}() no está definida en src/fsm_table.c")

    for r in rows:
        for key, known in (("from", states), ("event", events), ("to", states), ("action", actions), ("guard", guards)):
            if r.get(key) is not None and r[key] not in known:
                err.append(f"{row_name(r)}: {key} {r[key]} no existe")
    for e in m["events"]:
        err += [f"{e['name']}: emitted_in {s} no existe" for s in e.get("emitted_in", []) if s not in states]
    if err:
        return err, warn

    # Protecciones
    got = {(r["event"], r["to"], r["action"], r.get("guard")) for r in m["global"]}
    for p in sorted(PROTECTED_GLOBAL - got, key=str):
        err.append(f"protección ausente o modificada: global + {p[0]} -> {p[1]}")
    protected_events = {p[0] for p in PROTECTED_GLOBAL}
    for r in m["global"]:
        if r["event"] in protected_events and (r["event"], r["to"], r["action"], r.get("guard")) not in PROTECTED_GLOBAL:
            err.append(f"{row_name(r)}: interfiere con una protección")
    exits = [r for r in m["transitions"] if r["from"] == FAULT]
    if [(r["event"], r["to"], r.get("guard")) for r in exits] != [(RESET, START, None)]:
        err.append(f"{FAULT} solo puede salir con {RESET} hacia {START}")

    # Filas que nunca se ejecutarían
    global_events = {r["event"] for r in m["global"]}
    seen = set()
    for r in m["global"] + m["transitions"]:
        src = r.get("from")
        if src is not None and src != FAULT and r["event"] in global_events:
            err.append(f"{row_name(r)}: nunca se ejecuta, la regla global tiene prioridad")
        for g in (None, r.get("guard")):
            if (src, r["event"], g) in seen:
                err.append(f"{row_name(r)}: nunca se ejecuta, otra fila anterior la tapa")
                break
        seen.add((src, r["event"], r.get("guard")))

    # Todo movimiento necesita una respuesta a su final (Layer 1)
    handles_end = {r["from"] for r in m["transitions"] if r["event"] == MOVE_END}
    runs = {r["to"] for r in rows if action_moves(actions[r["action"]])}  # estados con el motor en marcha
    for r in rows:
        a = actions[r["action"]]
        if r["to"] in handles_end:
            pass
        elif action_moves(a):
            err.append(f"{row_name(r)}: lanza un movimiento, pero {r['to']} no atiende {MOVE_END}")
        elif keeps_motor(a) and r.get("from") in runs and r["event"] != MOVE_END:
            err.append(f"{row_name(r)}: el motor sigue en marcha, y {r['to']} no atiende {MOVE_END}")
        needs = HAS_REMAINING if any(s["do"] == "dispense_remaining" for s in a.get("steps", [])) \
            else NEEDS_GUARD.get(a["name"])
        if needs and r.get("guard") != needs:
            err.append(f"{row_name(r)}: {a['name']} necesita la condición {needs}")

    for s in sorted(states - {r["from"] for r in m["transitions"]}):
        err.append(f"{s}: sin salida propia")

    reach = {START} | {s["name"] for s in m["states"] if s.get("external_entry")} | {r["to"] for r in m["global"]}
    while True:
        more = {r["to"] for r in m["transitions"] if r["from"] in reach} - reach
        if not more:
            break
        reach |= more
    warn += [f"{s}: inalcanzable" for s in sorted(states - reach)]
    warn += [f"{e}: sin uso" for e in sorted(events - {r["event"] for r in rows})]
    warn += [f"{a}: sin uso" for a in sorted(set(actions) - {r["action"] for r in rows})]
    warn += [f"{g}: sin uso" for g in sorted(guards - {r.get("guard") for r in rows})]
    return err, warn


def load_context(root=ROOT):
    """Archivos del repo que intervienen en la validación."""
    generated = {p.name for p in (STATES_H, ROWS_H, DETECTORS_H, ACTIONS_H)}
    files = sorted((root / "src").glob("*.c")) + sorted((root / "headers").glob("*.h"))
    return {
        "header": read(root / "headers" / STATES_H.name),
        "sources": {p.relative_to(root).as_posix(): strip_comments(read(p)) for p in files if p.name not in generated},
        "mirrors": {p: read(root / p) or "" for p in MIRRORS},
    }


def validate(m, ctx):
    """Devuelve (errores, avisos)."""
    err = check_shape(m)
    if err:
        return err, []
    err = check_names(m)
    ids_err, warn = check_ids(m, ctx["header"])
    det_err, det_warn = check_detectors(m, ctx)
    err += ids_err + det_err
    warn += det_warn
    steps_err = check_steps(m)
    if steps_err:
        return err + steps_err, warn
    rows_err, rows_warn = check_rows(m, ctx)
    err += rows_err
    if rows_err:
        return err, warn + rows_warn
    fw_err, fw_warn = check_firmware(m, ctx)
    return err + fw_err, warn + rows_warn + fw_warn


# --------------------------------------------------------------------------- generación

BANNER = "/* GENERADO por tools/fsm_gen/fsm_gen.py a partir de fsm.json. No editar a mano. */\n"


def comment(text, indent="    "):
    lines = textwrap.wrap(text, 92 - len(indent))
    return "".join(f"{indent}{'/* ' if i == 0 else ' * '}{l}{' */' if i == len(lines) - 1 else ''}\n"
                   for i, l in enumerate(lines))


def gen_enum(items, typedef, count):
    items = sorted(items, key=lambda x: x["id"])
    width = max(len(x["name"]) for x in items)
    body = "".join(f"    {x['name']:<{width}} = {x['id']}, /* {x['desc']} */\n" for x in items)
    return f"typedef enum {{\n{body}    {count:<{width}} = {items[-1]['id'] + 1} /* centinela: último id + 1 */\n}} {typedef};\n"


def gen_names(items, macro):
    items = sorted(items, key=lambda x: x["id"])
    body = ", \\\n".join(f"    [{x['name']}] = \"{x['name']}\"" for x in items)
    return f"#define {macro} {{ \\\n{body} }}\n"


def gen_states_h(m):
    return (f"{BANNER}#ifndef FSM_STATES_H\n#define FSM_STATES_H\n\n"
            "/* El número de estado se publica por MQTT: es fijo y no se reutiliza. */\n"
            f"{gen_enum(m['states'], 'Core1State_t', 'ST_COUNT')}\n"
            "/* EV_CMD_*: comandos de Core 0. iEV_*: eventos internos de Core 1. */\n"
            f"{gen_enum(m['events'], 'Core1Event_t', 'EV_COUNT')}\n"
            "/* Inicializadores de tablas de nombres. Un id retirado queda en NULL. */\n"
            f"{gen_names(m['states'], 'FSM_STATE_NAMES')}\n{gen_names(m['events'], 'FSM_EVENT_NAMES')}\n"
            "#endif /* FSM_STATES_H */\n")


def gen_row(r):
    note = comment(r["comment"]) if r.get("comment") else ""
    return (f"{note}    {{ {r.get('from', 'ST_COUNT')}, {r['event']}, {r['to']},\n"
            f"      {r['action']}, {r.get('guard') or 'NULL'} }},\n")


def gen_rows_h(m):
    desc = {s["name"]: s["desc"] for s in m["states"]}
    local, prev = "", None
    for r in m["transitions"]:
        if r["from"] != prev:
            prev = r["from"]
            local += f"\n    /* --- {prev}: {desc[prev]} --- */\n"
        local += gen_row(r)
    return (f"{BANNER}/* Solo para src/fsm_table.c: usa sus actions y guards, que son static. */\n"
            "#ifndef FSM_ROWS_H\n#define FSM_ROWS_H\n\n"
            "/* Se evalúa primero, en todos los estados salvo ST_FAULT. from == ST_COUNT: cualquiera. */\n"
            f"static const Transition_t GLOBAL[] = {{\n{''.join(gen_row(r) for r in m['global'])}}};\n\n"
            "/* Transiciones de cada estado. Gana la primera fila cuyo guard se cumple. */\n"
            f"static const Transition_t TRANSITIONS[] = {{{local}}};\n\n"
            "#endif /* FSM_ROWS_H */\n")


def c_float(v):
    text = f"{float(v):.7g}"
    return (text if "." in text or "e" in text else text + ".0") + "f"


def num(v):
    return f"{v:g}".replace(".", ",")


def detector_text(d):
    sensor, thr = SENSORS[d["sensor"]], d["threshold"]
    limit = THRESHOLDS[thr]["name"].lower() if isinstance(thr, str) else f"{num(thr)} {sensor['unit']}"
    times = "" if d["samples"] == 1 else f", {d['samples']} lecturas seguidas"
    return f"{sensor['name']} {d['op']} {limit}{times}"


def gen_detectors_h(m):
    body = ""
    for d in m["detectors"]:
        thr = d["threshold"]
        c_thr, value = (THRESHOLDS[thr]["c"], 0) if isinstance(thr, str) else ("DET_THR_FIXED", thr)
        used = [r.get("from", "cualquier estado salvo ST_FAULT") for r in m["global"] + m["transitions"]
                if r["event"] == d["event"]]
        body += comment(f"{detector_text(d)}. Se evalúa en: {', '.join(dict.fromkeys(used)) or 'ningún estado'}")
        body += (f"    {{ {d['event']}, {SENSORS[d['sensor']]['c']}, {'true' if d['op'] == '>' else 'false'},\n"
                 f"      {c_thr}, {c_float(value)}, {d['samples']} }},\n")
    return (f"{BANNER}/* Solo para src/fsm_detect.c. Los campos están en fsm_detect.h (Detector_t). */\n"
            "#ifndef FSM_DETECTORS_H\n#define FSM_DETECTORS_H\n\n"
            "/* Si se cumplen varios en el mismo ciclo, gana el primero. */\n"
            f"static const Detector_t DETECTORS[] = {{\n{body}}};\n\n"
            "#endif /* FSM_DETECTORS_H */\n")


def gen_step(s):
    if s["do"] == "move":
        return f"do_move(ctx, {c_float(s['mm'] * 1000)}, {c_float(s['um_s'])});"
    if s["do"] == "alarm":
        return f"do_alarm(ctx, {ALARMS[s['alarm']]['c']}, {s['severity']});"
    return f"do_{s['do']}(ctx);"


def gen_actions_h(m):
    body = ""
    for a in m["actions"]:
        if "steps" in a:
            steps = "".join(f"    {gen_step(s)}\n" for s in a["steps"])
            body += f"{comment(a['desc'], '')}static void {a['name']}(FsmCtx_t *ctx) {{\n{steps}}}\n\n"
    return (f"{BANNER}/* Solo para src/fsm_table.c: usa sus bloques do_*, que son static. */\n"
            "#ifndef FSM_ACTIONS_H\n#define FSM_ACTIONS_H\n\n"
            f"{body or '/* Ninguna action armada con bloques. */' + chr(10) * 2}"
            "#endif /* FSM_ACTIONS_H */\n")


def generate(m):
    """{ruta relativa al repo: contenido} de todos los headers."""
    return {p.relative_to(ROOT).as_posix(): f(m) for p, f in (
        (STATES_H, gen_states_h), (ROWS_H, gen_rows_h), (DETECTORS_H, gen_detectors_h), (ACTIONS_H, gen_actions_h))}


def format_model(m):
    """JSON con un elemento por línea, para que los diffs se lean."""
    out = []
    for k in TOP_KEYS:
        v = m[k]
        if isinstance(v, list) and v and isinstance(v[0], dict):
            v = "[\n" + ",\n".join("    " + json.dumps(x, ensure_ascii=False) for x in v) + "\n  ]"
        else:
            v = json.dumps(v)
        out.append(f'  "{k}": {v}')
    return "{\n" + ",\n".join(out) + "\n}\n"


def read(path):
    return path.read_text(encoding="utf-8") if path.exists() else None


def main(argv):
    if set(argv) - {"--check", "--format"}:
        print(__doc__)
        return 2
    try:
        m = json.loads(MODEL.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        print(f"ERROR: {MODEL.name}: {e}")
        return 1

    err, warn = validate(m, load_context())
    for w in warn:
        print(f"aviso: {w}")
    if err:
        for e in err:
            print(f"ERROR: {e}")
        print("No se generó nada.")
        return 1

    outputs = {ROOT / p: text for p, text in generate(m).items()}
    if "--format" in argv:
        outputs[MODEL] = format_model(m)
    stale = [p for p, text in outputs.items() if read(p) != text]
    if "--check" in argv:
        for p in stale:
            print(f"ERROR: {p.relative_to(ROOT)} no está al día: correr fsm_gen.py")
    else:
        for p in stale:
            p.write_text(outputs[p], encoding="utf-8")
            print(f"escrito {p.relative_to(ROOT)}")
    print(f"{len(m['states'])} estados, {len(m['events']) - 1} eventos, "
          f"{len(m['global'])} transiciones globales, {len(m['transitions'])} propias y {len(m['detectors'])} detectores")
    return 1 if stale and "--check" in argv else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
