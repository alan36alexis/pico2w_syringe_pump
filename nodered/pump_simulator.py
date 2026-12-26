#!/usr/bin/env python3
"""
pump_simulator.py — Simulador de Bomba de Infusión a Jeringa (Arquitectura EDA)
=============================================================================
Replica el comportamiento del firmware pico2w_syringe_pump bajo el contrato MQTT
moderno multi-rate (EDA):
  - bj/{device_id}/telemetry/session  (QoS 0, 1000 ms)
  - bj/{device_id}/telemetry/realtime (QoS 0, 500 ms)
  - bj/{device_id}/telemetry/diag     (QoS 0, 5000 ms)
  - bj/{device_id}/state              (QoS 1, retain: estado FSM actual)
  - bj/{device_id}/setup              (QoS 1, retain: jeringa y recorrido; aún no está en el firmware)
  - bj/{device_id}/event              (QoS 1, por disparo: FSM transitions y alarmas)
  - bj/{device_id}/status             (QoS 1, retain: online/offline)
  - bj/{device_id}/cmd                (QoS 1, comandos con envelope {"cid":N,"cmd":"..."})
  - bj/{device_id}/cmd/ack            (QoS 1, ACK {"cid":N,"result":"accepted"|"rejected"})

Fuentes de verdad portadas:
  - headers/fsm_states.h     → Core1State_t (22 estados FSM de Core 1)
  - src/mqtt_consumer.c      → Esquemas JSON multi-rate y eventos
  - src/cmd_dispatcher.c     → Pipeline de comandos agnóstico
  - headers/system_config.h  → Constantes clínicas y umbrales de oclusión

Uso rápido:
    python pump_simulator.py --broker localhost --id bj-001
    python pump_simulator.py --broker 192.168.1.100 --id bj-002 --diam 19.05 --cap 20.0

Comandos vía MQTT (tópico: bj/{device_id}/cmd):
    {"cid": 1, "cmd": "fsm_home,1500"}
    {"cid": 2, "cmd": "fsm_dispense,30000,500"}          (hasta 5 tramos: um,um/s,um,um/s,...)
    {"cid": 3, "cmd": "stop"}
    {"cid": 4, "cmd": "pump_select_syringe,14.43,10"}   (aún no está en el firmware)

Inyección de fallas / pruebas (tópico: bj/{device_id}/sim_fault):
    fault_occ          →  simula rampa de oclusión hidráulica
    fault_bubble       →  dispara alarma de burbuja
    fault_clear        →  limpia alarmas y restablece presión
    infuse,<rate>,<vol>→  inicia infusión continua (mL/h, mL)
    bolus,<vol>,<rate> →  dispara bolo (mL, mL/h)
    purge              →  purga rápida
    sim_load,<ml>      →  repone la jeringa con ese volumen
"""

import argparse
import json
import math
import random
import threading
import time
import logging
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Optional, Tuple

import paho.mqtt.client as mqtt

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%H:%M:%S"
)
log = logging.getLogger("BombaSim")

# ---------------------------------------------------------------------------
# Constantes clínicas y cinemáticas
# ---------------------------------------------------------------------------
PI = 3.1415926535

# Umbrales de oclusión (mmHg)
OCC_THRESHOLDS = [225.0, 475.0, 725.0, 975.0]

PURGE_FLOW_RATE_MLH = 1000.0
PURGE_VOLUME_ML = 1.0
KVO_RATE_ML_H = (0.1, 5.0)        # Rango de config_kvo y fsm_kvo

# Límites de fsm_dispense, iguales a los del firmware
DISPENSE_MAX_SEGMENTS = 5
DISPENSE_MIN_SEGMENT_UM = 10.0
DISPENSE_MIN_SEGMENT_S = 0.05

# Actuador lineal: recorrido entre finales de carrera y resolución del encoder
TRAVEL_MM = 84.0
ENCODER_UM_PER_COUNT = 0.5607

# Límites aceptados por pump_select_syringe
SYRINGE_DIAM_MM = (4.0, 35.0)
SYRINGE_CAP_ML  = (1.0, 60.0)

# Períodos de telemetría multi-rate EDA (ms)
PERIOD_REALTIME_MS = 500
PERIOD_SESSION_MS  = 1000
PERIOD_DIAG_MS     = 5000
SIM_TICK_MS        = 100

TMC_FAULTS = ("ot_warn", "ot_shut", "short_a", "short_b", "open_a", "open_b", "uv_cp", "drv_err")
VIN_NOMINAL_V = 15.6  # Batería 4S, ~3,9 V por celda

MMHG_TO_PSI = 0.0193368

# ---------------------------------------------------------------------------
# Estados FSM de Core 1 — 1:1 con headers/fsm_states.h (Core1State_t)
# ---------------------------------------------------------------------------
class Core1State(IntEnum):
    ST_UNHOMED             = 0
    ST_HOMING              = 1
    ST_RELEASING_LSW_START = 2
    ST_READY_AT_HOME       = 3
    ST_SEARCHING_SYRINGE   = 4
    ST_SYRINGE_ENGAGED     = 5
    ST_DISPENSING          = 6
    ST_DISPENSE_COMPLETED  = 7
    ST_SET_NEW_DISPENSE    = 8
    ST_SEARCHING_EOT       = 9
    ST_RELEASING_LSW_END   = 10
    ST_END_OF_TRAVEL       = 11
    ST_FAULT               = 12
    ST_OCCLUSION_STOPPING  = 13
    ST_OCCLUSION_RELEASE   = 14
    ST_OCCLUSION_PAUSED    = 15
    ST_MANUAL_OVERRIDE     = 16
    ST_CALIB_SEEK_START    = 17
    ST_CALIB_SEEK_END      = 18
    ST_BRAKING_LSW_START   = 19
    ST_BRAKING_LSW_END     = 20
    ST_KVO                 = 21

CORE1_STATE_NAMES = {
    Core1State.ST_UNHOMED:             "ST_UNHOMED",
    Core1State.ST_HOMING:              "ST_HOMING",
    Core1State.ST_RELEASING_LSW_START: "ST_RELEASING_LSW_START",
    Core1State.ST_READY_AT_HOME:       "ST_READY_AT_HOME",
    Core1State.ST_SEARCHING_SYRINGE:   "ST_SEARCHING_SYRINGE",
    Core1State.ST_SYRINGE_ENGAGED:     "ST_SYRINGE_ENGAGED",
    Core1State.ST_DISPENSING:          "ST_DISPENSING",
    Core1State.ST_DISPENSE_COMPLETED:  "ST_DISPENSE_COMPLETED",
    Core1State.ST_SET_NEW_DISPENSE:    "ST_SET_NEW_DISPENSE",
    Core1State.ST_SEARCHING_EOT:       "ST_SEARCHING_EOT",
    Core1State.ST_RELEASING_LSW_END:   "ST_RELEASING_LSW_END",
    Core1State.ST_END_OF_TRAVEL:       "ST_END_OF_TRAVEL",
    Core1State.ST_FAULT:               "ST_FAULT",
    Core1State.ST_OCCLUSION_STOPPING:  "ST_OCCLUSION_STOPPING",
    Core1State.ST_OCCLUSION_RELEASE:   "ST_OCCLUSION_RELEASE",
    Core1State.ST_OCCLUSION_PAUSED:    "ST_OCCLUSION_PAUSED",
    Core1State.ST_MANUAL_OVERRIDE:     "ST_MANUAL_OVERRIDE",
    Core1State.ST_CALIB_SEEK_START:    "ST_CALIB_SEEK_START",
    Core1State.ST_CALIB_SEEK_END:      "ST_CALIB_SEEK_END",
    Core1State.ST_BRAKING_LSW_START:   "ST_BRAKING_LSW_START",
    Core1State.ST_BRAKING_LSW_END:     "ST_BRAKING_LSW_END",
    Core1State.ST_KVO:                 "ST_KVO",
}

INFUSING = (Core1State.ST_DISPENSING, Core1State.ST_KVO)

# ---------------------------------------------------------------------------
# Estructuras de datos
# ---------------------------------------------------------------------------
@dataclass
class SyringeProfile:
    internal_diameter_mm: float = 19.05   # BD 20 mL por defecto
    max_capacity_ml: float       = 20.0

@dataclass
class PumpAlarms:
    occlusion:     bool = False
    bubble_in_line: bool = False
    eot:           bool = False
    syringe_empty: bool = False
    drv_fault:     bool = False
    battery_low:   bool = False

@dataclass
class PumpContext:
    session_id:               int        = 1
    target_volume_ml:         float      = 0.0
    infused_volume_ml:        float      = 0.0
    current_rate_ml_h:        float      = 0.0
    segments:                 list       = field(default_factory=list)  # Tramos pendientes: (volumen final, mL/h)
    kvo_enabled:              bool       = False  # Seguir en KVO al terminar la dosis
    kvo_rate_ml_h:            float      = 1.0
    kvo_run_ml_h:             float      = 0.0    # Caudal del KVO en curso; 0 si no hay
    current_pressure_mmhg:    float      = 10.0
    current_pressure_psi:     float      = 0.193
    occlusion_threshold_mmhg: float      = OCC_THRESHOLDS[3]
    elapsed_time_s:           float      = 0.0
    position_mm:              float      = 0.0
    encoder_count:            int        = 0
    encoder_zero_mm:          float      = 0.0  # Origen fijado por fsm_enc_reset
    carriage_mm:              float      = 0.0  # Posición física desde LSW_START
    contact_mm:               Optional[float] = None  # position_mm al acoplar; None sin acople
    travel_calibrated:        bool       = False
    speed_ums:                float      = 0.0
    progress_pct:             Optional[float] = None  # None: no se sabe cuánto falta
    fsm_state:                Core1State = Core1State.ST_READY_AT_HOME
    alarms:                   PumpAlarms = field(default_factory=PumpAlarms)
    pcal_inputs:              dict       = field(default_factory=lambda: {
        "sw_play_stop": 1,
        "sw_bolus": 1,
        "sw_detect_n": 1,
        "chrg_status": 0,
        "batt_install": 0
    })
    override_lsw_start:       Optional[int] = None
    override_lsw_end:         Optional[int] = None
    override_vin:             Optional[float] = None
    power_mode:               str        = "battery"
    tmc_faults:               list       = field(default_factory=list)
    wifi_rssi:                Optional[int] = -58

# ---------------------------------------------------------------------------
# Modelo de Presión
# ---------------------------------------------------------------------------
class PressureModel:
    RAMP_UP_RATE_MMHG_S = 100.0
    RAMP_DOWN_TAU_S     = 3.0
    BASELINE_MEAN_MMHG  = 10.0
    BASELINE_NOISE_MMHG = 2.5
    FLOW_COEFF_MMHG_MLH = 0.05

    def __init__(self):
        self._fault_active = False
        self._current_p = self.BASELINE_MEAN_MMHG

    def inject_occlusion(self):
        self._fault_active = True

    def release(self):
        self._fault_active = False

    def update(self, delta_s: float, rate_ml_h: float, threshold_mmhg: float) -> Tuple[float, float]:
        noise = random.gauss(0, self.BASELINE_NOISE_MMHG * 0.3)
        flow_component = rate_ml_h * self.FLOW_COEFF_MMHG_MLH
        baseline = self.BASELINE_MEAN_MMHG + flow_component

        if self._fault_active:
            target = threshold_mmhg * 1.05
            self._current_p += self.RAMP_UP_RATE_MMHG_S * delta_s
            self._current_p = min(self._current_p, target)
        else:
            diff = self._current_p - baseline
            self._current_p -= diff * (1.0 - math.exp(-delta_s / self.RAMP_DOWN_TAU_S))
            self._current_p = max(self._current_p, 0.0)

        mmhg = max(0.0, self._current_p + noise)
        psi = mmhg * MMHG_TO_PSI
        return mmhg, psi

# ---------------------------------------------------------------------------
# Simulador Principal
# ---------------------------------------------------------------------------
class SyringePumpSimulator:
    def __init__(self, device_id: str, diam_mm: float, cap_ml: float):
        self.device_id = device_id
        self._lock = threading.Lock()

        self._ctx = PumpContext()
        self._t_start = time.monotonic()
        self._set_syringe(diam_mm, cap_ml)
        self._pressure_model = PressureModel()

        self._event_queue: list = []
        self._state_timer: float = 0.0
        self._pending_fsm_transition: Optional[Core1State] = None

        log.info(f"[{self.device_id}] Inicializado. Jeringa: Ø{diam_mm} mm, {cap_ml} mL, Área={self._syringe_area_mm2:.2f} mm²")

    @staticmethod
    def _calc_area(diam_mm: float) -> float:
        r = diam_mm / 2.0
        return PI * r * r

    def _ml_to_mm(self, volume_ml: float) -> float:
        if self._syringe_area_mm2 <= 0:
            return 0.0
        return (volume_ml * 1000.0) / self._syringe_area_mm2

    def _set_syringe(self, diam_mm: float, cap_ml: float):
        self._syringe = SyringeProfile(diam_mm, cap_ml)
        self._syringe_area_mm2 = self._calc_area(diam_mm)
        self._load(cap_ml)

    def _load(self, volume_ml: float):
        """Jeringa recién colocada. Lo que no entra en el recorrido no se puede infundir."""
        max_ml = TRAVEL_MM * self._syringe_area_mm2 / 1000.0
        self._loaded_ml = min(volume_ml, self._syringe.max_capacity_ml, max_ml)
        ctx = self._ctx
        ctx.infused_volume_ml = ctx.target_volume_ml = ctx.current_rate_ml_h = 0.0
        ctx.elapsed_time_s = ctx.progress_pct = 0.0
        ctx.contact_mm = None
        ctx.alarms.syringe_empty = False

    def _plunger_mm(self) -> float:
        """Dónde está el émbolo: vacía la jeringa justo al final del recorrido."""
        return TRAVEL_MM - self._ml_to_mm(self._loaded_ml - self._ctx.infused_volume_ml)

    def _move_to(self, carriage_mm: float):
        ctx = self._ctx
        ctx.carriage_mm = carriage_mm
        ctx.position_mm = carriage_mm - ctx.encoder_zero_mm
        ctx.encoder_count = round(ctx.position_mm * 1000.0 / ENCODER_UM_PER_COUNT)

    def _engage(self):
        """El carro toca el émbolo. Sin homing, la posición no tiene referencia."""
        self._move_to(self._plunger_mm())
        if self._ctx.encoder_zero_mm == 0.0:
            self._ctx.contact_mm = self._ctx.position_mm

    def _start_dispense(self, segments: list):
        """segments: [(mL, mL/h), ...]. Cada tramo termina en su volumen acumulado."""
        ctx = self._ctx
        if ctx.contact_mm is None:
            self._engage()
        self._cancel_infusion()
        end_ml = ctx.infused_volume_ml
        for volume_ml, rate_ml_h in segments:
            end_ml = min(end_ml + volume_ml, self._loaded_ml)
            ctx.segments.append((end_ml, rate_ml_h))
        ctx.target_volume_ml = end_ml
        self._run_infusion()

    def _start_kvo(self, rate_ml_h: float):
        ctx = self._ctx
        if ctx.contact_mm is None:
            self._engage()
        self._cancel_infusion()
        ctx.kvo_run_ml_h = rate_ml_h
        self._run_infusion()

    def _run_infusion(self):
        """Pone en marcha lo pendiente: el KVO en curso, el próximo tramo, o el fin de la dosis."""
        ctx = self._ctx
        if ctx.kvo_run_ml_h > 0:
            ctx.current_rate_ml_h = ctx.kvo_run_ml_h
            self._set_fsm_state(Core1State.ST_KVO)
        elif ctx.segments:
            ctx.current_rate_ml_h = ctx.segments[0][1]
            self._set_fsm_state(Core1State.ST_DISPENSING)
        elif ctx.kvo_enabled:
            self._start_kvo(ctx.kvo_rate_ml_h)
        else:
            ctx.current_rate_ml_h = ctx.speed_ums = 0.0
            self._set_fsm_state(Core1State.ST_DISPENSE_COMPLETED)

    def _cancel_infusion(self):
        """Borra los tramos pendientes y el KVO en curso. La configuración de KVO se conserva."""
        ctx = self._ctx
        ctx.segments = []
        ctx.kvo_run_ml_h = ctx.current_rate_ml_h = ctx.speed_ums = 0.0

    def _start_move(self, state: Core1State, duration_s: float, next_state: Core1State):
        self._ctx.contact_mm = None
        self._cancel_infusion()
        self._set_fsm_state(state)
        self._state_timer = duration_s
        self._pending_fsm_transition = next_state
        self._move_start_mm = self._ctx.carriage_mm
        # Sin referencia del encoder tampoco se sabe cuánto falta hasta un switch
        unknown = state == Core1State.ST_SEARCHING_SYRINGE or self._ctx.encoder_zero_mm
        self._ctx.progress_pct = None if unknown else 0.0

    def _advance_move(self, delta_s: float):
        """Mueve el carro hacia el destino del estado, para llegar cuando vence el temporizador."""
        st = self._ctx.fsm_state
        if st in (Core1State.ST_HOMING, Core1State.ST_CALIB_SEEK_START):
            target = 0.0
        elif st == Core1State.ST_SEARCHING_SYRINGE:
            target = self._plunger_mm()
        elif st in (Core1State.ST_SEARCHING_EOT, Core1State.ST_CALIB_SEEK_END):
            target = TRAVEL_MM
        else:
            return
        pos = self._ctx.carriage_mm
        self._move_to(pos + (target - pos) * min(1.0, delta_s / max(self._state_timer, 1e-6)))
        if self._ctx.progress_pct is not None:
            total = target - self._move_start_mm
            moved = self._ctx.carriage_mm - self._move_start_mm
            self._ctx.progress_pct = min(100.0, moved / total * 100.0) if total else 100.0

    def _ml_h_to_um_s(self, rate_ml_h: float) -> float:
        mm_h = self._ml_to_mm(rate_ml_h)
        return (mm_h / 3600.0) * 1000.0

    def _um_s_to_ml_h(self, vel_ums: float) -> float:
        return vel_ums * 3600.0 * self._syringe_area_mm2 / 1e6

    @staticmethod
    def _floats(text: str) -> list:
        """Números separados por comas. Vacío si alguno no es válido."""
        try:
            v = [float(x) for x in text.split(",")]
        except ValueError:
            return []
        return v if all(map(math.isfinite, v)) else []

    def pop_events(self) -> list:
        with self._lock:
            evs = list(self._event_queue)
            self._event_queue.clear()
            return evs

    def _set_fsm_state(self, new_state: Core1State):
        if self._ctx.fsm_state != new_state:
            prev = self._ctx.fsm_state
            self._ctx.fsm_state = new_state
            self._event_queue.append({
                "type": "state",
                "from": int(prev),
                "to":   int(new_state)
            })
            log.info(f"[{self.device_id}] FSM: {CORE1_STATE_NAMES[prev]} → {CORE1_STATE_NAMES[new_state]}")

    def _check_alarms(self):
        ctx = self._ctx
        alm = ctx.alarms

        # 1. Oclusión
        if ctx.current_pressure_mmhg >= ctx.occlusion_threshold_mmhg:
            if not alm.occlusion:
                alm.occlusion = True
                self._set_fsm_state(Core1State.ST_OCCLUSION_STOPPING)
                ctx.current_rate_ml_h = 0.0
                ctx.speed_ums = 0.0
                self._event_queue.append({"type": "alarm", "code": "occ", "level": 2})
                log.warning(f"[{self.device_id}] ALARMA OCLUSIÓN: {ctx.current_pressure_mmhg:.1f} mmHg ≥ {ctx.occlusion_threshold_mmhg:.1f} mmHg")
                # Auto anti-bolus programado en 0.5s
                self._state_timer = 0.5
                self._pending_fsm_transition = Core1State.ST_OCCLUSION_RELEASE
        else:
            alm.occlusion = False

        # 2. Fin de infusión
        if ctx.fsm_state == Core1State.ST_DISPENSING and ctx.infused_volume_ml >= ctx.segments[0][0]:
            ctx.segments.pop(0)
            finished = not ctx.segments
            self._run_infusion()
            if finished:
                self._event_queue.append({"type": "info", "msg": "dispense_finished"})
                log.info(f"[{self.device_id}] Infusión objetivo completada")

        # 3. Límite de jeringa vacía / EOT
        if ctx.infused_volume_ml >= self._loaded_ml:
            if not alm.syringe_empty:
                alm.syringe_empty = True
                self._cancel_infusion()
                self._set_fsm_state(Core1State.ST_END_OF_TRAVEL)
                self._event_queue.append({"type": "alarm", "code": "eot", "level": 3})
                log.warning(f"[{self.device_id}] ALARMA FIN DE RECORRIDO / JERINGA VACÍA")

    def tick(self, delta_ms: int):
        if delta_ms <= 0:
            return
        with self._lock:
            ctx = self._ctx
            delta_s = delta_ms / 1000.0

            # Manejo de transiciones diferidas (simula movimiento mecánico real)
            if self._pending_fsm_transition is not None:
                self._advance_move(delta_s)
                self._state_timer -= delta_s
                if self._state_timer <= 0:
                    next_st = self._pending_fsm_transition
                    self._pending_fsm_transition = None
                    if ctx.fsm_state == Core1State.ST_CALIB_SEEK_END:
                        ctx.travel_calibrated = True
                    self._set_fsm_state(next_st)

                    # Al tocar un switch, la operación está completa y hay referencia
                    if next_st in (Core1State.ST_RELEASING_LSW_START, Core1State.ST_END_OF_TRAVEL):
                        ctx.progress_pct = 100.0
                    # Encadenamientos de estados
                    if next_st == Core1State.ST_RELEASING_LSW_START:
                        ctx.encoder_zero_mm = 0.0
                        self._move_to(0.0)
                        self._state_timer = 0.5
                        self._pending_fsm_transition = Core1State.ST_READY_AT_HOME
                    elif next_st == Core1State.ST_SYRINGE_ENGAGED:
                        self._engage()
                    elif next_st == Core1State.ST_CALIB_SEEK_END:
                        ctx.encoder_zero_mm = 0.0
                        self._move_to(0.0)
                        self._move_start_mm = 0.0
                        ctx.progress_pct = 0.0
                        self._state_timer = 1.5
                        self._pending_fsm_transition = Core1State.ST_END_OF_TRAVEL
                    elif next_st == Core1State.ST_OCCLUSION_RELEASE:
                        self._state_timer = 0.8
                        self._pending_fsm_transition = Core1State.ST_OCCLUSION_PAUSED

            # Actualizar modelo de presión
            ctx.current_pressure_mmhg, ctx.current_pressure_psi = self._pressure_model.update(
                delta_s, ctx.current_rate_ml_h, ctx.occlusion_threshold_mmhg
            )

            # Integración de volumen y cinemática mientras infunde
            if ctx.fsm_state in INFUSING:
                ctx.elapsed_time_s += delta_s
                rate_ml_s = ctx.current_rate_ml_h / 3600.0
                delta_ml  = rate_ml_s * delta_s
                limit_ml = ctx.segments[0][0] if ctx.segments else self._loaded_ml
                ctx.infused_volume_ml = min(ctx.infused_volume_ml + delta_ml, limit_ml)

                self._move_to(self._plunger_mm())
                ctx.speed_ums = self._ml_h_to_um_s(ctx.current_rate_ml_h)

                if ctx.fsm_state == Core1State.ST_KVO:
                    ctx.progress_pct = 100.0
                elif ctx.target_volume_ml > 0:
                    ctx.progress_pct = min(100.0, (ctx.infused_volume_ml / ctx.target_volume_ml) * 100.0)
                else:
                    ctx.progress_pct = 0.0

                self._check_alarms()
            else:
                ctx.speed_ums = 0.0

    # -----------------------------------------------------------------------
    # Generadores de Telemetría EDA multi-rate (byte-exactos al firmware)
    # -----------------------------------------------------------------------
    def _power_status(self) -> Tuple[str, int, str]:
        """Modo, cargando y porcentaje, con las reglas de src/power_logic.c."""
        ctx = self._ctx
        vin = ctx.override_vin if ctx.override_vin is not None else VIN_NOMINAL_V
        if vin < 6.0:
            ctx.power_mode = "unknown"
        elif vin > 20.35:
            ctx.power_mode = "line"
        elif vin < 19.25 or ctx.power_mode == "unknown":
            ctx.power_mode = "battery"

        charging = int(ctx.power_mode == "line" and ctx.pcal_inputs["batt_install"] == 0
                       and ctx.pcal_inputs["chrg_status"] == 0)
        if ctx.power_mode != "battery":
            return ctx.power_mode, charging, "null"
        pct = (vin - 12.0) * 50.0 / 2.8 if vin < 14.8 else 50.0 + (vin - 14.8) * 25.0
        return ctx.power_mode, charging, str(int(min(100.0, max(0.0, pct)) + 0.5))

    def get_session_json(self) -> str:
        with self._lock:
            ctx = self._ctx
            mode, charging, pct = self._power_status()
            return (
                f'{{"session_id":{ctx.session_id},'
                f'"fsm_state":{int(ctx.fsm_state)},'
                f'"infused_ml":{ctx.infused_volume_ml:.2f},'
                f'"target_ml":{ctx.target_volume_ml:.2f},'
                f'"rate_ml_h":{ctx.current_rate_ml_h:.1f},'
                f'"elapsed_s":{int(ctx.elapsed_time_s)},'
                f'"pressure_mmhg":{ctx.current_pressure_mmhg:.1f},'
                f'"position_mm":{ctx.position_mm:.2f},'
                f'"speed_ums":{ctx.speed_ums:.1f},'
                f'"progress_pct":{"null" if ctx.progress_pct is None else format(ctx.progress_pct, ".1f")},'
                f'"travel_pct":{"null" if ctx.encoder_zero_mm else format(min(100.0, ctx.carriage_mm / TRAVEL_MM * 100.0), ".1f")},'
                f'"power_mode":"{mode}","charging":{charging},"battery_pct":{pct},'
                f'"kvo_en":{int(ctx.kvo_enabled)},"kvo_ml_h":{ctx.kvo_rate_ml_h:.1f}}}'
            )

    def get_diag_json(self) -> str:
        with self._lock:
            return json.dumps({
                "uptime_s": int(time.monotonic() - self._t_start),
                "heap_min_free": 98304,
                "wifi_rssi": self._ctx.wifi_rssi,
                "mqtt_tx_drops": 0,
                "mqtt_rx_drops": 0,
                "tmc_uart": 1,
                "tmc_faults": list(self._ctx.tmc_faults)
            })

    def get_state_json(self) -> str:
        with self._lock:
            return f'{{"fsm_state":{int(self._ctx.fsm_state)}}}'

    def get_setup_json(self) -> str:
        with self._lock:
            ctx = self._ctx
            return json.dumps({
                "syringe_ml": self._syringe.max_capacity_ml,
                "syringe_diam_mm": round(self._syringe.internal_diameter_mm, 2),
                "travel_mm": TRAVEL_MM,
                "travel_calibrated": int(ctx.travel_calibrated),
                "contact_mm": None if ctx.contact_mm is None else round(ctx.contact_mm, 2)
            })

    def get_realtime_json(self) -> str:
        with self._lock:
            ctx = self._ctx

            # 1. Limit switches (GP10: LSW_START, GP11: LSW_END)
            if ctx.override_lsw_start is not None:
                at_start = ctx.override_lsw_start
            else:
                at_start = 1 if (ctx.fsm_state in (Core1State.ST_HOMING, Core1State.ST_RELEASING_LSW_START) or ctx.carriage_mm <= 0.05) else 0

            if ctx.override_lsw_end is not None:
                at_end = ctx.override_lsw_end
            else:
                at_end = 1 if (ctx.fsm_state in (Core1State.ST_END_OF_TRAVEL, Core1State.ST_RELEASING_LSW_END) or ctx.carriage_mm >= TRAVEL_MM - 0.05) else 0

            # 2. ADC Channels (FRC_SENS GP26, BUB_SENS GP27, VIN_SENS GP28)
            p_ratio = min(max(ctx.current_pressure_mmhg / max(ctx.occlusion_threshold_mmhg, 100.0), 0.0), 1.25)
            frc_v = min(3.3, max(0.0, 0.72 + (p_ratio * 1.85) + random.gauss(0, 0.008)))
            frc_raw = int(frc_v * 4095.0 / 3.3)

            if ctx.alarms.bubble_in_line:
                bub_v = max(0.0, 0.35 + random.gauss(0, 0.02))
            else:
                bub_v = min(3.3, 3.10 + random.gauss(0, 0.015))
            bub_raw = int(bub_v * 4095.0 / 3.3)

            # VIN_SENS (GP28 - ADC2): Li-Ion 4S (10V - 26V rango, óptimo 12.0V - 16.8V)
            # Divisor resistivo: 100k serie + 10k paralelo a GND => Factor 11:1 (V_adc = V_in / 11)
            if ctx.override_vin is not None:
                vin_supply = max(0.0, ctx.override_vin + random.gauss(0, 0.01))
            else:
                vin_supply = VIN_NOMINAL_V + random.gauss(0, 0.02)  # Batería 4S nominal (~3.9V / celda)

            vin_adc_v = min(3.3, max(0.0, vin_supply / 11.0))
            vin_raw = int(vin_adc_v * 4095.0 / 3.3)

            # 3. Motor PAP (TMC2209)
            is_moving = ctx.fsm_state in (
                *INFUSING, Core1State.ST_HOMING,
                Core1State.ST_SEARCHING_SYRINGE, Core1State.ST_OCCLUSION_RELEASE,
                Core1State.ST_SEARCHING_EOT, Core1State.ST_CALIB_SEEK_START,
                Core1State.ST_CALIB_SEEK_END
            )
            ena = 1 if is_moving else 0

            if ctx.fsm_state in (Core1State.ST_HOMING, Core1State.ST_OCCLUSION_RELEASE, Core1State.ST_CALIB_SEEK_START):
                dir_val = 0
                dir_str = "REVERSE"
            elif is_moving:
                dir_val = 1
                dir_str = "FORWARD"
            else:
                dir_val = 0
                dir_str = "IDLE"

            # StallGuard (SG_RESULT: 0 - 1023)
            if not is_moving:
                sg = 0
            elif ctx.fsm_state in (Core1State.ST_OCCLUSION_STOPPING, Core1State.ST_OCCLUSION_RELEASE):
                sg = random.randint(18, 48)
            elif ctx.current_pressure_mmhg >= (ctx.occlusion_threshold_mmhg * 0.8):
                sg = random.randint(65, 115)
            elif ctx.fsm_state in INFUSING:
                sg = int(max(75, 420 - (p_ratio * 240) + random.gauss(0, 8)))
            else:
                sg = int(max(90, 390 + random.gauss(0, 12)))

            data = {
                "lsw": {
                    "start": at_start,
                    "end": at_end
                },
                "encoder": {
                    "count": ctx.encoder_count,
                    "position_mm": round(ctx.position_mm, 2)
                },
                "adc": {
                    "frc_sens_v": round(frc_v, 3),
                    "frc_sens_raw": frc_raw,
                    "bub_sens_v": round(bub_v, 3),
                    "bub_sens_raw": bub_raw,
                    "vin_sens_v": round(vin_supply, 2),
                    "vin_sens_raw": vin_raw
                },
                "pcal9555": dict(ctx.pcal_inputs),
                "motor": {
                    "ena": ena,
                    "dir": dir_val,
                    "dir_str": dir_str,
                    "stallguard": sg
                }
            }
            return json.dumps(data)

    # -----------------------------------------------------------------------
    # Parser de Comandos (Pipeline idéntico a cmd_dispatcher.c)
    # -----------------------------------------------------------------------
    def parse_and_execute(self, cmd_str: str) -> Tuple[str, Optional[str]]:
        cmd = cmd_str.strip()
        log.debug(f"[{self.device_id}] CMD recibido: {cmd}")

        with self._lock:
            ctx = self._ctx

            # STOP inmediato o suave
            if cmd.lower() in ("stop", "stop_imm"):
                self._cancel_infusion()
                self._pending_fsm_transition = None
                self._set_fsm_state(Core1State.ST_READY_AT_HOME)
                return ("accepted", None)

            # FSM HOME
            if cmd.startswith("fsm_home"):
                self._start_move(Core1State.ST_HOMING, 1.0, Core1State.ST_RELEASING_LSW_START)
                return ("accepted", None)

            # FSM SEARCH SYRINGE
            if cmd.startswith("fsm_search,") or cmd == "fsm_search":
                self._start_move(Core1State.ST_SEARCHING_SYRINGE, 1.2, Core1State.ST_SYRINGE_ENGAGED)
                return ("accepted", None)

            # FSM DISPENSE: fsm_dispense,<um_1>,<um/s_1>[,...,<um_5>,<um/s_5>]
            if cmd.startswith("fsm_dispense,"):
                v = self._floats(cmd[13:])
                plan = list(zip(v[::2], v[1::2]))
                if not v or len(v) % 2 or len(plan) > DISPENSE_MAX_SEGMENTS or any(
                        ums <= 0 or um < DISPENSE_MIN_SEGMENT_UM or um / ums < DISPENSE_MIN_SEGMENT_S
                        for um, ums in plan):
                    return ("rejected", "bad_format")
                if ctx.fsm_state not in (Core1State.ST_SYRINGE_ENGAGED, Core1State.ST_SET_NEW_DISPENSE,
                                         Core1State.ST_KVO):
                    return ("rejected", "invalid_state")
                if sum(um for um, _ in plan) > (TRAVEL_MM - ctx.position_mm) * 1000.0 + 1e-6:
                    return ("rejected", "exceeds_travel")
                ctx.session_id += 1
                self._start_dispense([(um * self._syringe_area_mm2 / 1e6, self._um_s_to_ml_h(ums))
                                      for um, ums in plan])
                return ("accepted", None)

            # FSM KVO: fsm_kvo[,<um/s>]. Sin velocidad usa el caudal de config_kvo
            if cmd == "fsm_kvo" or cmd.startswith("fsm_kvo,"):
                rate = ctx.kvo_rate_ml_h
                if cmd != "fsm_kvo":
                    v = self._floats(cmd[8:])
                    rate = self._um_s_to_ml_h(v[0]) if len(v) == 1 else 0.0
                    if not KVO_RATE_ML_H[0] * 0.99 <= rate <= KVO_RATE_ML_H[1] * 1.01:
                        return ("rejected", "bad_format")
                if ctx.fsm_state not in (Core1State.ST_SYRINGE_ENGAGED, Core1State.ST_DISPENSE_COMPLETED,
                                         Core1State.ST_SET_NEW_DISPENSE, Core1State.ST_KVO):
                    return ("rejected", "invalid_state")
                self._start_kvo(rate)
                return ("accepted", None)

            # KVO al terminar la dosis: config_kvo,<0|1>[,<mL/h>]
            if cmd.startswith("config_kvo,"):
                v = self._floats(cmd[11:])
                rate = round(v[1], 1) if len(v) == 2 else ctx.kvo_rate_ml_h
                if len(v) not in (1, 2) or v[0] not in (0.0, 1.0) or not (
                        KVO_RATE_ML_H[0] <= rate <= KVO_RATE_ML_H[1]):
                    return ("rejected", "bad_format")
                ctx.kvo_enabled, ctx.kvo_rate_ml_h = v[0] == 1.0, rate
                return ("accepted", None)

            # FSM SEARCH EOT
            if cmd == "fsm_search_eot":
                self._start_move(Core1State.ST_SEARCHING_EOT, 1.5, Core1State.ST_END_OF_TRAVEL)
                return ("accepted", None)

            # FSM RESET
            if cmd == "fsm_reset":
                ctx.infused_volume_ml = 0.0
                ctx.target_volume_ml  = 0.0
                self._cancel_infusion()
                ctx.elapsed_time_s    = 0.0
                ctx.encoder_zero_mm   = 0.0
                ctx.contact_mm        = None
                self._move_to(0.0)
                ctx.progress_pct      = 0.0
                ctx.alarms            = PumpAlarms()
                self._pressure_model.release()
                self._pending_fsm_transition = None
                self._set_fsm_state(Core1State.ST_READY_AT_HOME)
                return ("accepted", None)

            # FSM CONTINUE: espera una dosis nueva
            if cmd == "fsm_cont":
                if ctx.fsm_state != Core1State.ST_DISPENSE_COMPLETED:
                    return ("rejected", "invalid_state")
                self._set_fsm_state(Core1State.ST_SET_NEW_DISPENSE)
                return ("accepted", None)

            # FSM RESUME: sigue con el tramo o el KVO que interrumpió la oclusión
            if cmd == "fsm_resume":
                if ctx.fsm_state != Core1State.ST_OCCLUSION_PAUSED:
                    return ("rejected", "invalid_state")
                ctx.alarms.occlusion = False
                self._run_infusion()
                return ("accepted", None)

            # FSM OCCLUSION RELEASE
            if cmd == "fsm_occ_rel":
                self._pressure_model.release()
                ctx.alarms.occlusion = False
                self._set_fsm_state(Core1State.ST_OCCLUSION_RELEASE)
                self._state_timer = 0.6
                self._pending_fsm_transition = Core1State.ST_OCCLUSION_PAUSED
                return ("accepted", None)

            # Encoder a cero: no cambia el estado de la FSM ni el volumen infundido
            if cmd.startswith("fsm_enc_reset"):
                ctx.encoder_zero_mm = ctx.carriage_mm
                ctx.contact_mm = None
                self._move_to(ctx.carriage_mm)
                return ("accepted", None)

            # Selección de jeringa: solo sin jeringa acoplada (UNHOMED o en home)
            if cmd.startswith("pump_select_syringe,"):
                try:
                    diam_mm, cap_ml = (float(x) for x in cmd.split(",")[1:])
                except ValueError:
                    return ("rejected", "bad_format")
                if not (SYRINGE_DIAM_MM[0] <= diam_mm <= SYRINGE_DIAM_MM[1]
                        and SYRINGE_CAP_ML[0] <= cap_ml <= SYRINGE_CAP_ML[1]):
                    return ("rejected", "bad_format")
                if ctx.fsm_state not in (Core1State.ST_UNHOMED, Core1State.ST_READY_AT_HOME):
                    return ("rejected", "invalid_state")
                self._set_syringe(diam_mm, cap_ml)
                log.info(f"[{self.device_id}] Jeringa: Ø{diam_mm} mm, {cap_ml} mL, se pueden infundir {self._loaded_ml:.1f} mL")
                return ("accepted", None)

            # FSM CALIBRATE
            if cmd.startswith("fsm_calibrate"):
                self._start_move(Core1State.ST_CALIB_SEEK_START, 1.0, Core1State.ST_CALIB_SEEK_END)
                return ("accepted", None)

            # Fallback cinemático crudo: TARGET_UM,VELOCITY_UMS
            if "," in cmd:
                parts = cmd.split(",")
                if len(parts) == 2:
                    try:
                        target_um = float(parts[0])
                        vel_ums   = float(parts[1])
                        target_ml = (target_um / 1000.0) * self._syringe_area_mm2 / 1000.0
                        self._start_dispense([(target_ml, self._um_s_to_ml_h(vel_ums))])
                        return ("accepted", None)
                    except ValueError:
                        pass

            # Comandos de configuración aceptados silenciosamente
            if any(cmd.startswith(prefix) for prefix in (
                "config_wifi,", "config_mqtt,", "config_thresholds,", "set_occ_thresh,",
                "set_syringe_thresh,", "set_occ_rel_thresh,", "config_antibolus,",
                "set_antibolus_auto,", "config_save", "config_info")):
                log.info(f"[{self.device_id}] Config aplicada: {cmd}")
                return ("accepted", None)

            log.warning(f"[{self.device_id}] Comando no reconocido: {cmd}")
            return ("rejected", "unknown_cmd")

    # -----------------------------------------------------------------------
    # Inyección de fallas / atajos de simulación (tópico sim_fault)
    # -----------------------------------------------------------------------
    def parse_sim_command(self, payload: str):
        cmd = payload.strip()

        if cmd == "fault_occ":
            with self._lock:
                self._pressure_model.inject_occlusion()
            log.info(f"[{self.device_id}] SIM: Inyección de oclusión activada")

        elif cmd == "fault_bubble":
            with self._lock:
                self._ctx.alarms.bubble_in_line = True
                self._pending_fsm_transition = None
                self._cancel_infusion()
                self._set_fsm_state(Core1State.ST_FAULT)
                self._event_queue.append({"type": "alarm", "code": "bub", "level": 2})
            log.warning(f"[{self.device_id}] SIM: Alarma de burbuja inyectada")

        elif cmd == "fault_clear":
            with self._lock:
                self._ctx.alarms = PumpAlarms()
                self._pressure_model.release()
                self._ctx.override_lsw_start = None
                self._ctx.override_lsw_end = None
                self._ctx.override_vin = None
                self._ctx.tmc_faults = []
                self._ctx.wifi_rssi = -58
                self._ctx.pcal_inputs = {
                    "sw_play_stop": 1,
                    "sw_bolus": 1,
                    "sw_detect_n": 1,
                    "chrg_status": 0,
                    "batt_install": 0
                }
                if self._ctx.fsm_state == Core1State.ST_FAULT:
                    self._set_fsm_state(Core1State.ST_READY_AT_HOME)
            log.info(f"[{self.device_id}] SIM: Fallas limpiadas y presión normalizada")

        elif cmd.startswith("sim_vin,"):
            try:
                val = float(cmd[8:].strip())
                with self._lock:
                    self._ctx.override_vin = val
                log.info(f"[{self.device_id}] SIM: VIN_SENS override -> {val:.2f}V")
            except ValueError:
                pass

        elif cmd.startswith("sim_tmc,"):
            faults = [f for f in cmd[8:].split(",") if f in TMC_FAULTS]
            with self._lock:
                self._ctx.tmc_faults = faults
            log.info(f"[{self.device_id}] SIM: fallas TMC2209 -> {faults}")

        elif cmd.startswith("sim_rssi,"):
            try:
                val = int(cmd[9:])
                with self._lock:
                    self._ctx.wifi_rssi = val if val < 0 else None
                log.info(f"[{self.device_id}] SIM: RSSI -> {val}")
            except ValueError:
                pass

        elif cmd.startswith("sim_pcal,"):
            parts = cmd[9:].split(",")
            if len(parts) == 2:
                key, val = parts[0].strip(), int(parts[1])
                with self._lock:
                    if key in self._ctx.pcal_inputs:
                        self._ctx.pcal_inputs[key] = val
                        log.info(f"[{self.device_id}] SIM: PCAL9555 {key} -> {val}")

        elif cmd.startswith("sim_load,"):
            try:
                val = float(cmd[9:])
            except ValueError:
                val = 0.0
            with self._lock:
                ok = 0.0 < val <= self._syringe.max_capacity_ml and self._ctx.fsm_state in (
                    Core1State.ST_UNHOMED, Core1State.ST_READY_AT_HOME)
                if ok:
                    self._load(val)
            log.info(f"[{self.device_id}] SIM: carga de jeringa {cmd[9:]} mL -> {'ok' if ok else 'rechazada'}")

        elif cmd.startswith("sim_lsw,"):
            parts = cmd[8:].split(",")
            if len(parts) == 2:
                sw, val = parts[0].strip().lower(), int(parts[1])
                with self._lock:
                    if sw == "start":
                        self._ctx.override_lsw_start = val
                    elif sw == "end":
                        self._ctx.override_lsw_end = val
                    log.info(f"[{self.device_id}] SIM: LSW {sw} override -> {val}")

        elif cmd.startswith("infuse,"):
            parts = cmd[7:].split(",")
            if len(parts) == 2:
                rate_ml_h = float(parts[0])
                target_ml = float(parts[1])
                with self._lock:
                    self._ctx.session_id += 1
                    self._start_dispense([(target_ml, rate_ml_h)])
                log.info(f"[{self.device_id}] SIM: Infundiendo {rate_ml_h:.1f} mL/h hasta {target_ml:.1f} mL")

        elif cmd.startswith("bolus,"):
            parts = cmd[6:].split(",")
            if len(parts) == 2:
                vol_ml, rate_ml_h = float(parts[0]), float(parts[1])
                with self._lock:
                    self._start_dispense([(vol_ml, rate_ml_h)])
                log.info(f"[{self.device_id}] SIM: Bolo {vol_ml:.1f} mL @ {rate_ml_h:.1f} mL/h")

        elif cmd == "purge":
            with self._lock:
                self._start_dispense([(PURGE_VOLUME_ML, PURGE_FLOW_RATE_MLH)])
            log.info(f"[{self.device_id}] SIM: Purga")

        else:
            log.warning(f"[{self.device_id}] SIM: Comando desconocido: {cmd}")

# ---------------------------------------------------------------------------
# Cliente MQTT Multi-rate EDA
# ---------------------------------------------------------------------------
class PumpMQTTClient:
    RECONNECT_BACKOFF_S = [2, 5, 10, 30]

    def __init__(self, sim: SyringePumpSimulator, broker: str, port: int):
        self.sim    = sim
        self.broker = broker
        self.port   = port
        self._id    = sim.device_id

        # Tópicos modernos EDA
        self.topic_realtime  = f"bj/{self._id}/telemetry/realtime"
        self.topic_diag      = f"bj/{self._id}/telemetry/diag"
        self.topic_state     = f"bj/{self._id}/state"
        self.topic_setup     = f"bj/{self._id}/setup"
        self.topic_session   = f"bj/{self._id}/telemetry/session"
        self.topic_event     = f"bj/{self._id}/event"
        self.topic_status    = f"bj/{self._id}/status"
        self.topic_cmd       = f"bj/{self._id}/cmd"
        self.topic_cmd_ack   = f"bj/{self._id}/cmd/ack"
        self.topic_sim_fault = f"bj/{self._id}/sim_fault"

        self._client = mqtt.Client(client_id=f"sim_{self._id}", clean_session=True, protocol=mqtt.MQTTv311)
        self._client.on_connect    = self._on_connect
        self._client.on_disconnect = self._on_disconnect
        self._client.on_message    = self._on_message

        # LWT idéntico al firmware (bj/{id}/status retain=true)
        self._client.will_set(
            self.topic_status,
            payload=json.dumps({"state": "offline", "id": self._id, "type": "simulator"}),
            qos=1,
            retain=True
        )

        self._setup_sent  = None
        self._connected   = False
        self._backoff_idx = 0
        self._stop_event  = threading.Event()

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self._connected   = True
            self._backoff_idx = 0
            log.info(f"[{self._id}] Conectado a {self.broker}:{self.port}")

            # Online con retain
            client.publish(
                self.topic_status,
                json.dumps({"state": "online", "id": self._id, "type": "simulator", "fw": "v1.0.0-eda"}),
                qos=1, retain=True
            )

            self._publish_state()
            self._setup_sent = None  # Se vuelve a publicar en cada conexión

            client.subscribe(self.topic_cmd,       qos=1)
            client.subscribe(self.topic_sim_fault, qos=0)
            log.info(f"[{self._id}] Suscrito a comandos: {self.topic_cmd} | {self.topic_sim_fault}")
        else:
            log.error(f"[{self._id}] Error conexión MQTT rc={rc}")

    def _publish_state(self):
        self._client.publish(self.topic_state, self.sim.get_state_json(), qos=1, retain=True)

    def _publish_setup_if_changed(self):
        setup = self.sim.get_setup_json()
        if setup != self._setup_sent:
            self._client.publish(self.topic_setup, setup, qos=1, retain=True)
            self._setup_sent = setup

    def _on_disconnect(self, client, userdata, rc):
        self._connected = False
        if rc != 0:
            log.warning(f"[{self._id}] Desconexión inesperada (rc={rc})")

    def _on_message(self, client, userdata, msg):
        payload = msg.payload.decode("utf-8", errors="replace").strip()

        if msg.topic == self.topic_sim_fault:
            self.sim.parse_sim_command(payload)
            return

        if msg.topic == self.topic_cmd:
            cid, cmd_str = self._parse_envelope(payload)
            if cmd_str is None:
                result, reason = "rejected", "bad_format"
            else:
                result, reason = self.sim.parse_and_execute(cmd_str)

            ack = {"cid": cid, "result": result}
            if reason:
                ack["reason"] = reason
            client.publish(self.topic_cmd_ack, json.dumps(ack), qos=1)

    @staticmethod
    def _parse_envelope(payload: str) -> Tuple[Optional[int], Optional[str]]:
        """Mismas reglas que src/mqtt_envelope.c: JSON, o texto plano solo para STOP."""
        if not payload.startswith("{"):
            return None, payload if payload in ("stop", "stop_imm", "STOP", "STOP_IMM") else None
        try:
            obj = json.loads(payload)
        except json.JSONDecodeError:
            return None, None
        cid = obj.get("cid")
        if cid is not None and (type(cid) is not int or cid < 0):
            return None, None
        cmd = obj.get("cmd")
        return cid, (cmd.strip() or None) if isinstance(cmd, str) else None

    def _telemetry_thread(self):
        """Telemetría periódica: realtime (500 ms) y session (1000 ms)"""
        t_realtime = 0.0
        t_session  = 0.0
        t_diag     = 0.0

        while not self._stop_event.is_set():
            now = time.time()

            if self._connected:
                # Real-time Hardware Telemetry (500 ms)
                if now - t_realtime >= (PERIOD_REALTIME_MS / 1000.0):
                    self._client.publish(self.topic_realtime, self.sim.get_realtime_json(), qos=0)
                    t_realtime = now

                # Session (1000 ms)
                if now - t_session >= (PERIOD_SESSION_MS / 1000.0):
                    self._client.publish(self.topic_session, self.sim.get_session_json(), qos=0)
                    t_session = now

                # Diagnóstico (5000 ms)
                if now - t_diag >= (PERIOD_DIAG_MS / 1000.0):
                    self._client.publish(self.topic_diag, self.sim.get_diag_json(), qos=0)
                    t_diag = now

            time.sleep(0.05)

    def _sim_tick_thread(self):
        while not self._stop_event.is_set():
            self.sim.tick(SIM_TICK_MS)
            time.sleep(SIM_TICK_MS / 1000.0)

    def _event_thread(self):
        while not self._stop_event.is_set():
            if self._connected:
                for ev in self.sim.pop_events():
                    self._client.publish(self.topic_event, json.dumps(ev), qos=1)
                    if ev["type"] == "state":
                        self._publish_state()
                self._publish_setup_if_changed()
            time.sleep(0.05)

    def run(self):
        # Conexión inicial
        while not self._stop_event.is_set():
            try:
                self._client.connect(self.broker, self.port, keepalive=60)
                self._client.loop_start()
                break
            except Exception as e:
                delay = self.RECONNECT_BACKOFF_S[min(self._backoff_idx, len(self.RECONNECT_BACKOFF_S) - 1)]
                log.error(f"[{self._id}] No se pudo conectar ({e}). Reintento en {delay}s...")
                self._backoff_idx += 1
                time.sleep(delay)

        threading.Thread(target=self._sim_tick_thread,  daemon=True, name="tick").start()
        threading.Thread(target=self._telemetry_thread, daemon=True, name="telem").start()
        threading.Thread(target=self._event_thread,     daemon=True, name="event").start()

        log.info(f"[{self._id}] Simulador EDA corriendo.")
        log.info(f"[{self._id}] Telemetría Real-time → {self.topic_realtime} (500ms)")
        log.info(f"[{self._id}] Telemetría Session   → {self.topic_session} (1000ms)")
        log.info(f"[{self._id}] Eventos FSM       → {self.topic_event}")
        log.info(f"[{self._id}] Canal Comandos     ← {self.topic_cmd}")

        try:
            while True:
                time.sleep(5)
        except KeyboardInterrupt:
            log.info(f"[{self._id}] Deteniendo simulador...")
        finally:
            self._stop_event.set()
            self._client.publish(
                self.topic_status,
                json.dumps({"state": "offline", "id": self._id, "type": "simulator"}),
                qos=1, retain=True
            )
            self._client.loop_stop()
            self._client.disconnect()

# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Simulador de Bomba de Infusión (pico2w_syringe_pump - EDA)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Ejemplos:
  python pump_simulator.py --broker localhost --id bj-001
  python pump_simulator.py --broker 192.168.1.100 --id bj-002 --diam 14.5 --cap 10.0

Comandos con mosquitto_pub:
  mosquitto_pub -h localhost -t bj/bj-001/cmd -m '{"cid":1,"cmd":"fsm_home,1500"}'
  mosquitto_pub -h localhost -t bj/bj-001/cmd -m '{"cid":2,"cmd":"fsm_dispense,30000,500"}'
  mosquitto_pub -h localhost -t bj/bj-001/sim_fault -m "fault_occ"
  mosquitto_pub -h localhost -t bj/bj-001/sim_fault -m "fault_clear"
        """
    )
    p.add_argument("--broker", default="localhost",       help="IP/host broker MQTT")
    p.add_argument("--port",   type=int, default=1883,    help="Puerto broker MQTT")
    p.add_argument("--id",     default="bj-001",          help="Device ID de la bomba")
    p.add_argument("--diam",   type=float, default=19.05, help="Diámetro interno émbolo (mm)")
    p.add_argument("--cap",    type=float, default=20.0,  help="Capacidad máxima (mL)")
    p.add_argument("--debug",  action="store_true",       help="Log DEBUG")
    return p

def main():
    args = build_parser().parse_args()
    if args.debug:
        logging.getLogger().setLevel(logging.DEBUG)

    sim = SyringePumpSimulator(args.id, args.diam, args.cap)
    client = PumpMQTTClient(sim, args.broker, args.port)
    client.run()

if __name__ == "__main__":
    main()
