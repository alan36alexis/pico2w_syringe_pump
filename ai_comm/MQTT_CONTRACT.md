# Contrato MQTT — Bomba de Infusión a Jeringa IoT (Arquitectura EDA)

Documento oficial de referencia para el firmware (Pico 2 W / RP2350), el simulador en Python y el dashboard (Node-RED).
Todo mensaje MQTT del sistema debe conformar los esquemas, tipos y políticas definidos en este documento.

**Última actualización:** 2026-12-25.

## Estado de implementación en el firmware

El contrato define el objetivo común. El simulador cubre más que el firmware; estas son las diferencias:

| Elemento del contrato | Firmware hoy |
|---|---|
| `telemetry/session` | Se publica, pero con volúmenes, caudal y tiempo en 0: nadie emite los eventos `EV_APP_SESSION_*` |
| `pressure_mmhg` | Valor provisorio: `psi = V_FRC × 1.5`, convertido a mmHg (sin calibración física) |
| Alarmas en `event` | `bub`, `drv` (falla de inicio UART del TMC2209, o `drv_err`/`uv_cp` en marcha), `bat`, `mains` y `eot` (el carro llega al final durante una dosis, un KVO o una oclusión). `occ` no se emite |
| Alarma `bub` | **Notifica pero no detiene el motor** (la FSM no procesa burbuja) |
| Eventos `{"type":"info"}` | Solo los de energía (`power_off_*`) |
| `vin_sens_v` / `vin_sens_raw` | Medido (promedio de 500 ms). Sin PCAL9555 (placa de desarrollo) queda el valor nominal |
| `motor.stallguard` | Sin `ENABLE_STALLGUARD_LOG` es un valor fijo (240 en movimiento, 0 detenido) |
| `sim_fault` | Solo lo atiende el simulador |
| `setup` y `pump_select_syringe` | **Sin implementar.** Hoy solo en el simulador; ver sección 2.2 |

> **Tópicos eliminados:** `bj/{id}/telemetry`, `bj/{id}/telemetry/sensors` y `bj/{id}/telemetry/motion`. Sus datos están en
> `telemetry/session` (clínicos y cinemática) y `telemetry/realtime` (hardware). No reintroducirlos.

---

## 1. Jerarquía de Tópicos

| Tópico | QoS | Retain | Período / Disparo | Dirección | Propósito |
|--------|:---:|:------:|:-----------------:|:---------:|-----------|
| `bj/{device_id}/telemetry/realtime` | 0 | No | 500 ms (2 Hz) | Pico / Sim → Dashboard | Monitoreo bajo nivel de sensores, ADC, PCAL9555 y TMC2209 |
| `bj/{device_id}/telemetry/session` | 0 | No | 1000 ms (1 Hz) | Pico / Sim → Dashboard | Datos clínicos y cinemática: volumen, caudal, presión, avance |
| `bj/{device_id}/telemetry/diag`    | 0 | No | 5000 ms (0.2 Hz) | Pico / Sim → Dashboard | Diagnóstico: memoria, Wi-Fi, descartes MQTT y fallas del TMC2209 |
| `bj/{device_id}/state`             | 1 | **Sí** | Por cambio y al conectar | Pico / Sim → Dashboard | Estado actual de la FSM |
| `bj/{device_id}/setup`             | 1 | **Sí** | Por cambio y al conectar | Pico / Sim → Dashboard | Jeringa seleccionada y recorrido del actuador (pendiente en el firmware) |
| `bj/{device_id}/event`             | 1 | No | Por evento | Pico / Sim → Dashboard | Transiciones de la FSM (Core 1) y alarmas IEC 60601-1-8 |
| `bj/{device_id}/status`            | 1 | **Sí** | Conexión / LWT | Pico / Broker → Dashboard | Presencia del dispositivo (`online` / `offline`) |
| `bj/{device_id}/cmd`               | 1 | No | Por disparo | Dashboard → Pico / Sim | Comandos de control clínico y configuración con `cid` |
| `bj/{device_id}/cmd/ack`           | 1 | No | Por disparo | Pico / Sim → Dashboard | Acuses de recibo vinculados por `cid` (`accepted` / `rejected`) |
| `bj/{device_id}/sim_fault`         | 0 | No | Por disparo | Dashboard / Test → Sim | Inyección de fallas físicas y sobreescrituras en simulación |

`{device_id}` tiene el formato canónico `bj-XXXXXXXX` (8 caracteres hexadecimales derivados del identificador de hardware único del chip RP2350 o prefijo de simulación como `bj-deadbeef`).

---

## 2. Esquemas JSON de Telemetría (Multi-rate EDA)

### A. Telemetría de Hardware en Tiempo Real: `bj/{device_id}/telemetry/realtime`
Publicado cada **500 ms** (2 Hz) con QoS 0. Expone el estado eléctrico y físico directo de los sensores, finales de carrera, canales del convertidor ADC, entradas del expansor I2C PCAL9555 y pines de potencia del driver TMC2209.

```json
{
  "lsw": {
    "start": 1,
    "end": 0
  },
  "encoder": {
    "count": 25861,
    "position_mm": 14.50
  },
  "adc": {
    "frc_sens_v": 0.735,
    "frc_sens_raw": 911,
    "bub_sens_v": 3.105,
    "bub_sens_raw": 3852,
    "vin_sens_v": 15.58,
    "vin_sens_raw": 1757
  },
  "pcal9555": {
    "sw_play_stop": 1,
    "sw_bolus": 1,
    "sw_detect_n": 1,
    "chrg_status": 0,
    "batt_install": 0
  },
  "motor": {
    "ena": 1,
    "dir": 1,
    "dir_str": "FORWARD",
    "stallguard": 240
  }
}
```

#### Descripción Detallada de Campos:

| Objeto / Campo | Tipo | Unidad / Rango | Descripción de Hardware |
|----------------|------|----------------|--------------------------|
| **`lsw.start`** | int (0/1) | 0 = libre, 1 = activo | Final de carrera inicio / retracción / Home (`LIMIT_SW_START_PIN`, GP10, Pull-up interno) |
| **`lsw.end`** | int (0/1) | 0 = libre, 1 = activo | Final de carrera avance máximo / EOT (`LIMIT_SW_END_PIN`, GP11, Pull-up interno) |
| **`encoder.count`** | int | pulsos | Pulsos acumulados en cuadratura (máquina de estados PIO GP6/GP7) |
| **`encoder.position_mm`** | float | mm | Desplazamiento lineal del émbolo respecto a origen (2 decimales) |
| **`adc.frc_sens_v`** | float | 0.0 – 3.3 V | Tensión en canal ADC0 (`FRC_SENS`, GP26). Sensor piezo/celda de carga |
| **`adc.frc_sens_raw`** | int | 0 – 4095 | Lectura cruda de 12 bits de ADC0 |
| **`adc.bub_sens_v`** | float | 0.0 – 3.3 V | Tensión en canal ADC1 (`BUB_SENS`, GP27). **Sensor Óptico de Burbuja**: ~3.1V continuo, <1.5V aire |
| **`adc.bub_sens_raw`** | int | 0 – 4095 | Lectura cruda de 12 bits de ADC1 |
| **`adc.vin_sens_v`** | float | 10.0 – 26.0 V | Tensión real de entrada del cargador / batería Li-Ion 4S calculada tras divisor 11:1 |
| **`adc.vin_sens_raw`** | int | 0 – 4095 | Lectura cruda de 12 bits en pin ADC2 (`VIN_SENS`, GP28). $V_{\text{pin}} = V_{\text{IN}} / 11$ |
| **`pcal9555.sw_play_stop`** | int (0/1) | 0 = pulsado, 1 = reposo | P0_0: Pulsador de Arranque / Pausa |
| **`pcal9555.sw_bolus`** | int (0/1) | 0 = pulsado, 1 = reposo | P0_1: Pulsador de Bolo / Purga manual |
| **`pcal9555.sw_detect_n`** | int (0/1) | 0 = pulsado, 1 = reposo | P0_2: **Pulsador de encendido / apagado** del equipo |
| **`pcal9555.chrg_status`** | int (0/1) | 0 = cargando, 1 = standby | P1_1: Indicador de estado del cargador de litio (Open-drain activo bajo) |
| **`pcal9555.batt_install`** | int (0/1) | 0 = instalada, 1 = desconectada | P1_2: Detección de presencia física del pack de batería |
| **`motor.ena`** | int (0/1) | 0 = libre, 1 = habilitado | Señal de habilitación hacia driver TMC2209 (`MOTOR_ENA_PIN`, GP8) |
| **`motor.dir`** | int (0/1) | 1 = avance, 0 = retroceso | Señal de dirección hacia TMC2209 (`MOTOR_DIR_PIN`, GP2) |
| **`motor.dir_str`** | string | `"FORWARD"`, `"REVERSE"`, `"IDLE"` | Dirección física en formato legible |
| **`motor.stallguard`** | int | 0 – 1023 | Registro de esfuerzo mecánico `SG_RESULT` del TMC2209 (< 60 indica bloqueo/stall) |

> **P0_2** es un **pulsador** de encendido/apagado (el hardware no tiene detección de jeringa).
> En reposo vale `1`.

#### Calibración y Modelado Matemático de `VIN_SENS`:
El circuito cuenta con un divisor resistivo de precisión:
* Resistencia en serie ($R_1$): $100\text{ k}\Omega \pm 1\%$
* Resistencia a tierra ($R_2$): $10\text{ k}\Omega \pm 1\%$
* **Relación de Atenuación:**
  $$\text{Ratio} = \frac{R_2}{R_1 + R_2} = \frac{10}{100 + 10} = \frac{1}{11} \implies V_{\text{ADC}} = \frac{V_{\text{IN}}}{11}$$
* **Fórmula de Conversión en Firmware / Simulador:**
  $$V_{\text{ADC}} = \frac{\text{adc\_raw}}{4095.0} \times 3.3\text{ V}$$
  $$V_{\text{IN}} = V_{\text{ADC}} \times 11.0 = \frac{\text{adc\_raw} \times 36.3\text{ V}}{4095.0}$$
* **Niveles del esquemático (modos LINE / BATT):** ver "Input voltage sensing" en [pinout.txt](pinout.txt). El esquemático redondea el factor a 0,09; el valor válido es 1/11.
* **Niveles Operativos para Pack Li-Ion 4S:**
  * **$V_{\text{IN}} \ge 16.8\text{ V}$:** Batería cargada al 100% (4.2V / celda) o cargador de pared conectado.
  * **$12.0\text{ V} \le V_{\text{IN}} < 16.8\text{ V}$:** Rango óptimo de descarga ($0\% \text{ a } 100\%$).
  * **$V_{\text{IN}} < 12.0\text{ V}$:** Batería descargada críticamente ($< 3.0\text{V}$ / celda) $\rightarrow$ Advertencia en dashboard y preparación de apagado seguro.

---

### B. Sesión de Infusión: `bj/{device_id}/telemetry/session`
Publicado cada **1000 ms** (1 Hz) con QoS 0. Reúne todo lo que necesita una pantalla clínica.

```json
{
  "session_id": 1,
  "fsm_state": 6,
  "infused_ml": 5.25,
  "target_ml": 10.00,
  "rate_ml_h": 50.0,
  "elapsed_s": 378,
  "pressure_mmhg": 12.2,
  "position_mm": 15.20,
  "speed_ums": 48.7,
  "progress_pct": 52.5,
  "travel_pct": 31.4,
  "power_mode": "battery",
  "charging": 0,
  "battery_pct": 70,
  "kvo_en": 0,
  "kvo_ml_h": 1.0
}
```

| Campo | Tipo | Unidad | Descripción |
|-------|------|--------|-------------|
| `session_id` | int | — | Identificador secuencial de la sesión de infusión |
| `fsm_state` | int | — | Estado actual de la FSM de Core 1 (0 a 21) |
| `infused_ml` | float | mL | Volumen real infundido al paciente |
| `target_ml` | float | mL | Volumen total a infundir programado (VTBI) |
| `rate_ml_h` | float | mL/h | Caudal configurado |
| `elapsed_s` | int | s | Tiempo transcurrido acumulado de infusión activa |
| `pressure_mmhg` | float | mmHg | Presión hidráulica en línea |
| `position_mm` | float | mm | Desplazamiento lineal del émbolo |
| `speed_ums` | float | µm/s | Velocidad lineal medida |
| `progress_pct` | float o `null` | % | Avance de la operación en curso. Dosis: de 0 al arrancar a 100 al terminar, sobre la suma de sus tramos; 100 durante el KVO. En homing, calibración y búsqueda del fin de recorrido, avance del carro hacia el switch, medido con el encoder. `null` si no se sabe cuánto falta: buscando la jeringa, en movimientos de banco, y hacia un switch si todavía no se tocó LSW_START desde el encendido (o tras `fsm_enc_reset` o un atasco). En los demás estados conserva el último valor |
| `travel_pct` | float o `null` | % | Ubicación del carro, sin relación con la operación: 0 en LSW_START, 100 en LSW_END (carrera calibrada, o 84 mm nominales). `null` si todavía no se tocó LSW_START desde el encendido, tras `fsm_enc_reset` o tras un atasco |
| `power_mode` | string | — | `line` (red), `battery` o `unknown` (sin medición válida, p. ej. placa sin PCAL9555) |
| `charging` | int (0/1) | — | 1 = cargando (solo con red) |
| `battery_pct` | int o `null` | % | Carga estimada por el firmware (`power_logic.c`). `null` con red: la tensión medida no es la de la batería |
| `kvo_en` | int (0/1) | — | 1 = al terminar la dosis sigue en KVO (`config_kvo`). No indica si está en curso: para eso, `fsm_state` 21 |
| `kvo_ml_h` | float | mL/h | Caudal configurado para el KVO |

### C. Diagnóstico: `bj/{device_id}/telemetry/diag`
Publicado cada **5000 ms** con QoS 0. Es para depuración: no indica si la telemetría está al día.

```json
{
  "uptime_s": 3725,
  "heap_min_free": 98304,
  "wifi_rssi": -58,
  "mqtt_tx_drops": 0,
  "mqtt_rx_drops": 0,
  "tmc_uart": 1,
  "tmc_faults": ["ot_warn"]
}
```

| Campo | Tipo | Unidad | Descripción |
|-------|------|--------|-------------|
| `uptime_s` | int | s | Tiempo desde el arranque; si retrocede, el equipo se reinició |
| `heap_min_free` | int | bytes | RAM que `malloc` nunca llegó a usar: mínimo histórico libre, no la libre en este instante |
| `wifi_rssi` | int o `null` | dBm | Señal medida; `null` si no se pudo leer |
| `mqtt_tx_drops` | int | — | Mensajes salientes descartados desde el arranque |
| `mqtt_rx_drops` | int | — | Comandos entrantes perdidos por cola llena |
| `tmc_uart` | int (0/1) | — | 1 = el TMC2209 respondió por UART al iniciar. Con 0, `tmc_faults` no es válido |
| `tmc_faults` | lista | — | Fallas vistas desde el `diag` anterior: `ot_warn`, `ot_shut`, `short_a`, `short_b`, `open_a`, `open_b`, `uv_cp`, `drv_err` |

`open_a` y `open_b` pueden aparecer en falso con el motor detenido o a baja velocidad.

`uv_cp` y `drv_err` además detienen el motor (`ST_FAULT`) y generan la alarma `drv` en `event`, con el valor de
GSTAT. Las demás fallas del TMC2209 solo se informan aquí. El dashboard muestra `DRV` a partir de `tmc_faults`, salvo que solo haya `open_a` u `open_b`.

---

## 2.1 Estado actual: `bj/{device_id}/state`

QoS 1 y **retain = true**. Se publica en cada transición y al (re)conectar, así quien se suscribe conoce el
estado sin esperar la próxima transición. Es la fuente del estado actual; `event` es el historial.

```json
{"fsm_state":6}
```

Al ser retenido sobrevive a la desconexión: solo es válido si `status` está `online` y llega telemetría.

---

## 2.2 Jeringa y actuador: `bj/{device_id}/setup`

> **Pendiente en el firmware.** El simulador ya lo implementa y sirve de referencia.

QoS 1 y **retain = true**. Se publica al (re)conectar y cuando cambia algún campo. Son datos que casi no varían,
por eso no van en `session`. El dashboard los necesita para dibujar a escala la jeringa y el carro.

```json
{"syringe_ml":20.0,"syringe_diam_mm":19.05,"travel_mm":84.0,"travel_calibrated":0,"contact_mm":13.83}
```

| Campo | Tipo | Unidad | Descripción | Origen en el firmware |
|-------|------|--------|-------------|-----------------------|
| `syringe_ml` | float | mL | Capacidad nominal | `Pump_SelectSyringe()` |
| `syringe_diam_mm` | float | mm | Diámetro interno con el que se calcula la dosis | `Pump_SelectSyringe()` |
| `travel_mm` | float | mm | Recorrido entre finales de carrera (84 mm nominal) | `DtoCalibration_t.travel_mm` (`EV_APP_CALIBRATION`) |
| `travel_calibrated` | int (0/1) | — | 1 = medido con `fsm_calibrate`; 0 = nominal | `DtoCalibration_t.success` |
| `contact_mm` | float o `null` | mm | `position_mm` al acoplar el émbolo (estado 4 → 5) | Primer `position_mm` de `EV_HW_CORE1_STATUS` recibido en estado 5: el motor ya está detenido |

`contact_mm` vale `null` sin acople: al arrancar, al iniciar homing, búsqueda o calibración, y tras `fsm_reset`,
`fsm_enc_reset` o un cambio de jeringa.

**Cálculos del dashboard** (`área = π × diam² / 4`):
* Volumen al acoplar: `(travel_mm − contact_mm) × área / 1000` mL.
* Volumen restante: `(travel_mm − position_mm) × área / 1000` mL, con `contact_mm` distinto de `null`.
* Máximo que se puede infundir: `travel_mm × área / 1000` mL. En jeringas de 50 y 60 mL es menor que la capacidad.

Los tres suponen que la jeringa queda vacía justo en `LSW_END`. **A verificar en el equipo:** si depende de la
jeringa, cada perfil necesita su propia posición de vacío y hay que agregarla a este mensaje.

### Qué falta en el firmware

1. `mqtt_topics.h`: accessor del tópico. Publicar con `mqtt_client_publish_critical()` y retain, también al reconectar.
2. `cmd_dispatcher.c`: `pump_select_syringe` (sección 5.C). Se atiende en Core 0; no requiere cambios en la FSM.
3. Una sola tabla de jeringas: hoy el arranque usa Ø 19,13 mm para 20 mL y la TFT un área de 282,63 mm² (Ø 18,97 mm).
   La diferencia de área, y por lo tanto de dosis, es 1,7 %. La TFT debe seleccionar por la misma vía.
4. Guardar la selección en flash (`SystemConfig_t`, según `MEMORY_CONTRACT.md`).
5. Emitir `EV_APP_SESSION_*`: sin ellos `infused_ml`, `target_ml`, `rate_ml_h` y `elapsed_s` llegan en 0.
6. Emitir la alarma `occ` y calibrar `pressure_mmhg`.

`position_mm`, `speed_ums`, `encoder.count`, `lsw`, `motor`, `frc_sens_v` y `bub_sens_v` ya se publican: el dibujo
los usa sin cambios.

---

## 3. Eventos y Alarmas: `bj/{device_id}/event`

Publicado con **QoS 1** ante cambios discretos de estado de la FSM o disparo de alarmas clínicas. No utiliza flag retain.

### A. Transición de Estado FSM:
```json
{"type": "state", "from": 3, "to": 6}
```
* `from`: ID del estado anterior (`Core1State_t`).
* `to`: ID del estado nuevo (`Core1State_t`).

### B. Disparo de Alarmas Clínicas (Norma IEC 60601-1-8):
```json
{"type": "alarm", "code": "occ", "level": 2}
```
* `code`: Código normalizado de la alarma:
  - `occ`: Oclusión hidráulica en línea de infusión.
  - `bub`: Detección de burbuja de aire en línea por sensor óptico.
  - `eot`: Fin de recorrido mecánico alcanzado / jeringa vacía.
  - `drv`: Falla del driver de potencia TMC2209 (térmica o sobrecorriente).
  - `bat`: Batería. `level` 2 = aviso al 10 % (~12,6 V); `level` 3 = mínimo alcanzado (< 12 V), el equipo detiene la infusión y se apaga.
  - `mains`: Pérdida de alimentación externa de cargador.
* La oclusión se refleja hoy en el firmware mediante los eventos de estado (13 → 14 → 15).
* `level`: Severidad clínica:
  - `1`: Baja prioridad / advertencia informativa.
  - `2`: Media prioridad (pausa y requiere atención del operador).
  - `3`: Alta prioridad (parada obligatoria instantánea del motor por seguridad).

### C. Eventos Informativos:
```json
{"type": "info", "msg": "dispense_finished"}
```
* `power_off_user`: apagado por pulsación prolongada del pulsador ON/OFF.
* `power_off_battery`: apagado forzado por batería mínima.
* `power_off_blocked`: se pidió apagar con una infusión en curso y se rechazó.

---

## 4. Estados FSM de Core 1 (`Core1State_t`)

El sistema cuenta con 22 estados físicos y de control en el procesador de control de movimiento (Core 1):

| ID | Enumeración C (`Core1State_t`) | Etiqueta UI | Descripción de Comportamiento |
|:--:|--------------------------------|-------------|-------------------------------|
| `0` | `ST_UNHOMED` | ESPERANDO (UNHOMED) | Dispositivo encendido sin referencia física de posición |
| `1` | `ST_HOMING` | HOMING | Carro retrocediendo hacia sensor de inicio (`LSW_START`) |
| `2` | `ST_RELEASING_LSW_START` | REL_LSW_INI | Despegue suave del microswitch inicial para buscar borde |
| `3` | `ST_READY_AT_HOME` | LISTO EN HOME | Referenciado en origen mecánico, listo para operar |
| `4` | `ST_SEARCHING_SYRINGE` | BUSCANDO JERINGA | Avance lento buscando contacto con el émbolo |
| `5` | `ST_SYRINGE_ENGAGED` | JERINGA ACOPLADA | Contacto detectado y confirmado por celda de carga |
| `6` | `ST_DISPENSING` | DISPENSANDO | Infusión continua o administración de bolo en curso |
| `7` | `ST_DISPENSE_COMPLETED` | FIN DE DISPENSADO | Objetivo de volumen alcanzado exitosamente |
| `8` | `ST_SET_NEW_DISPENSE` | NUEVO DISPENSADO | Espera de nuevos parámetros de dosis |
| `9` | `ST_SEARCHING_EOT` | BUSCANDO EOT | Movimiento hacia límite de final de carrera (`LSW_END`) |
| `10` | `ST_RELEASING_LSW_END` | REL_LSW_FIN | Despegue del microswitch final |
| `11` | `ST_END_OF_TRAVEL` | FIN DE RECORRIDO | Límite físico máximo alcanzado (jeringa totalmente vacía) |
| `12` | `ST_FAULT` | FALLA MOTOR | Error crítico de hardware, burbuja de aire o bloqueo |
| `13` | `ST_OCCLUSION_STOPPING` | OCLUSIÓN FRENANDO | Frenado inmediato ante sobrepresión detectada |
| `14` | `ST_OCCLUSION_RELEASE` | LIBERANDO OCLUSIÓN | Retroceso anti-bolus para aliviar presión acumulada |
| `15` | `ST_OCCLUSION_PAUSED` | PAUSA POR OCLUSIÓN | Pausa segura con presión aliviada en espera de reanudación |
| `16` | `ST_MANUAL_OVERRIDE` | MANUAL OVERRIDE | Control por joystick o pasos manuales de servicio |
| `17` | `ST_CALIB_SEEK_START` | CALIB INI (BUSCA 0) | Calibración de recorrido hacia inicio |
| `18` | `ST_CALIB_SEEK_END` | CALIB FIN (BUSCA MAX) | Calibración hacia fin y conteo de pasos totales |
| `19` | `ST_BRAKING_LSW_START` | FRENANDO LSW INI | Frenado por impacto involuntario de switch inicial |
| `20` | `ST_BRAKING_LSW_END` | FRENANDO LSW FIN | Frenado por impacto involuntario de switch final |
| `21` | `ST_KVO` | KVO (VÍA ABIERTA) | Infusión a caudal mínimo para mantener la vía abierta |

---

## 5. Control y Comandos: `bj/{device_id}/cmd` y `ack`

Enviado por el dashboard con **QoS 1**. Cada comando incluye un Correlation ID (`cid`) para vincular la respuesta unívoca en `ack`.

### A. Solicitud de Comando con Envoltorio JSON:
```json
{"cid":17,"cmd":"fsm_dispense,30000.0,500.0"}
```
* `cid`: entero de 0 a 2147483647. Opcional; sin él la respuesta llega con `"cid":null`.
* Se aceptan espacios, cualquier orden de claves y claves adicionales con valores simples. No se aceptan objetos anidados ni escapes `\u`.
* El comando admite hasta 127 caracteres.
* **Texto plano:** solo `stop` y `stop_imm`, para que una parada nunca se pierda por el formato. Cualquier otro texto se rechaza con `bad_format`.
* Parser: `src/mqtt_envelope.c`, con test en `tools/mqtt_test`. El simulador aplica las mismas reglas.

### B. Acuse de Recibo (ACK): `bj/{device_id}/cmd/ack`
```json
{"cid":17,"result":"accepted"}
```
o en caso de rechazo:
```json
{"cid":17,"result":"rejected","reason":"invalid_state"}
```
* `reason` acompaña siempre a un rechazo: `invalid_state`, `bad_format`, `unknown_cmd`, `queue_full`, `exceeds_travel` (la dosis no entra en el recorrido que queda) o `err`.
* Todo mensaje recibido en `cmd` tiene respuesta. Si no se pudo leer el `cid`, llega `"cid":null`.
* `accepted` significa que el comando se encoló hacia Core 1; el efecto se confirma con `state`.

### C. Catálogo de Comandos Admitidos:

| Comando | Parámetros | Descripción |
|---------|------------|-------------|
| `stop` | Ninguno | Parada inmediata (hoy idéntico a `stop_imm`) |
| `stop_imm` | Ninguno | Parada de emergencia inmediata (invariante de seguridad) |
| `fsm_home` | `<vel_um_s>` | Iniciar rutina de homing hacia origen |
| `fsm_search` | `<vel_um_s>` | Buscar acople con émbolo de jeringa |
| `fsm_dispense` | `<um>,<um/s>[,<um>,<um/s>…]` | Iniciar una dosis de 1 a 5 tramos consecutivos |
| `fsm_kvo` | `[<um/s>]` | Iniciar KVO. Sin velocidad usa el caudal de `config_kvo` |
| `fsm_cont` | Ninguno | Tras una dosis completa, esperar una nueva (`ST_SET_NEW_DISPENSE`) |
| `fsm_occ_rel` | Ninguno | Liberar oclusión (solo desde `ST_OCCLUSION_STOPPING`) |
| `fsm_resume` | Ninguno | Tras una oclusión, terminar el tramo interrumpido y los siguientes, o volver al KVO |
| `fsm_reset` | Ninguno | Detener, limpiar fallas y volver a `ST_UNHOMED` (requiere homing; el simulador vuelve a `ST_READY_AT_HOME`) |
| `fsm_calibrate` | `[<vel_move>,<vel_seek>]` | Iniciar calibración automática de longitud total |
| `fsm_search_eot`| Ninguno | Búsqueda controlada de fin de carrera |
| `pump_select_syringe` | `<diam_mm>,<capacidad_ml>` | Seleccionar jeringa. Ej.: `pump_select_syringe,14.43,10`. **Pendiente en el firmware** |
| `config_thresholds` | `<v_syr>,<v_occ>,<v_rel>` | Configurar umbrales ADC de fuerza (V) |
| `set_occ_thresh` | `<volts>` | Configurar umbral de oclusión (V) |
| `config_antibolus`| `<auto\|manual>` | Habilitar o deshabilitar retroceso anti-bolus |
| `config_kvo` | `<0\|1>[,<mL/h>]` | Seguir en KVO al terminar la dosis (de fábrica no) y su caudal, 0,1 a 5,0 mL/h |
| `config_wifi` | `<ssid>,<password>` | Configurar credenciales WiFi en caliente |
| `config_mqtt` | `<ip>,<port>` | Configurar broker MQTT |
| `config_save` | Ninguno | Persistir parámetros en memoria Flash |

**Dosis y KVO** (`fsm_dispense`, `fsm_kvo`):
* La dosis se valida entera antes de mover: cada tramo de al menos 10 µm y 50 ms, y la suma dentro del recorrido que queda.
* `fsm_dispense` se acepta en `ST_SYRINGE_ENGAGED`, `ST_SET_NEW_DISPENSE` y `ST_KVO`. `fsm_kvo`, en esos y en `ST_DISPENSE_COMPLETED`.
  En `ST_DISPENSING` los dos responden `invalid_state`.
* Al terminar el último tramo pasa a `ST_KVO` si `config_kvo` está activo; si no, a `ST_DISPENSE_COMPLETED`.
* `stop`, `fsm_reset`, una falla o un final de carrera borran los tramos pendientes y cortan el KVO. Nunca se entra en KVO después de ellos.
* `config_kvo` vale desde la dosis en curso, pero no cambia un KVO ya iniciado. Se guarda en flash con `config_save`.

`pump_select_syringe` acepta diámetros de 4 a 35 mm y capacidades de 1 a 60 mL; fuera de rango o con otro formato
responde `bad_format`. Solo se admite en `ST_UNHOMED` y `ST_READY_AT_HOME`; en otro estado responde `invalid_state`.
Reinicia el volumen infundido y pone `contact_mm` en `null`. El cambio se confirma con `setup`.

`fsm_home` y `fsm_search` sin velocidad devuelven `rejected`; con velocidad `0` usan el valor por defecto.
El firmware usa el mismo parser para CLI y MQTT, por lo que también acepta por MQTT el resto de los comandos del README.

---

## 6. Presencia y Keepalive (`bj/{device_id}/status`)

Configurado con **Retain = true** y **QoS 1**.

* **Online** (emitido al conectar exitosamente):
```json
{"state": "online", "id": "bj-XXXXXXXX", "type": "hardware", "fw": "v1.0.0"}
```

* **Offline** (emitido automáticamente por el broker mediante Last Will and Testament al vencer el keepalive de 60 s):
```json
{"state": "offline", "id": "bj-XXXXXXXX", "type": "hardware"}
```

* `type`: `hardware` (equipo físico) o `simulator`. El dashboard solo permite inyectar fallas a un `simulator`.

---

## 7. Inyección de Fallas y Simulación de Hardware: `bj/{device_id}/sim_fault`

Publicado con **QoS 0** durante pruebas unitarias, de integración o validación clínica desde consola o dashboard hacia el simulador / banco de pruebas HIL (Hardware-in-the-Loop).

### Comandos de Inyección Soportados:

| Comando | Formato | Efecto en la Telemetría y Máquina de Estados |
|---------|---------|----------------------------------------------|
| `fault_occ` | `fault_occ` | Provoca un pico súbito de presión (> 2.5V, > 300 mmHg) disparando la secuencia de oclusión (`ST_OCCLUSION_STOPPING` $\rightarrow$ `ST_OCCLUSION_RELEASE` $\rightarrow$ `ST_OCCLUSION_PAUSED`). |
| `fault_bubble` | `fault_bubble` | Hace caer el voltaje del sensor óptico `BUB_SENS` a < 0.5V, emitiendo alarma `{"type":"alarm","code":"bub","level":2}` y pasando a `ST_FAULT`. |
| `fault_clear` | `fault_clear` | Restablece las presiones normales, limpia las alarmas activas y cancela todos los overrides de sensores. |
| `sim_vin,<volts>` | `sim_vin,11.5` | Sobreescribe la lectura de batería/cargador en voltios reales. Permite verificar advertencias de batería baja (<12V) o carga completa (16.8V). |
| `sim_pcal,<pin>,<val>` | `sim_pcal,sw_detect_n,1` | Sobreescribe una entrada del expansor PCAL9555 (`sw_play_stop`, `sw_bolus`, `sw_detect_n`, `chrg_status`, `batt_install`). Permite probar el pulsador de encendido/apagado. |
| `sim_tmc,<falla>[,<falla>]` | `sim_tmc,ot_warn` | Informa fallas del TMC2209 en `telemetry/diag`. No cambia el estado de la FSM. |
| `sim_rssi,<dbm>` | `sim_rssi,-80` | Sobreescribe la señal Wi-Fi (`0` = sin dato). |
| `sim_load,<ml>` | `sim_load,12` | Repone la jeringa con ese volumen (para probar una jeringa cargada a medias). Solo sin acoplar. |
| `sim_lsw,<pin>,<val>` | `sim_lsw,start,1` | Sobreescribe los finales de carrera físicos (`start` o `end`) con 0 (libre) o 1 (activado). |

---

## 8. Políticas de Latencia, Dimensionamiento de Búferes y Prevención de Bufferbloat

Para garantizar una experiencia de monitoreo verdaderamente en tiempo real en el dashboard sin retardos percibidos al manipular señales analógicas (por ejemplo, potenciómetros en GP26/GP27) o entradas digitales, el sistema implementa las siguientes directivas obligatorias:

### A. Dimensión de Búferes de Transporte (lwIP)
* **`MQTT_OUTPUT_RINGBUF_SIZE`:** Configurado en **2048 bytes** en `lwipopts.h`, con `MQTT_REQ_MAX_IN_FLIGHT` = 8 (el valor por defecto de lwIP es 256 B). Esto evita el descarte silencioso (`ERR_MEM`) del paquete JSON consolidado de `realtime` (~310 B + encabezados).
* **`MQTT_MAX_PAYLOAD`:** Fijado en **384 bytes** en la cola de salida del microcontrolador.

### B. Prevención de Bufferbloat (Anti-Stale Queuing)
* En telemetría periódica QoS 0 (`realtime`, `session`), **el dato nuevo siempre prevalece sobre el dato viejo**.
* **Dos colas de salida:** lo crítico (`state`, `event`, `cmd/ack`; 16 mensajes) y la telemetría (4 mensajes). Lo crítico sale primero y se reintenta hasta que lwIP lo acepta; la telemetría nunca lo desplaza.
* Sin conexión la telemetría se descarta. Lo crítico se conserva hasta reconectar; si se llena, se pierde lo más viejo.
* Si la cola de telemetría se encuentra llena (por ejemplo, ante congestión de radio Wi-Fi o contención de red), la rutina de encolado descarta automáticamente el paquete más antiguo almacenado e inserta la muestra actual fresca (*drop-oldest*).
* Esto garantiza que la latencia punta a punta (medición física $\rightarrow$ broker MQTT $\rightarrow$ widget en Node-RED) nunca supere el período de refresco configurado (500 ms), eliminando el fenómeno de acumulación o "desembalse diferido" de muestras viejas.

### C. Desacoplamiento Temporal en Core 1 (Control de Movimiento y ADC)
* La telemetría de Core 1 (`EV_HW_CORE1_STATUS`) se rige por marcas de tiempo absolutas (`absolute_time_t` con `make_timeout_time_ms(500)`), garantizando una frecuencia de muestreo de 2 Hz exacta e independiente del número de iteraciones o demoras dinámicas del ciclo de control.
* En ausencia de hardware de driver PAP / TMC2209 físico (pruebas sobre Pico 2 W pelada), el canal de polling UART se desactiva de forma automática en el arranque tras detectar fallo de comunicación (`check_uart == 0`), previniendo timeouts bloqueantes que degraden la cadencia de la FSM.

### D. Valores por Defecto en Banco de Pruebas (Hardware Mocks)
* **`vin_sens`:** En placas sin el circuito divisor resistivo conectado en ADC2 (GP28), se reporta un valor nominal seguro de batería de 4 celdas Li-Ion ($15.58\text{ V}$, cuenta raw 1757) para permitir la evaluación clínica en dashboard.
* **`pcal9555`:** Administrado mediante la tarea modular `mock_pcal9555` en Core 0 cuando no se detecta el chip I2C0 en dirección `0x20`, manteniendo las señales nominales de reposo y permitiendo inyecciones vía `sim_fault`.
