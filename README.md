# Pico W Syringe Pump

Este proyecto implementa el control de una bomba de jeringa de alta precisión utilizando la placa **Raspberry Pi Pico W/2W (RP2040/RP2350)**. 

Se destaca por el uso concurrente de un driver para motores paso a paso **TMC2209**, sensores analógicos de fuerza/oclusión y de burbuja, un expansor I2C **PCAL9555**, pantalla táctil, conectividad Wi-Fi, y la utilización extensiva del hardware de la placa (DMA, Hardware Spinlocks, PIO).

## Arquitectura Dual-Core Híbrida

Para garantizar estabilidad, respuesta en tiempo real (hard real-time) y funciones conectadas en un mismo microcontrolador, el proyecto divide lógicamente las responsabilidades de procesamiento entre ambos núcleos disponibles bajo una arquitectura híbrida:

### **Core 1: Baremetal (Tiempo Real)**
El núcleo 1 se ejecuta **sin sistema operativo (Baremetal)** impulsado completamente por interrupciones de hardware, temporizadores dedicados, DMA (Direct Memory Access) y algoritmos bloqueantes controlados.
- **Responsabilidades:**
  - **Máquina de estados de movimiento table-driven** (`src/fsm_table.c`): dos tablas de transiciones (`GLOBAL[]` de alta prioridad + `TRANSITIONS[]` por estado) con guards, actions y una política por defecto sin `default: break` silencioso. La cobertura de la matriz completa estado × evento se audita en la PC (trazabilidad IEC 62304).
  - **Tres capas de detección de falla**: finales de carrera físicos (Layer 1), el encoder no acompaña al motor — carro trabado o encoder sin señal (Layer 2), y deadline derivado de distancia/velocidad (Layer 3). *StallGuard del TMC2209 no se usa como mecanismo de seguridad* (poco confiable a baja velocidad); queda como telemetría diagnóstica opcional.
  - Muestreo por ADC del sensor de fuerza (GP26, detección de contacto y oclusión) y del sensor óptico de burbuja (GP27). La burbuja hoy solo genera alarma: **no detiene el motor**. Qué sensor dispara cada evento de la FSM, y con qué umbral, se define en `tools/fsm_gen/fsm.json`.
  - Generación de pulsos para el motor usando la abstracción en C hacia el componente PIO y perfiles trapezoidales de 2 segmentos en DMA para aceleración/desaceleración suave del TMC2209.
  - Lectura de encoder de cuadratura por PIO (semi-lazo cerrado de posición durante el dispensado, `src/closed_loop.c`).
  - Configuración UART bidireccional asíncrona dedicada (57600 baudios) para programar microstepping y corriente del motor dinámicamente en el TMC2209.
  - Polling de alta frecuencia de los finales de carrera (`START_PIN` / `END_PIN`), con rampa de frenado al impacto y **dead-time de 200 ms** entre el freno y el movimiento de release en dirección opuesta.

### **Core 0: FreeRTOS (Procesamiento Concurrente Asíncrono)**
El núcleo 0 ejecuta un kernel de **FreeRTOS** y centraliza todas las entradas, salidas globales del usuario (puerto serie / WiFi CYW43), temporizadores relajados y telemetría general.
- **Responsabilidades:**
  - Inicialización del subsistema Wi-Fi, cliente MQTT sobre lwIP y reconexión automática.
  - **Event broker central** (`task_event_broker`) que distribuye los eventos del sistema a consumidores independientes (serial, MQTT, HMI) — ver sección siguiente.
  - Pipeline unificado de comandos (CLI / MQTT / HMI) con validación de estado FSM antes de despachar a Core 1.
  - CLI por consola serie, persistencia de configuración en Flash, monitor de salud del sistema (stack high-water-marks) y tareas de UI TFT (gated por `ENABLE_TFT`).

### **Listado de Tareas de FreeRTOS (Core 0)**

El kernel de FreeRTOS en el Core 0 administra las tareas de red, telemetría, consola, interfaces físicas y la arquitectura de eventos pub-sub (EDA). En la arquitectura RP2040/RP2350 (ARM Cortex-M 32 bits), el stack de FreeRTOS se especifica en palabras de 32 bits (`StackType_t = uint32_t`, donde **1 word = 4 bytes**) y `configMINIMAL_STACK_SIZE` está fijado en **128 words** (512 bytes). Las prioridades válidas van de `0` (`tskIDLE_PRIORITY`) a `5` (`configMAX_PRIORITIES = 6`).

| Nombre Tarea | Función C | Prioridad | Stack (Words / Bytes) | Ubicación (Definición / Creación) | Estado / Condición | Rol / Responsabilidad |
|---|---|---|---|---|---|---|
| `EvBroker` | `task_event_broker` | 4 (`BROKER_PRIORITY`) | 512 w (2048 B)<br>*(MINIMAL × 4)* | [`src/event_broker.c`](src/event_broker.c) | Activa (prioridad máx.) | Broker central EDA: drena eventos de Core 1 y Core 0, actualiza espejos de estado (FSM en `cmd_gate` y presión), estampa timestamps, persiste calibración en Flash en reposo y replica hacia consumidores. |
| `UI_Input` | `task_ui_input` | 3 (`tskIDLE_PRIORITY + 3`) | 512 w (2048 B) | [`src/core0_main.c`](src/core0_main.c) | Condicional (`ENABLE_TFT`) | Muestreo periódico (10 ms) de periféricos de entrada (touch/botones) antes del frame gráfico de LVGL. |
| `Init` | `task_init` | 2 | 1024 w (4096 B) | [`src/core0_main.c`](src/core0_main.c) | Transitoria (autoeliminación) | Carga config de Flash, sincroniza umbrales ADC/anti-bolus/calibración con Core 1, inicializa I2C/PCAL9555 y Wi-Fi CYW43, lanza `MQTT_Task` y `WiFi_Keepalive`, y se destruye (`vTaskDelete`). |
| `MQTT_Rx` | `mqtt_rx_task` | 2 | 1024 w (4096 B)<br>*(MINIMAL × 8)* | Def: [`src/mqtt_client.c`](src/mqtt_client.c)<br>Crea: [`src/core0_main.c`](src/core0_main.c) | Activa | Procesa cola de mensajes MQTT entrantes, desempaqueta envelope JSON (`{"cid":N,"cmd":"..."}`), ejecuta el comando mediante el despachador unificado y emite ACK QoS 1. |
| `MQTT_Task` | `mqtt_client_task` | 2 | 512 w (2048 B)<br>*(MINIMAL × 4)* | Def: [`src/mqtt_client.c`](src/mqtt_client.c)<br>Crea: [`src/core0_main.c`](src/core0_main.c) | Activa (lanzada por `Init`) | Inicializa el cliente lwIP MQTT, configura tópicos del dispositivo, gestiona la conexión con el broker y publica presencia online/LWT. |
| `MqttCons` | `task_mqtt_consumer` | 2 (`MQTT_CONS_PRIORITY`) | 768 w (3072 B)<br>*(MINIMAL × 6)* | [`src/mqtt_consumer.c`](src/mqtt_consumer.c) | Activa | Consumidor EDA: mantiene el snapshot del sistema y publica telemetría periódica multi-rate (`realtime` 500 ms, `session` 1 s, `diag` 5 s), el estado retenido y los eventos de FSM o alarma. |
| `HmiCons` | `task_hmi_consumer` | 2 (`HMI_CONS_PRIORITY`) | 512 w (2048 B)<br>*(MINIMAL × 4)* | [`src/hmi_consumer.c`](src/hmi_consumer.c) | Activa | Consumidor EDA: actualiza el snapshot del estado clínico de UI (`ui_state`) y despacha eventos a widgets LVGL. |
| `TFT` | `task_tft` | 2 (`tskIDLE_PRIORITY + 2`) | 2048 w (8192 B) | [`src/core0_main.c`](src/core0_main.c) | Condicional (`ENABLE_TFT`) | Ciclo principal de visualización TFT y motor LVGL: inicializa display ST7796, ejecuta `modulo_tft_run_once()` cada 5 ms y actualiza widgets interactivos. |
| `CLI` | `task_cli` | 1 | 768 w (3072 B)<br>*(MINIMAL × 6)* | [`src/core0_main.c`](src/core0_main.c) | Activa | Línea de comandos por consola serie (UART/USB CDC): lectura no bloqueante de caracteres, soporte de retroceso/eco y envío a `cmd_dispatch_string()`. |
| `Blinky` | `task_blinky` | 1 | 512 w (2048 B)<br>*(MINIMAL × 4)* | [`src/core0_main.c`](src/core0_main.c) | Activa | Indicador visual LED onboard (CYW43): pulso rápido con Wi-Fi conectado, pulso lento en espera o latido mínimo de bajo consumo si Wi-Fi está apagado. |
| `WiFi_Keepalive` | `wifi_keepalive_task` | 1 | 2048 w (8192 B) | [`src/core0_main.c`](src/core0_main.c) | Activa (lanzada por `Init`) | Supervisa periódicamente (cada 5 s; reintento cada 60 s si no hay red) el enlace TCP/IP Wi-Fi y ejecuta reconexiones automáticas si el link cae. |
| `IO_Expander` | `task_io_expander` | 1 | 384 w (1536 B)<br>*(MINIMAL × 3)* | Def: [`src/io_expander.c`](src/io_expander.c)<br>Crea: [`src/io_expander.c`](src/io_expander.c) | Activa (si PCAL9555 responde) | Sondeo I2C a 20 Hz con debounce de 100 ms de pulsadores de hardware (Play/Stop, Bolo, encendido/apagado), verificación acústica inicial del buzzer (2 beeps) y emisión de `EV_ACT_IO_EXP_INPUT`. |
| `MockPCAL` | `task_mock_pcal9555` | 1 | 256 w (1024 B) | [`src/mock_pcal9555.c`](src/mock_pcal9555.c) | Solo si el PCAL9555 no responde | Emite entradas simuladas del expansor para operar sin el hardware. |
| `CmdExample` | `task_example_internal_cmd` | 1 | 256 w (1024 B)<br>*(MINIMAL × 2)* | [`src/core0_main.c`](src/core0_main.c) | Activa | Tarea de prueba interna: inicializa parámetros clínicos de jeringa (`Pump_Init`, `Pump_SelectSyringe`) y permanece en reposo periódico. |
| `SysDiag` | `task_system_diag` | 1 | 512 w (2048 B)<br>*(MINIMAL × 4)* | [`src/system_diag.c`](src/system_diag.c) | Activa (lanzada por `Init`) | Emite cada 5 s memoria, señal Wi-Fi y descartes MQTT (`EV_SYS_HEAP_UPD`). |
| `SysMon` | `task_system_monitor` | 1 | 384 w (1536 B)<br>*(MINIMAL × 3)* | [`src/core0_main.c`](src/core0_main.c) | Condicional (`ENABLE_SYS_HEALTH_MONITOR`) | Diagnóstico de salud: lee la temperatura interna del micro vía ADC e imprime el *High Water Mark* (stack libre mínimo histórico) de cada tarea FreeRTOS activa. |

#### Tareas del Kernel de FreeRTOS

| Nombre Tarea | Prioridad | Stack (Words / Bytes) | Archivo | Rol / Responsabilidad |
|---|---|---|---|---|
| `IDLE` | 0 (`tskIDLE_PRIORITY`) | 128 w (512 B) | `freertos/tasks.c` | Tarea ociosa del sistema; se ejecuta cuando no hay tareas de aplicación en estado Ready y gestiona la limpieza de memoria de tareas eliminadas. |
| `Tmr Svc` (`prvTimerTask`) | 3 (`configTIMER_TASK_PRIORITY`) | 128 w (512 B) | `freertos/timers.c` | Tarea demonio de gestión de timers por software (`configUSE_TIMERS = 1`). |

---

## Arquitectura de Eventos Pub-Sub (EDA)

Toda notificación del sistema (sensores, transiciones FSM, red, alarmas, salud) viaja como un evento tipado `SystemEvent_t` (máx. 64 bytes, sin strings — garantizado por `_Static_assert`) hacia un **broker central** que lo replica a consumidores desacoplados:

```
Core 1 ── CORE1_EMIT ──► g_crosscore_event_q (queue_t SDK, no bloqueante) ──┐
                                                                            ├─► task_event_broker
Core 0 ── CORE0_EMIT ──► g_core0_event_q (FreeRTOS) ────────────────────────┘        │
                                                                                     ├─► serial_consumer → printf
                                                                                     ├─► mqtt_consumer   → publish multi-rate
                                                                                     └─► hmi_consumer    → TFT/LVGL
```

**¿Por qué?** `printf()` (y cualquier primitiva que comparta spinlocks con el driver CYW43) puede bloquear al Core 1 un tiempo impredecible y arruinar los plazos de microsegundos del control de motor. Por eso el Core 1 **jamás imprime**: emite eventos con `CORE1_EMIT` sobre una cola de hardware no-bloqueante (`pico/util/queue.h`) y sigue moviendo el motor; si la cola está llena el evento se descarta en silencio. El broker (prioridad máxima en FreeRTOS) sella el timestamp y hace fanout uniforme sin interpretar el contenido; cada consumidor decide qué eventos le interesan (p. ej. filtro de alarmas `EV_IS_ALARM`).

Los IDs de evento están organizados por dominio en `headers/system_events.h` (driver TMC `0x01xx`, sensores `0x02xx`, motor `0x03xx`, red `0x04xx`, aplicación/FSM `0x05xx`, alarmas `0x06xx`, energía `0x07xx`, sistema `0x08xx`), con DTOs tipados por dominio (`DtoMotion_t`, `DtoAlarm_t`, `DtoSession_t`, ...).

---

## Pipeline de Comandos

Todos los comandos, vengan de donde vengan, atraviesan la misma cadena:

```
CLI / MQTT / HMI → cmd_dispatch_string() → cmd_gate_execute() → crosscore_cmd_queue → FSM Core 1
                   (parser único)          (valida estado FSM)   (queue_t no bloqueante)
```

- `cmd_dispatcher.c` es el **único parser** de comandos string; retorna `accepted/reason` para que cada interfaz arme su ACK (MQTT usa el correlation ID).
- `cmd_gate.c` mantiene un espejo del estado FSM de Core 1 (actualizado solo por el broker vía `EV_APP_FSM_STATE`) y rechaza acciones inválidas para el estado actual **antes** de encolarlas.
- **STOP / STOP_IMM nunca se validan contra el estado FSM** — se aceptan siempre (invariante de seguridad).

---

## Tests de la FSM en la PC

Los estados, eventos, transiciones y detectores de sensores se definen en `tools/fsm_gen/fsm.json`; `fsm_gen.py` los valida y genera los headers del firmware. Para editarlos sobre el diagrama: `python3 tools/fsm_gen/fsm_editor.py` (ver [`tools/fsm_gen/README.md`](tools/fsm_gen/README.md)). El diagrama actual, para leer o compartir, es [`docs/fsm_core1.html`](docs/fsm_core1.html): se descarga y se abre en el navegador.

`tools/fsm_test/` tiene cinco tests que corren sin Pico SDK ni toolchain ARM. La **auditoría** falla si cambia la cobertura de alguna combinación de estado y evento. El de **comportamiento** ejecuta las tablas reales y compara destino y órdenes al motor con `fsm_expected.txt`. El **golden** compara la tabla de referencia con una réplica del switch anterior. El de **detectores** prueba la conversión de lecturas en eventos. La **simulación** ejecuta el `core1_main()` real con motor, encoder y sensores simulados, incluidas fallas del encoder y del TMC2209; no reemplaza al ensayo en el equipo. `core1_live.c` usa el mismo modelo para la simulación interactiva del editor de la FSM.

```bash
python3 tools/fsm_gen/fsm_gen.py --check
cd tools/fsm_test
gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_audit test_fsm_audit.c -lm && ./test_audit
gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_dispatch test_fsm_dispatch.c -lm && ./test_dispatch
gcc -Wall -Wextra -o test_golden test_fsm_golden.c && ./test_golden
gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_detect test_fsm_detect.c && ./test_detect
gcc -Wall -Wextra -DENABLE_FSM_TABLE -Istubs -I../../headers -I../../lib/tmc2209 -o test_sim test_core1_sim.c ../../src/{core1_main,fsm_table,fsm_detect,closed_loop,encoder_watch,crosscore_logger}.c -lm && ./test_sim
```

Correrlos es obligatorio tras cualquier cambio en `fsm.json`, `fsm_table.c` o `core1_main.c`.

---

## Interfaz de Comandos y Telemetría (MQTT / CLI)

El sistema soporta el envío de comandos de movimiento y la configuración dinámica de credenciales mediante *dos interfaces unificadas*:
1. **MQTT**: Mediante la subscripción al tópico de comandos definido y publicando payloads de texto.
2. **CLI (Puerto Serial)**: Abriendo la consola UART/USB de la Pico y tecleando los comandos directamente.

Ambas interfaces convergen en el mismo parser (`cmd_dispatch_string`) y la misma validación de estado (`cmd_gate`): un comando `fsm_*` inválido para el estado actual se rechaza con `invalid_state` (y el ACK MQTT lo refleja). Los comandos de bajo nivel (`home_start`, `nsteps`, movimiento lineal) bypasean la validación FSM — son para banco de pruebas, no para operación clínica.

### Comandos de Operación Disponibles (Vía CLI o MQTT payload)

| Comando Payload | Descripción | Notas |
|---|---|---|
| `stop_imm` o `STOP_IMM` | Parada inmediata (Hard Stop) | Frena el motor deteniendo su generador abruptamente. Prioridad máxima: se procesa antes que cualquier comando pendiente en la cola. |
| `stop` o `STOP` | Parada | Hoy es idéntica a `stop_imm` (parada inmediata, sin rampa). |
| `fsm_home,<VEL>` | FSM: Inicio (Homing) | Inicia la secuencia de búsqueda del tope de inicio a la velocidad indicada (um/s). Ej: `fsm_home,1500.0` |
| `fsm_search,<VEL>` | FSM: Buscar jeringa | Inicia la búsqueda del émbolo de la jeringa a la velocidad indicada (um/s). Ej: `fsm_search,1200.0` |
| `fsm_dispense,<UM_1>,<VEL_1>[,...,<UM_5>,<VEL_5>]` | FSM: Dosificar | Infunde de 1 a 5 tramos seguidos; cada uno es una distancia (um) y una velocidad (um/s). Se rechaza completa si un tramo tiene menos de 10 um o dura menos de 50 ms (`bad_format`), o si la suma no entra en el recorrido que queda (`exceeds_travel`). STOP borra todos los tramos. Ej: `fsm_dispense,10000,450,2000,50` |
| `fsm_kvo[,<VEL>]` | FSM: Iniciar KVO | Mantiene la vía abierta hasta un STOP, una dosis nueva o el fin del recorrido. Sin velocidad usa el caudal de `config_kvo`; con ella (um/s), debe equivaler a 0,1–5 mL/h con la jeringa elegida. No se acepta durante una dosis. |
| `fsm_search_eot` | FSM: Buscar Fin de Carrera | Busca el tope de fin de carrera (End Of Travel). |
| `fsm_reset` | FSM: Reset | Detiene y resetea la máquina de estados a ST_UNHOMED. |
| `fsm_cont` | FSM: Nueva dosis | Tras una dosis completa, deja la bomba a la espera de otro `fsm_dispense`. |
| `fsm_occ_rel` | FSM: Liberar Oclusión | Retrocede el motor para liberar presión (solo desde `ST_OCCLUSION_STOPPING`). |
| `fsm_resume` | FSM: Reanudar | Tras una oclusión, termina el tramo interrumpido y los que faltan, o vuelve al KVO. |
| `fsm_calibrate[,<VEL_MOVE>[,<VEL_SEEK>]]` | FSM: Calibrar Encoder | Secuencia de ida y vuelta a los topes para medir el recorrido máximo en encoder counts. Velocidades opcionales (0 o ausente = default). El resultado se persiste automáticamente en Flash y se recarga al boot. Ej: `fsm_calibrate,1500,800` |
| `fsm_enc_reset` | Reset de encoder | Pone en cero la cuenta del encoder. No pasa por el gate ni cambia el estado FSM. |
| `home_start,<VEL>` | Homing manual (Atrás) | Motor se mueve en dirección negativa a la velocidad indicada (um/s; 0 = 1500) hasta el final de carrera, 85 mm como máximo. Ej: `home_start,1200` |
| `home_end,<VEL>` | Homing manual (Adelante) | Motor se mueve en dirección positiva a la velocidad indicada (um/s; 0 = 1500) hasta el final de carrera, 85 mm como máximo. Ej: `home_end,1200` |
| `nsteps,<pasos>,<freq_hz>` | Movimiento por pasos puros | Inyecta N pasos a una frecuencia fija (Hz). Ej: `nsteps,3200,500.0` |
| `<POSICION>,<VELOCIDAD>` | Movimiento lineal (fallback) | Mueve a la posición indicada (um) a la velocidad indicada (um/s). Se ejecuta si el payload no coincide con ningún comando anterior. Ej: `15000.0,500.0` |

### Comandos de Configuración y Red

Se usan normalmente por la consola serial (el parser es común, así que MQTT también los acepta) y se utilizan para guardar datos persistentes en la memoria **Flash** del microcontrolador (Thread-Safe mediante *multicore lockout*).

| Comando CLI | Descripción |
|---|---|
| `wifi_add,<SSID>,<PASS>[,<IP>[,<PORT>]]` | Agrega o actualiza una red en la lista persistente de perfiles (hasta 6 redes). Guarda en Flash y despierta la reconexión. IP y Puerto de broker son opcionales (default 1883). |
| `wifi_del,<SSID>` | Elimina una red de la lista persistente de perfiles en Flash. |
| `wifi_list` | Lista los perfiles Wi-Fi configurados en Flash (SSID, contraseña oculta, broker IP:Puerto) y la red activa. |
| `wifi_scan` | Ejecuta un escaneo inmediato del espectro de 2.4 GHz e imprime todas las redes detectadas con su RSSI, canal, autenticación y si están guardadas en memoria. |
| `wifi_connect,<SSID>` | Fuerza la conexión inmediata a un SSID específico sin importar la potencia de señal de otras redes. |
| `config_wifi,<SSID>,<PASS>`| Actualiza credenciales de Wi-Fi en RAM/Flash y agrega a los perfiles conocidos. |
| `config_mqtt,<IP>,<PORT>` | Guarda temporalmente en RAM y usa la nueva IP/Puerto del Broker. |
| `config_thresholds,<V_SYR>,<V_OCC>,<V_REL>` | Configura los 3 umbrales ADC de tensión (V): inicio jeringa, oclusión y liberación. |
| `set_syringe_thresh,<V>` | Configura el umbral de tensión (V) para detección de inicio de jeringa. |
| `set_occ_thresh,<V>` | Configura el umbral de tensión (V) para detección de oclusión. |
| `set_occ_rel_thresh,<V>` | Configura el umbral de tensión (V) para liberación de oclusión. |
| `config_antibolus,<auto\|manual>` | Configura el modo anti-bolus (`auto` habilitado por defecto, o `manual`). |
| `set_antibolus_auto,<1\|0>` | Habilita (1) o deshabilita (0) el mecanismo de anti-bolus automático. |
| `set_ssid,<SSID>` | Cambia únicamente el SSID del Wi-Fi en RAM. |
| `set_wpass,<PASS>` | Cambia únicamente la contraseña del Wi-Fi en RAM. |
| `set_mqtt_ip,<IP>` | Cambia únicamente la IP del Broker MQTT en RAM. |
| `set_mqtt_port,<PORT>`| Cambia únicamente el Puerto del Broker MQTT en RAM. |
| `config_kvo,<0\|1>[,<ML_H>]` | Al terminar cada dosis, seguir en KVO (`1`) o detenerse (`0`, de fábrica). Caudal de 0,1 a 5 mL/h (1,0 de fábrica); sin él se conserva el que tenía. Se guarda con `config_save`. |
| `config_save` | Escribe los valores de RAM en la Memoria Flash profunda de forma definitiva. (Solo funcionará si el motor no se está moviendo). |
| `config_info` | Muestra un resumen de variables actuales cargadas en el gestor (SSID, Broker IP:Port, perfiles, umbrales). |
| `reconnect` | Efectúa un reseteo *suave* (Soft Reset) del hardware Wi-Fi desasociándolo de su actual red (LwIP leave) obligándolo a re-escanear, re-engancharse y conectar MQTT sin reiniciar el procesador. |
| `net_disable` | Apaga el chip Wi-Fi (desactiva RF y tareas de red) para máximo ahorro de batería. |
| `net_enable` | Enciende el chip Wi-Fi y restaura la conectividad de red iniciando escaneo inteligente. |
| `adc` o `read_adc` | Lee y muestra de forma inmediata el valor raw (0-4095) y en voltios (0-3.3V) del sensor de fuerza / oclusión. |
| `log_en,<HDR>` | Activa una categoría de log de diagnóstico en el serial. Usar `ALL` para activar todas. |
| `log_dis,<HDR>` | Desactiva una categoría de log de diagnóstico. Usar `ALL` para silenciar todo. |

**Categorías de log disponibles (`<HDR>`):**

| Header | Descripción |
|---|---|
| `ALL` | Activa / desactiva todas las categorías a la vez. |
| `NET` | Conectividad de red (Wi-Fi scan, conexión, RSSI, canal, broker MQTT). |
| `SYS` | Salud del sistema (heap, temperatura, alimentación/batería, heartbeat). |
| `CMD` | Respuestas de comandos serie y MQTT. |
| `DBG` | Diagnóstico general y mensajes internos de Core 1. |
| `APP` | Sesión clínica (inicio, avance y fin). |
| `UI` | Acciones de la pantalla TFT. |
| `TST` | Modos de prueba de banco. |
| `TGT` | Target de movimiento (distancia y velocidad solicitados). |
| `CFG` | Configuración del driver aplicada (microsteps, corriente, chopper). |
| `KIN` | Cinemática calculada (um/paso, total de micropasos). |
| `PRF` | Perfil de aceleración calculado (frecuencias, segmentos). |
| `FSM` | Transiciones de estado y eventos de la FSM. |
| `ADC` | Lecturas y umbrales del ADC (fuerza, oclusión). |
| `PRG` | `p`: avance de la operación en curso (%). `car`: ubicación del carro en el recorrido (0 % = inicio, 100 % = fin). `pos`: posición en mm. `NA` = sin dato. |
| `ENC` | Lecturas del encoder (cuentas, posición y velocidad). |
| `MTR` / `MOT` / `TMC` | Eventos y parámetros de movimiento del motor y estado del TMC2209 (un solo filtro). |
| `HWS` | Telemetría de hardware en tiempo real (ADC fuerza, burbuja, switches, motor). |

> [!NOTE]
> Los mensajes de log serie siguen el formato `@<seg>.<dec> <TAG>: <clave>=<valor> ...`, por ejemplo `@  12.3 NET : wifi=CONN rssi=-52 ch=0`. Solo pares `clave=valor`, con claves cortas y sin unidades: tensión en V, posición en mm, distancia en µm, velocidad en µm/s, avance en %. `st` es el estado de la FSM (número o nombre); `why`, el motivo. Un comando mal escrito responde `err=format cmd=<comando>`: la sintaxis está en las tablas de arriba.
>
> Las alarmas críticas y de seguridad (prefijadas con `!`, ej. `!ALM`, `!OCC`, `!NET`) se imprimen siempre y no pueden silenciarse por diseño (IEC 60601-1-8 / IEC 62304).

### Tópicos MQTT

El sistema usa una jerarquía de tópicos con ID de dispositivo para soporte multi-bomba.
El `{id}` tiene el formato `bj-XXXXXXXX` derivado del ID único del chip (ej: `bj-a1b2c3d4`).
Ver [`ai_comm/MQTT_CONTRACT.md`](ai_comm/MQTT_CONTRACT.md) para el contrato completo (esquemas JSON, QoS, diagramas).

#### Tópicos activos

| Tópico | QoS | Retain | Descripción |
|--------|-----|--------|-------------|
| `bj/{id}/status` | 1 | Sí | Online/Offline. LWT configurado: el broker publica `offline` si se pierde el keepalive (60 s). |
| `bj/{id}/cmd` | 1 | No | Comandos con envelope `{"cid":N,"cmd":"..."}` (texto plano solo para `stop` / `stop_imm`) |
| `bj/{id}/cmd/ack` | 1 | No | `{"cid":N,"result":"accepted"\|"rejected"}`, con `reason` si se rechaza |
| `bj/{id}/telemetry/realtime` | 0 | No | LSW, encoder, ADC, PCAL9555 y motor cada 500 ms |
| `bj/{id}/telemetry/session` | 0 | No | Volumen, caudal, presión, posición, avance y energía cada 1 s (**volúmenes y caudal aún en 0**) |
| `bj/{id}/telemetry/diag` | 0 | No | Memoria, señal Wi-Fi, descartes MQTT y fallas del TMC2209 cada 5 s |
| `bj/{id}/state` | 1 | Sí | Estado actual de la FSM, por cambio y al conectar |
| `bj/{id}/event` | 1 | No | Transiciones FSM, alarmas (hoy `bub`, `drv`, `bat` y `mains`) e info de apagado |

**Suscripción recomendada en Node-RED:**
```
bj/+/status       QoS 1, retain=true
bj/+/state        QoS 1, retain=true
bj/+/telemetry/#  QoS 0
bj/+/event        QoS 1
bj/+/cmd/ack      QoS 1
```

#### Comandos vía `bj/{id}/cmd`

El payload es un JSON con `cid` y `cmd`. Todo comando recibe respuesta en `cmd/ack`:
```json
{"cid":17,"cmd":"fsm_dispense,10000.0,450.0"}
```
Los strings de comando son los mismos que los de la CLI (ver tabla de comandos más arriba).

#### Tópicos eliminados

`syringe_pump/*`, `bj/{id}/telemetry`, `bj/{id}/telemetry/sensors` y `bj/{id}/telemetry/motion` ya no se publican.

### TODO

#### MQTT / IoT
- [x] Identidad de dispositivo única (`device_id` derivado de chip ID, formato `bj-XXXXXXXX`)
- [x] Módulo `mqtt_topics` — jerarquía `bj/{id}/...` sin strings literales en el código
- [x] Last Will Testament (LWT) — broker publica `offline` ante desconexión inesperada
- [x] Fix bug topic en callbacks RX MQTT (`s_rx_topic`, `MQTT_DATA_FLAG_LAST`)
- [x] `MQTT_CONTRACT.md` — contrato de tópicos, esquemas JSON, QoS, diagrama cmd/ack
- [x] Migrar telemetría y logs a `bj/{id}/...` (eliminar literales `syringe_pump/*`) **PR2**
- [x] `nodered/pump_simulator.py` en el repo con tópicos `bj/{id}/*` actualizados **PR2**
- [x] `cmd_envelope` + ACK correlacionado en `bj/{id}/cmd/ack` **PR3**
- [x] `MQTT_MAX_PAYLOAD` (hoy 384) — fix truncamiento silencioso de telemetría (~162 chars > 127) **PR4**
- [ ] Dashboard Node-RED: ver avance en [`docker/TODO_Dashboard.txt`](docker/TODO_Dashboard.txt)
- [ ] Notificaciones PWA (Web Push)

#### Firmware
- [x] Implementar CLI para control del sistema.
- [x] Arquitectura de eventos pub-sub (broker + consumers serial/MQTT/HMI).
- [x] FSM table-driven con auditoría de cobertura y test golden en la PC (`tools/fsm_test`).
- [x] Dosis de hasta 5 tramos y KVO manual o al terminar la dosis *(probado en simulación, falta en el equipo)*.
- [x] Pipeline unificado de comandos con validación de estado FSM (`cmd_dispatcher` + `cmd_gate`).
- [x] Calibración punta a punta con persistencia en Flash y recarga al boot.
- [x] Detección de fallas por capas: stall de encoder, deadline de movimiento, timeouts de release de LSW.
- [ ] TFT + touch y lógica de menús. **WIP** *(integrado en `main` con LVGL/EEZ; faltan pausa y banners de alarma, ver `UI_BJ_CONTRACT.md`)*
- [ ] Implementar control lazo cerrado (driver+motor PAP, encoder). **WIP** *(lazo de desplazamiento activo; lazo de velocidad pendiente)*
- [ ] Implementar watchdog de hardware alimentado desde ambos cores.
- [ ] Librería sensor de fuerza: ADC → presión (mmHg), calibración persistida, detección de desconexión.
- [ ] Detector de burbujas: integración a la FSM *(el muestreo y la alarma ya existen)*.
- [ ] Publicar sesión clínica y alarma de oclusión por el broker.
- [ ] Migrar Flash a littlefs (config, calibración, log de eventos, sesiones).
- [ ] RTC DS3231 + timestamps reales en eventos y sesiones.
- [ ] Rutina de autochequeo inicial (POST) al boot.
- [ ] Modo bajo consumo y monitoreo de energía (batería/red).

> El backlog completo, priorizado y con contexto de cada item vive en [`ai_comm/TODO_notes.txt`](ai_comm/TODO_notes.txt).

### Documentación

| Documento | Contenido |
|---|---|
| [`CLAUDE_CODE_CONTEXT.md`](ai_comm/CLAUDE_CODE_CONTEXT.md) | **Arquitectura y reglas invariantes** — punto de entrada para desarrolladores y asistentes LLM |
| [`MQTT_CONTRACT.md`](ai_comm/MQTT_CONTRACT.md) | Contrato MQTT: tópicos, esquemas JSON, QoS, envelope cmd/ack |
| [`MEMORY_CONTRACT.md`](ai_comm/MEMORY_CONTRACT.md) | Layout de flash y reglas de persistencia |
| [`UI_BJ_CONTRACT.md`](ai_comm/UI_BJ_CONTRACT.md) | Integración del módulo TFT/touch en Core 0 |