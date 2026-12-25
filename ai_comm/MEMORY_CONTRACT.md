# Contrato de Estructura de Memoria — Bomba de Infusión a Jeringa IoT

Documento de referencia para el firmware (Pico 2W / RP2350).  
Define el layout de la memoria flash, los datos persistentes y las reglas de acceso.

**Última actualización:** 2026-12-23. Describe lo implementado; lo no implementado está marcado como tal.

---

## Mapa de memoria flash (RP2350 — 4 MB)

| Región | Tamaño | Direcciones (XIP) | Estado |
|---|---|---|---|
| Código + datos (firmware) | Variable | `0x10000000` → dinámico | Gestionado por el linker |
| LittleFS (logger + perfiles de jeringa) | 256 KB (64 sectores) | `0x103BF000` → `0x103FEFFF` | **Reservado, no implementado** |
| `SystemConfig_t` + `ShutdownRecord_t` (flash cruda) | 1 sector de 4 KB | `0x103FF000` → `0x103FFFFF` | Activo |

El linker no tiene hoy ninguna reserva explícita para estas dos regiones finales.

```c
// src/config_manager.c
#define CONFIG_FLASH_OFFSET   (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)  // 0x3FF000 en Pico 2W
#define CONFIG_MAGIC_WORD     0xA1B2C3D8
#define CONFIG_FLASH_BUF_SIZE (4 * FLASH_PAGE_SIZE)                        // 1024 bytes de config
#define SHUTDOWN_REC_OFFSET   CONFIG_FLASH_BUF_SIZE                        // +1024 dentro del sector
#define SHUTDOWN_REC_MAGIC    0x50574F31
#define SECTOR_WRITE_SIZE     (CONFIG_FLASH_BUF_SIZE + FLASH_PAGE_SIZE)    // 1280 bytes programados
```

---

## Estructura de configuración — `SystemConfig_t`

Definida en `headers/config_manager.h`. **No** es `packed`. Tamaño: **860 bytes**
(un `_Static_assert` exige que entre en `CONFIG_FLASH_BUF_SIZE`).

| Offset | Campo | Tipo | Descripción |
|---|---|---|---|
| 0 | `magic` | `uint32_t` | `CONFIG_MAGIC_WORD` |
| 4 | `wifi_ssid` | `char[32]` | Red Wi-Fi activa |
| 36 | `wifi_pass` | `char[64]` | Contraseña activa |
| 100 | `mqtt_ip` | `char[16]` | Broker MQTT activo |
| 116 | `mqtt_port` | `uint16_t` | Puerto del broker activo |
| 118 | `wifi_enabled` | `uint8_t` | 1 = habilitado, 0 = ahorro de batería |
| 119 | `calibration_valid` | `uint8_t` | 1 = calibrado |
| 120 | `calibrated_max_encoder_count` | `int32_t` | Cuentas de encoder de punta a punta |
| 124 | `device_id` | `char[17]` | `bj-XXXXXXXX` |
| 144 | `thresh_syringe_contact_v` | `float` | Umbral de contacto con el émbolo (V) |
| 148 | `thresh_occlusion_v` | `float` | Umbral de oclusión (V) |
| 152 | `thresh_occ_release_v` | `float` | Umbral de liberación de oclusión (V) |
| 156 | `auto_antibolus_enabled` | `uint8_t` | 1 = automático, 0 = manual |
| 157 | `wifi_profile_count` | `uint8_t` | Perfiles válidos (0..6) |
| 158 | `kvo_enabled` | `uint8_t` | 1 = seguir en KVO al terminar la dosis |
| 159 | `kvo_rate_dml_h` | `uint8_t` | Caudal de KVO en décimas de mL/h (1..50) |
| 160 | `wifi_profiles` | `WifiProfile_t[6]` | 116 bytes por perfil |
| 856 | `crc` | `uint32_t` | Checksum (ver abajo) |

`WifiProfile_t`: `ssid[32]`, `pass[64]`, `mqtt_ip[16]`, `uint16_t mqtt_port`, `uint8_t valid`, `int8_t last_rssi`.

### Valores por defecto (magic inválido o checksum incorrecto)

| Campo | Default |
|---|---|
| `wifi_enabled` | `1` |
| `calibration_valid` / `calibrated_max_encoder_count` | `0` / `0` (en runtime se usa `MAX_TRAVEL_ENCODER_COUNT`) |
| `thresh_syringe_contact_v` | `0.3` V |
| `thresh_occlusion_v` | `0.5` V |
| `thresh_occ_release_v` | `0.3` V |
| `auto_antibolus_enabled` | `1` |
| `kvo_enabled` / `kvo_rate_dml_h` | `0` / `10` (1,0 mL/h) |
| `wifi_profiles` | 2 perfiles de fábrica definidos en `headers/mqtt_client.h` |
| Red y broker activos | Los del perfil 0 |
| `device_id` | `bj-` + primeros 8 caracteres del ID único del chip |

Los dos campos de KVO ocupan lo que antes era relleno en 0: un equipo ya programado conserva redes y calibración, y arranca con el
KVO desactivado. Un caudal fuera de rango se reemplaza por el de fábrica. No quedan bytes libres en la estructura.

Si la configuración es válida pero no tiene ningún perfil, se cargan los 2 de fábrica y se guarda.

---

## Registro de apagado — `ShutdownRecord_t`

Se escribe en cada apagado ordenado (pulsador o batería mínima), en la página siguiente a la
configuración (`0x103FF400`). Tiene magic propio: agregarlo **no** invalidó las configuraciones
existentes. Como el borrado abarca todo el sector, cada `config_manager_save()` lo reescribe.

| Offset | Campo | Tipo | Descripción |
|---|---|---|---|
| 0 | `magic` | `uint32_t` | `SHUTDOWN_REC_MAGIC` |
| 4 | `reason` | `uint8_t` | 1 = pulsador, 2 = batería mínima |
| 5 | `fsm_state` | `uint8_t` | Estado FSM antes de detener |
| 6 | `_reserved` | `uint8_t[2]` | Alineación |
| 8 | `vbus_v` | `float` | Tensión de VBUS (V) |
| 12 | `uptime_s` | `uint32_t` | Tiempo encendido |
| 16 | `encoder_count` | `int32_t` | Última cuenta informada |
| 20 | `position_mm` | `float` | Última posición informada |
| 24 | `progress_pct` | `float` | Avance de la última dispensación |
| 28 | `infused_volume_ml` | `float` | De `PumpContext_t` (aún sin integrar con la FSM) |
| 32 | `target_volume_ml` | `float` | Ídem |
| 36 | `rate_ml_h` | `float` | Ídem |
| 40 | `checksum` | `uint32_t` | Suma de los bytes anteriores |

---

## Checksum

El campo se llama `crc`, pero **no es un CRC32**: es la suma de 32 bits de todos los bytes
anteriores a él.

```c
size_t len = sizeof(SystemConfig_t) - sizeof(uint32_t);
for (size_t i = 0; i < len; i++) sum += p[i];
```

Detecta menos errores que un CRC (por ejemplo, no detecta bytes permutados).
Reemplazarlo por CRC32 está **pendiente** y requiere cambiar el magic.

---

## Reglas de acceso a flash

### ¿Cuándo se puede escribir?

La regla es: **solo con el motor detenido**.

```c
// return false si el motor está en movimiento (y no hay override); true en caso contrario
bool config_manager_save(bool override_motor_check);
```

Cómo se cumple hoy:

| Llamador | `override_motor_check` | Protección |
|---|---|---|
| `config_save` y alta/baja de perfiles Wi-Fi | `false` | `config_manager_save` consulta `tmc2209_is_moving()` |
| Calibración (`event_broker.c`) | `true` | El broker espera un estado FSM sin movimiento |
| Apagado (`power_manager.c`) | `false` | Envía STOP y espera la FSM en `ST_UNHOMED` y el motor quieto |
| `config_manager_init()` (arranque) | `true` | El motor aún no se movió |

Ningún guardado se ejecuta antes de que `config_manager_init()` cargue la configuración.

El comando `config_save` responde `accepted` aunque el guardado se rechace por motor en movimiento.

### Secuencia de escritura (RP2350 multicore)

```
1. Verificar que el motor no esté en movimiento
2. multicore_lockout_start_blocking()   ← suspende Core 1
3. save_and_disable_interrupts()
4. flash_range_erase(CONFIG_FLASH_OFFSET, FLASH_SECTOR_SIZE)
5. flash_range_program(CONFIG_FLASH_OFFSET, buf, SECTOR_WRITE_SIZE)
6. restore_interrupts()
7. multicore_lockout_end_blocking()     ← reanuda Core 1
```

---

## Calibración del encoder

1. Core 1 completa la calibración → actualiza `g_sys_config.calibrated_max_encoder_count`,
   `calibration_valid = 1` y `g_calibration_dirty = true`.
2. `task_event_broker` (Core 0) espera a que la FSM esté sin movimiento, llama a
   `config_manager_save(true)` y emite `EV_SYS_CALIBRATION_SAVED`.
3. Al arrancar, `task_init` publica el valor persistido en `calibration_max_encoder_count`.

---

## No implementado

### Calibración táctil
Los límites crudos del touch están fijos en `src/touch_driver.c` (`RAW_X_MIN`, etc.).
Persistirlos implica agregar campos a `SystemConfig_t` y cambiar el magic.

### LittleFS
Reservado para registros de infusión, perfiles de jeringa y configuración extendida.
Antes de habilitarlo hay que asegurar con el linker que el binario no alcance esa región.

### Base de datos de jeringas
`SyringeProfile_t` está definida en `headers/syringe_pump_api.h`; no hay persistencia.

---

## Versiones

| Campo | Valor |
|---|---|
| SystemConfig magic | `0xA1B2C3D8` |
| Flash target | RP2350 — 4 MB (Pico 2W) |
| Integridad | Suma de bytes de 32 bits (no CRC32) |
| Migración entre versiones | No hay: un magic distinto restaura los valores por defecto |

> Al cambiar el layout de `SystemConfig_t` hay que cambiar `CONFIG_MAGIC_WORD` y actualizar este documento.
