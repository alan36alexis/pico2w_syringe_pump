/* GENERADO por tools/fsm_gen/fsm_gen.py a partir de fsm.json. No editar a mano. */
#ifndef FSM_STATES_H
#define FSM_STATES_H

/* El número de estado se publica por MQTT: es fijo y no se reutiliza. */
typedef enum {
    ST_UNHOMED             = 0, /* Sin referencia de posición */
    ST_HOMING              = 1, /* Busca el switch de inicio */
    ST_RELEASING_LSW_START = 2, /* Sale del switch de inicio */
    ST_READY_AT_HOME       = 3, /* En origen, listo */
    ST_SEARCHING_SYRINGE   = 4, /* Avanza hasta tocar el émbolo */
    ST_SYRINGE_ENGAGED     = 5, /* Émbolo en contacto */
    ST_DISPENSING          = 6, /* Infundiendo */
    ST_DISPENSE_COMPLETED  = 7, /* Dosis terminada */
    ST_SET_NEW_DISPENSE    = 8, /* Espera una dosis nueva */
    ST_SEARCHING_EOT       = 9, /* Busca el switch de fin */
    ST_RELEASING_LSW_END   = 10, /* Sale del switch de fin */
    ST_END_OF_TRAVEL       = 11, /* En fin de recorrido */
    ST_FAULT               = 12, /* Motor cortado */
    ST_OCCLUSION_STOPPING  = 13, /* Frena por oclusión */
    ST_OCCLUSION_RELEASE   = 14, /* Retrocede para aliviar */
    ST_OCCLUSION_PAUSED    = 15, /* Aliviada, espera reanudar */
    ST_MANUAL_OVERRIDE     = 16, /* Movimiento de banco */
    ST_CALIB_SEEK_START    = 17, /* Calibración: va al inicio */
    ST_CALIB_SEEK_END      = 18, /* Calibración: va al fin */
    ST_BRAKING_LSW_START   = 19, /* Frena sobre el inicio */
    ST_BRAKING_LSW_END     = 20, /* Frena sobre el fin */
    ST_KVO                 = 21, /* Mantiene la vía abierta */
    ST_COUNT               = 22 /* centinela: último id + 1 */
} Core1State_t;

/* EV_CMD_*: comandos de Core 0. iEV_*: eventos internos de Core 1. */
typedef enum {
    EV_NONE                  = 0, /* Sin evento */
    EV_CMD_HOME              = 1, /* fsm_home */
    EV_CMD_SEARCH_SYRINGE    = 2, /* fsm_search */
    EV_CMD_START_DISPENSE    = 3, /* fsm_dispense */
    EV_CMD_SEARCH_EOT        = 4, /* fsm_search_eot */
    EV_CMD_RESET             = 5, /* fsm_reset */
    EV_CMD_CONTINUE_DISPENSE = 6, /* fsm_cont */
    EV_CMD_OCC_RELEASE       = 7, /* fsm_occ_rel */
    EV_CMD_RESUME_DISPENSE   = 8, /* fsm_resume */
    EV_CMD_CALIBRATE         = 9, /* fsm_calibrate */
    iEV_LSW_START_HIT        = 10, /* Switch de inicio activo, yendo hacia él */
    iEV_LSW_START_RELEASED   = 11, /* Switch de inicio liberado */
    iEV_LSW_END_HIT          = 12, /* Switch de fin activo, yendo hacia él */
    iEV_LSW_END_RELEASED     = 13, /* Switch de fin liberado */
    iEV_CONTACT_DETECTED     = 14, /* Fuerza sobre el umbral de contacto */
    iEV_TARGET_REACHED       = 15, /* El motor pasó de moverse a estar detenido */
    iEV_ENCODER_FAULT        = 16, /* Error del driver TMC2209 (DRV_ERR o UV_CP) */
    iEV_OCCLUSION_DETECTED   = 17, /* Fuerza sobre el umbral de oclusión */
    iEV_OCC_RELEASED         = 18, /* Fuerza bajo el umbral de alivio */
    iEV_LSW_END_CONTINUE     = 19, /* Sin emisor ni transiciones */
    iEV_ENCODER_STALL        = 20, /* Layer 2: el encoder no acompaña al motor */
    iEV_TIMEOUT              = 21, /* Layer 3: venció el plazo del movimiento */
    EV_CMD_START_KVO         = 22, /* fsm_kvo */
    EV_COUNT                 = 23 /* centinela: último id + 1 */
} Core1Event_t;

/* Inicializadores de tablas de nombres. Un id retirado queda en NULL. */
#define FSM_STATE_NAMES { \
    [ST_UNHOMED] = "ST_UNHOMED", \
    [ST_HOMING] = "ST_HOMING", \
    [ST_RELEASING_LSW_START] = "ST_RELEASING_LSW_START", \
    [ST_READY_AT_HOME] = "ST_READY_AT_HOME", \
    [ST_SEARCHING_SYRINGE] = "ST_SEARCHING_SYRINGE", \
    [ST_SYRINGE_ENGAGED] = "ST_SYRINGE_ENGAGED", \
    [ST_DISPENSING] = "ST_DISPENSING", \
    [ST_DISPENSE_COMPLETED] = "ST_DISPENSE_COMPLETED", \
    [ST_SET_NEW_DISPENSE] = "ST_SET_NEW_DISPENSE", \
    [ST_SEARCHING_EOT] = "ST_SEARCHING_EOT", \
    [ST_RELEASING_LSW_END] = "ST_RELEASING_LSW_END", \
    [ST_END_OF_TRAVEL] = "ST_END_OF_TRAVEL", \
    [ST_FAULT] = "ST_FAULT", \
    [ST_OCCLUSION_STOPPING] = "ST_OCCLUSION_STOPPING", \
    [ST_OCCLUSION_RELEASE] = "ST_OCCLUSION_RELEASE", \
    [ST_OCCLUSION_PAUSED] = "ST_OCCLUSION_PAUSED", \
    [ST_MANUAL_OVERRIDE] = "ST_MANUAL_OVERRIDE", \
    [ST_CALIB_SEEK_START] = "ST_CALIB_SEEK_START", \
    [ST_CALIB_SEEK_END] = "ST_CALIB_SEEK_END", \
    [ST_BRAKING_LSW_START] = "ST_BRAKING_LSW_START", \
    [ST_BRAKING_LSW_END] = "ST_BRAKING_LSW_END", \
    [ST_KVO] = "ST_KVO" }

#define FSM_EVENT_NAMES { \
    [EV_NONE] = "EV_NONE", \
    [EV_CMD_HOME] = "EV_CMD_HOME", \
    [EV_CMD_SEARCH_SYRINGE] = "EV_CMD_SEARCH_SYRINGE", \
    [EV_CMD_START_DISPENSE] = "EV_CMD_START_DISPENSE", \
    [EV_CMD_SEARCH_EOT] = "EV_CMD_SEARCH_EOT", \
    [EV_CMD_RESET] = "EV_CMD_RESET", \
    [EV_CMD_CONTINUE_DISPENSE] = "EV_CMD_CONTINUE_DISPENSE", \
    [EV_CMD_OCC_RELEASE] = "EV_CMD_OCC_RELEASE", \
    [EV_CMD_RESUME_DISPENSE] = "EV_CMD_RESUME_DISPENSE", \
    [EV_CMD_CALIBRATE] = "EV_CMD_CALIBRATE", \
    [iEV_LSW_START_HIT] = "iEV_LSW_START_HIT", \
    [iEV_LSW_START_RELEASED] = "iEV_LSW_START_RELEASED", \
    [iEV_LSW_END_HIT] = "iEV_LSW_END_HIT", \
    [iEV_LSW_END_RELEASED] = "iEV_LSW_END_RELEASED", \
    [iEV_CONTACT_DETECTED] = "iEV_CONTACT_DETECTED", \
    [iEV_TARGET_REACHED] = "iEV_TARGET_REACHED", \
    [iEV_ENCODER_FAULT] = "iEV_ENCODER_FAULT", \
    [iEV_OCCLUSION_DETECTED] = "iEV_OCCLUSION_DETECTED", \
    [iEV_OCC_RELEASED] = "iEV_OCC_RELEASED", \
    [iEV_LSW_END_CONTINUE] = "iEV_LSW_END_CONTINUE", \
    [iEV_ENCODER_STALL] = "iEV_ENCODER_STALL", \
    [iEV_TIMEOUT] = "iEV_TIMEOUT", \
    [EV_CMD_START_KVO] = "EV_CMD_START_KVO" }

#endif /* FSM_STATES_H */
