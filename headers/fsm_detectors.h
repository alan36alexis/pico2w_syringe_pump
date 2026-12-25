/* GENERADO por tools/fsm_gen/fsm_gen.py a partir de fsm.json. No editar a mano. */
/* Solo para src/fsm_detect.c. Los campos están en fsm_detect.h (Detector_t). */
#ifndef FSM_DETECTORS_H
#define FSM_DETECTORS_H

/* Si se cumplen varios en el mismo ciclo, gana el primero. */
static const Detector_t DETECTORS[] = {
    /* Fuerza > umbral de contacto. Se evalúa en: ST_SEARCHING_SYRINGE */
    { iEV_CONTACT_DETECTED, DET_FORCE_V, true,
      DET_THR_CONTACT, 0.0f, 1 },
    /* Fuerza > umbral de oclusión, 3 lecturas seguidas. Se evalúa en: ST_DISPENSING, ST_KVO */
    { iEV_OCCLUSION_DETECTED, DET_FORCE_V, true,
      DET_THR_OCCLUSION, 0.0f, 3 },
    /* Fuerza < umbral de alivio, 3 lecturas seguidas. Se evalúa en: ST_OCCLUSION_RELEASE */
    { iEV_OCC_RELEASED, DET_FORCE_V, false,
      DET_THR_OCC_RELEASE, 0.0f, 3 },
};

#endif /* FSM_DETECTORS_H */
