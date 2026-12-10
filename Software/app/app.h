#ifndef APP_H
#define APP_H

#include <stdint.h>

typedef enum {
    APP_STATE_INIT = 0,
    APP_STATE_RECHERCHE,
    APP_STATE_APPROCHE,
    APP_STATE_SAISIE_ET_LECTURE,
    APP_STATE_NAVIGATION_ZONE,
    APP_STATE_DEPOT,
    APP_STATE_ERREUR_CRITIQUE
} app_state_t;

<<<<<<< HEAD
typedef enum {
    APP_SUBSTATE_NONE = 0,
    /* INIT */
    APP_SUB_CONFIG_PERIPHERIQUES,
    APP_SUB_CALIBRATION_IMU,
    APP_SUB_VERIFICATION_BATTERIE,
    /* RECHERCHE */
    APP_SUB_ROTATION_BALAYAGE,
    APP_SUB_DEPLACEMENT_EXPLORATION,
    /* APPROCHE */
    APP_SUB_ALIGNEMENT_CIBLE,
    APP_SUB_AVANCE_LENTE,
    /* SAISIE_ET_LECTURE */
    APP_SUB_ATTENTE_FERMETURE,
    APP_SUB_LECTURE_COULEUR,
    /* NAVIGATION_ZONE */
    APP_SUB_ROTATION_CAP,
    APP_SUB_DEPLACEMENT_LIGNE_DROITE,
    /* DEPOT */
    APP_SUB_ATTENTE_OUVERTURE,
    APP_SUB_RECUL_DEGAGEMENT,
    /* ERREUR_CRITIQUE */
    APP_SUB_ARRET_URGENCE
} app_substate_t;

void           app_init(void);
void           app_process(void);
void           app_set_state(app_state_t state);
app_state_t    app_get_state(void);
app_substate_t app_get_substate(void);
=======
void        app_init(void);
void        app_start(void);
void        app_set_state(app_state_t state);
app_state_t app_get_state(void);
>>>>>>> 242ee0e (feat : Started the RTOS implementation)

#endif /* APP_H */
