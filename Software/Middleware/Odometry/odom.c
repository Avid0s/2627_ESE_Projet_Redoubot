////////////////////////////////////////////////////////////////////////////////////////////////////
// Fichier : odom.c
// Auteur : G Vid

//Boucle d'odométrie à 5 ms (osDelayUntil) : Calculer le déplacement linéaire d 
// via la moyenne des deux roues, et l'angle  par intégration du gyroscope Z 
// (ou filtre complémentaire encodeurs/gyro). Mettre à jour X=X+d() et Y=Y+d().

void odom(void *parameters)
{
  TickType_t xLastWakeTime;
  xLastWakeTime = xTaskGetTickCount();
  while (1)
  {
    // Calcul de la distance parcourue par le robot
    float d = (deltaD + deltaG) / 2.0; // moyenne des deux roues

    // Calcul de l'angle du robot
    float angle = sommeAnVif; // angle filtré

    // Mise à jour des coordonnées X et Y du robot
    X += d * cos(angle);
    Y += d * sin(angle);

    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5)); // boucle toutes les 5 ms
  }
}