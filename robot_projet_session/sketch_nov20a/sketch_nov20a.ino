// N.A: 2249427

#include <MeAuriga.h>
#include <Wire.h>
#include <Arduino.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>

const bool TELEMETRIE_ACTIVE = true;

const short SPEED_PIVOT = 50;
const int MIN_PWM = 35;
const float ANGLE_TOLERANCE_DEG = 1.0;
const unsigned long PIVOT_SETTLE_MS = 300;

double zAngle = 0.0;

// -- leds

const int LEDNUM = 12;
const int LEDPIN = 44;

// -- objets

MeEncoderOnBoard encoder_1(SLOT1);
MeEncoderOnBoard encoder_2(SLOT2);
MeRGBLed led(0, LEDNUM);
MeGyro gyro(0, 0x69);
MeUltrasonicSensor ultraSensor(PORT_10);

int ultrasonicDistance = 400;

const int BUZZER_PIN = 45;
const unsigned long KLAXON_MS = 300;
bool klaxonActif = false;
unsigned long klaxonFin = 0;

// -- colis et anneau de leds
// N.A. 2249427
const int DIST_DETECTION_COLIS_CM = 50;
const int DIST_COLIS_CM = 20;
const int LED_AVANT_DEBUT = 1;
const int LED_ARRIERE_DEBUT = 7;

int nbTRencontres = 0;
int nbCheckpoints = 0;
int colisEtat = 0;
bool colisRecupere = false;
const float DIST_STATIONNEMENT_CM = 10.0;
const int DIST_ARRIVEE_CM = 10;
bool cpFFait = false;
bool cpFArme = false;
bool stationnementAligne = false;
T bool ledsRougesActives = false;
const int SPEED_APPROCHE_COLIS = 45;
unsigned long tempsPhaseColis = 0;
float distColis = 400;

// -- capteurs de ligne

#define NB_IR 5

const int ANGLE_CALIBRATION = 360;  // rotation cumulée pendant la calibration

float integral = 0;
float lastError = 0;

double capCentre = 0;
double angleDemiTour = 180.0;
double angleDroit = 90.0;
bool spinStarted = false;
bool avanceVersAxe = false;  // true lorsque la ligne est détectée je fais avancer le robot pour amener son axe sur la ligne
bool isCalibrated = false;

Adafruit_seesaw ss;

int moveSpeed = 75;

struct Capteur {
  int valeurMin = 1023;
  int valeurMax = 0;
  int valeurLue;
  int valeurNormalisee;
  bool onLine = false;
};

Capteur capteurs[NB_IR];

int pwmGauche = 0;
int pwmDroit = 0;

// -- chronomètre de mission

unsigned long chronoDebut = 0;
unsigned long chronoFin = 0;
bool chronoActif = false;

enum State {
  ATTENTE,
  CALIBRATION,
  DEMARRAGE,
  RECHERCHE_LIGNE,
  SUIVRE_LIGNE,
  VIRAGE,
  APPROCHE_COLIS,
  DEMI_TOUR,
  ATTENTIF,
  VERIFICATION,
  STATIONNEMENT,
  MANUEL,
  TERMINE,
  CMD_INVALIDE,
  NON_CALIB
};
State currentState = ATTENTE;

// -- commandes série

String serialMessage = "";
bool messageRecu = false;
String cmdManuelle = "";

// -- télémétrie

int cpEnAttente = -1;        // checkpoint à annoncer (-1 = aucun)
int dernierEtatEnvoye = -1;  // -1 : force l'envoi du premier état

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  encoderConfig();
  led.setpin(LEDPIN);
  gyro.begin();

  if (!ss.begin()) {
    Serial.println("Erreur de connexion au LyneTracker");
    while (1)
      ;
  }
  Serial.println("Connexion réussie au LyneTracker!");
}

void loop() {

  unsigned long currentTime = millis();

  encodersTask();
  gyroTask(currentTime);
  commandeTask();
  klaxonTask(currentTime);
  gestState(currentTime);
  telemetrieTask(currentTime);
}

// ------------------------------------------- commandes -------------------------------------

void serialEvent() {
  if (!Serial.available()) return;

  serialMessage = Serial.readStringUntil('\n');
  serialMessage.trim();
  messageRecu = true;
}

void commandeTask() {
  if (!messageRecu) return;
  messageRecu = false;
  traiterCommande(serialMessage);
}

int extraireValeurs(const String& cmd, int valeurs[], int maxValeurs) {
  int n = 0;
  int debut = cmd.indexOf(',');

  while (debut >= 0 && n < maxValeurs) {
    int fin = cmd.indexOf(',', debut + 1);
    String morceau = (fin < 0) ? cmd.substring(debut + 1) : cmd.substring(debut + 1, fin);
    valeurs[n++] = morceau.toInt();
    debut = fin;
  }
  return n;
}

bool robotAuRepos() {
  return currentState == ATTENTE || currentState == TERMINE;
}

void traiterCommande(String cmd) {
  int virgule = cmd.indexOf(',');
  String nom = (virgule < 0) ? cmd : cmd.substring(0, virgule);

  int valeurs[4];
  int n = extraireValeurs(cmd, valeurs, 4);

  // En mode manuel, W A S D T sont gérées par manuelTask()
  if (currentState == MANUEL && (nom.equalsIgnoreCase("W") || nom.equalsIgnoreCase("A") || nom.equalsIgnoreCase("S") || nom.equalsIgnoreCase("D") || nom.equalsIgnoreCase("T"))) {
    cmdManuelle = nom;
    return;
  }

  if (nom.equalsIgnoreCase("E")) cmdKlaxon();
  else if (nom.equalsIgnoreCase("l") && n == 3) cmdLumiere(0, valeurs[0], valeurs[1], valeurs[2]);  // anneau complet
  else if (nom.equalsIgnoreCase("l") && n == 4) cmdLumiere(valeurs[0], valeurs[1], valeurs[2], valeurs[3]);
  else if (nom.equalsIgnoreCase("p") && n == 1) cmdVitesse(valeurs[0]);
  else if (nom.equalsIgnoreCase("C") || nom.equalsIgnoreCase("cal")) cmdCalibrer(cmd);
  else if (nom.equalsIgnoreCase("GO") || nom.equalsIgnoreCase("ligne")) cmdGo();
  else if (nom.equalsIgnoreCase("STOP")) cmdStop(cmd);
  else if (nom.equalsIgnoreCase("MAN")) cmdManuel(cmd);
  else cmdInconnue(cmd);
}

// démarre le son (PWM matériel, ne bloque pas) ; klaxonTask() l'arrête après KLAXON_MS
void cmdKlaxon() {
  analogWrite(BUZZER_PIN, 128);
  klaxonActif = true;
  klaxonFin = millis() + KLAXON_MS;
}

void klaxonTask(unsigned long currentTime) {
  if (klaxonActif && currentTime >= klaxonFin) {
    analogWrite(BUZZER_PIN, 0);
    klaxonActif = false;
  }
}

void cmdLumiere(int i, int r, int g, int b) {
  if (i < 0 || i > LEDNUM) return;

  r = constrain(r, 0, 255);
  g = constrain(g, 0, 255);
  b = constrain(b, 0, 255);

  led.setColor(i, r, g, b); 
  led.show();
}

void cmdVitesse(int x) {
  moveSpeed = constrain(x, 50, 255);
}


void cmdCalibrer(const String& cmd) {
  if (!robotAuRepos()) return;

  currentState = CALIBRATION;
}

void cmdGo() {
  if (!robotAuRepos()) return;

  if (!isCalibrated) {
    Serial.println("calibration requise (C)");
    currentState = NON_CALIB;
    return;
  }

  avanceVersAxe = false;
  nbCheckpoints = 0;
  nbTRencontres = 0;
  cpFFait = false;
  cpFArme = false;
  colisEtat = 0;
  colisRecupere = false;
  ultrasonicDistance = 400;
  currentState = DEMARRAGE;

  unsigned long debut = millis();
  int phaseAffichee = -1;

  while (millis() - debut < 6000) {
    unsigned long t = millis();
    encodersTask();
    gyroTask(t);
    telemetrieTask(t);

    int phase = (t - debut) / 1000;

    if (phase < 3) {
      rainbowTask(t);
    } else if (phase != phaseAffichee) {
      phaseAffichee = phase;

      if (phase == 3) {
        led.setColor(0, 255, 0, 0);
        Serial.println("3");
      } else if (phase == 4) {
        led.setColor(0, 255, 255, 0);
        Serial.println("2");
      } else {
        led.setColor(0, 0, 255, 0);
        Serial.println("1");
      }

      led.show();
    }
  }

  Serial.println("GO! Boy");
  eteindreLeds();

  capCentre = zAngle;
  resetPID();
  chronoStart(); 
  setMoteurs(moveSpeed, moveSpeed);  // avance en ligne droite jusqu'à la ligne
  currentState = RECHERCHE_LIGNE;
}

void cmdStop(const String& cmd) {
  arreterTout();
  chronoStop();
  avanceVersAxe = false;
  ledsRougesActives = false;
  stationnementAligne = false;
  cmdManuelle = "";
  currentState = TERMINE; 
}

void cmdManuel(const String& cmd) {
  arreterTout();
  cmdManuelle = "";
  currentState = MANUEL;
}

void manuelTask(unsigned long currentTime) {
  static unsigned long derniereLecture = 0;

  // checkpoint F 
  if (colisEtat == 2 && !cpFFait && currentTime - derniereLecture >= 60) {
    derniereLecture = currentTime;
    float d = ultraSensor.distanceCm();
    if (!cpFArme) {
      if (d > DIST_ARRIVEE_CM) cpFArme = true; 
    } else if (d >= 2.0 && d <= DIST_ARRIVEE_CM) {
      cpFFait = true;
      checkpoint(6);
    }
  }

  if (cmdManuelle == "") return;

  String c = cmdManuelle;
  cmdManuelle = "";

  if (c.equalsIgnoreCase("W")) setMoteurs(moveSpeed, moveSpeed);       
  else if (c.equalsIgnoreCase("S")) setMoteurs(-moveSpeed, -moveSpeed);
  else if (c.equalsIgnoreCase("A")) setMoteurs(-moveSpeed, moveSpeed); 
  else if (c.equalsIgnoreCase("D")) setMoteurs(moveSpeed, -moveSpeed);
  else if (c.equalsIgnoreCase("T")) stopEncoders();
}

void cmdInconnue(const String& cmd) {
  Serial.println("cmd INCONNUE");
  if (robotAuRepos()) currentState = CMD_INVALIDE;
}

void arreterTout() {
  stopEncoders();
  spinStarted = false; 
}

// -- chronomètre

void chronoStart() {
  chronoDebut = millis();
  chronoFin = 0;
  chronoActif = true;
}

void chronoStop() {
  if (chronoActif) {
    chronoFin = millis() - chronoDebut;
    chronoActif = false;
  }
}

unsigned long chronoMission() {
  return chronoActif ? millis() - chronoDebut : chronoFin;
}

// ------------------------------------------- capteurs et suivi de ligne -------------------------------------

bool ligneVisible() {
  int somme = 0;
  for (int i = 0; i < NB_IR; i++) somme += 1000 - capteurs[i].valeurNormalisee;

  return somme >= 100;
}

void followLine(float adjustment) {
  int leftSpeed = moveSpeed + adjustment;
  int rightSpeed = moveSpeed - adjustment;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMoteurs(leftSpeed, rightSpeed);
}

void calibrer() {

  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurLue = ss.analogRead(i);
    if (capteurs[i].valeurLue < capteurs[i].valeurMin) {
      capteurs[i].valeurMin = capteurs[i].valeurLue;
    }
    if (capteurs[i].valeurLue > capteurs[i].valeurMax) {
      capteurs[i].valeurMax = capteurs[i].valeurLue;
    }
  }
}

float capteurLectureNormalisee(int index) {
  float range = capteurs[index].valeurMax - capteurs[index].valeurMin;
  if (range < 1) return 1000;  // capteur non calibré

  return (capteurs[index].valeurLue - capteurs[index].valeurMin) / range * 1000.0;
}

float calculerPositionLigne() {
  float numerateur = 0;
  float denominateur = 0;

  for (int i = 0; i < NB_IR; i++) {
    float v = 1000 - capteurs[i].valeurNormalisee;  // noir = grand poids
    numerateur += v * (i - 2);
    denominateur += v;
  }

  if (denominateur < 100) return 0;  // ligne perdue
  return numerateur / (float)denominateur * 1000;
}

void resetPID() {
  integral = 0.0;
  lastError = 0.0;
}

float computePID(float position, float consigne = 0.0f) {
  static float kp = 0.05;  // Coefficient proportionnel
  static float ki = 0.0;   // Coefficient intégral
  static float kd = 1;     // Coefficient dérivé

  static float derivative = 0;

  float error = position - consigne;

  integral += error;

  // Limiter l'intégrale pour éviter l'emballement
  const float integralLimit = 500;
  integral = constrain(integral, -integralLimit, integralLimit);

  derivative = error - lastError;
  lastError = error;

  float output = kp * error + ki * integral + kd * derivative;

  return output;
}

void normaliserValeurs() {
  for (int i = 0; i < 5; i++) {
    capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
    capteurs[i].onLine = (capteurs[i].valeurNormalisee <= 600) ? true : false;
  }
}

int lireCapteur(int i) {
  capteurs[i].valeurLue = ss.analogRead(i);
  return constrain((int)capteurLectureNormalisee(i), 0, 1000);
}

// ------------------------------------------- états -------------------------------------

void calibrationTask() {

  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurMin = 1023;
    capteurs[i].valeurMax = 0;
  }

  while (!spin(ANGLE_CALIBRATION, millis())) {
    gyroTask(millis());
    encodersTask();
    calibrer();
    telemetrieTask(millis());
  }

  isCalibrated = true;
  currentState = ATTENTE;
}

void demiTourTask(unsigned long currentTime) {  // lorsqu'on perd la ligne
  if (spin(angleDemiTour, currentTime)) {
    capCentre = zAngle;
    resetPID();
    currentState = SUIVRE_LIGNE;
  }
}

void followLineTask(unsigned long currentTime) {

  if (!isCalibrated) {
    currentState = NON_CALIB;
    return;
  }

  // la boîte est détectée à 50 cm devant 
  readDistanceTask(currentTime);
  if (!colisRecupere && ultrasonicDistance <= DIST_DETECTION_COLIS_CM) {
    entrerApprocheColis(currentTime);
    return;
  }

  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurLue = ss.analogRead(i);
  }

  normaliserValeurs();

  int nbOnline = 0;
  for (int i = 0; i < NB_IR; i++) nbOnline += capteurs[i].onLine;

  if (nbOnline >= 3) {
    stopEncoders();
    entrerVerification(); 
    return;
  }
  float position = calculerPositionLigne();

  if (fabs(position) < 300) {
    capCentre = zAngle;
  }

  float adjustment = computePID(position, 0.0f);
  followLine(adjustment);
}

void InvalidCommandTask(unsigned long currentTime) {
  const int BLINK_RATE = 250;
  const int DELAY = 3000;
  static unsigned long exitTime = 0;

  static unsigned long lastTimeBlink = 0;
  static bool isOn = false;
  static bool first = true;

  if (first) {
    exitTime = currentTime + DELAY;
    lastTimeBlink = currentTime;
    first = false;
  }

  if (currentTime - lastTimeBlink >= BLINK_RATE) {
    isOn = !isOn;
    if (isOn) {
      led.setColor(0, 0, 0);
    } else {
      led.setColor(0, 255, 0, 0);  // rouge
    }

    led.show();
    lastTimeBlink = currentTime;
  }

  bool transition = (currentTime >= exitTime);

  if (transition) {
    led.setColor(0, 0, 0);
    led.show();
    first = true;
    currentState = ATTENTE;
  }
}

void notCalibratedTask(unsigned long currentTime) {
  const int BLINK_RATE = 250;
  const int DELAY = 3000;
  static unsigned long exitTime = 0;

  static unsigned long lastTimeBlink = 0;
  static bool isOn = false;
  static bool first = true;

  if (first) {
    exitTime = currentTime + DELAY;
    lastTimeBlink = currentTime;
    first = false;
  }

  if (currentTime - lastTimeBlink >= BLINK_RATE) {
    isOn = !isOn;
    if (isOn) {
      led.setColor(0, 0, 0);
    } else {
      led.setColor(0, 255, 255, 0);  // jaune
    }

    led.show();
    lastTimeBlink = currentTime;
  }

  bool transition = (currentTime >= exitTime);

  if (transition) {
    led.setColor(0, 0, 0);
    led.show();
    first = true;
    currentState = ATTENTE;
  }
}

void eteindreLeds() {
  for (int i = 1; i <= LEDNUM; i++) {
    led.setColor(i, 0, 0, 0);
  }

  led.setColor(0, 0, 0, 0);
  led.show();
}

void gestState(unsigned long currentTime) {

  switch (currentState) {
    case ATTENTE: break;
    case CALIBRATION: calibrationTask(); break;
    case DEMARRAGE: break;
    case RECHERCHE_LIGNE: rechercherLigneTask(); break;
    case SUIVRE_LIGNE: followLineTask(currentTime); break;
    case VIRAGE: virageTask(currentTime); break;
    case APPROCHE_COLIS: approcheColisTask(currentTime); break;
    case DEMI_TOUR: demiTourTask(currentTime); break;
    case ATTENTIF: break;
    case VERIFICATION: verificationTask(currentTime); break;
    case STATIONNEMENT: stationnementTask(currentTime); break;
    case MANUEL: manuelTask(currentTime); break;
    case TERMINE: rainbowTask(currentTime); break;
    case CMD_INVALIDE: InvalidCommandTask(currentTime); break;
    case NON_CALIB: notCalibratedTask(currentTime); break;
    default: currentState = ATTENTE; break;
  }
}

int phaseVerif = 0;
const int DIST_LIBRE_CM = 30;

const float CIRC_ROUE_CM = 20.26;
const float DIST_AXE_CM = 6.0;
float odoBaseL = 0, odoBaseR = 0;

void rechercherLigneTask() {
  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurLue = ss.analogRead(i);
  }

  normaliserValeurs();

  int nbOnLine = 0;
  for (int i = 0; i < NB_IR; i++) nbOnLine += capteurs[i].onLine;

  // ligne détectée 
  if (!avanceVersAxe && nbOnLine >= 3) {
    avanceVersAxe = true;
    odoBaseL = encoder_1.getCurPos();
    odoBaseR = encoder_2.getCurPos();
  }

  double erreur = zAngle - capCentre;
  double sortie = 6.0 * erreur;
  setMoteurs(moveSpeed - sortie, moveSpeed + sortie);

  if (avanceVersAxe && distanceParcourueCm() >= DIST_AXE_CM) {
    stopEncoders();
    avanceVersAxe = false;
    currentState = VIRAGE;
  }
}

void entrerApprocheColis(unsigned long currentTime) {
  capCentre = zAngle;
  ledsRougesActives = true;
  tempsPhaseColis = currentTime;
  distColis = ultrasonicDistance;

  checkpoint(1);               // checkpoint A (allume la led 1 violette)
  led.setColor(2, 255, 0, 0);  
  led.setColor(9, 255, 0, 0);
  led.show();

  currentState = APPROCHE_COLIS;
}

void approcheColisTask(unsigned long currentTime) {
  static unsigned long derniereLecture = 0;

  if (ledsRougesActives && currentTime - tempsPhaseColis >= 3000) {
    ledsRougesActives = false;
    afficherAnneau();
  }

  if (currentTime - derniereLecture >= 60) {
    derniereLecture = currentTime;
    float d = ultraSensor.distanceCm();
    if (d >= 2.0) distColis = d;  // j'ignore les lectures invalides
  }

  if (distColis <= DIST_COLIS_CM) {
    stopEncoders();
    if (ledsRougesActives) return; 

    colisRecupere = true;
    colisEtat = 1; 
    checkpoint(2);  // checkpoint B
    currentState = DEMI_TOUR;
    return;
  }

  // ralentit dès la détection
  int vitesse = (distColis <= DIST_COLIS_CM + 10) ? SPEED_APPROCHE_COLIS : 60;
  double sortie = 6.0 * (zAngle - capCentre);
  setMoteurs(vitesse - sortie, vitesse + sortie);
}

void stationnementTask(unsigned long currentTime) {

  if (!stationnementAligne) {
    if (spin(capCentre - zAngle, currentTime)) {
      capCentre = zAngle;
      odoBaseL = encoder_1.getCurPos(); 
      odoBaseR = encoder_2.getCurPos();
      stationnementAligne = true;
    }
    return;
  }

  if (distanceParcourueCm() >= DIST_STATIONNEMENT_CM) {
    stopEncoders();
    colisEtat = 2;
    cpFArme = false;  // F ne compte qu'après avoir quitté la boîte du stationnement
    checkpoint(5);    // checkpoint E
    cmdManuelle = "";
    currentState = MANUEL;
    return;
  }

  double sortie = 6.0 * (zAngle - capCentre);
  setMoteurs(moveSpeed - sortie, moveSpeed + sortie);
}

void virageTask(unsigned long currentTime) {
  if (spin(-angleDroit, currentTime)) {
    capCentre = zAngle;
    resetPID();
    currentState = SUIVRE_LIGNE;
  }
}

float distanceParcourueCm() {
  float posMoy = (fabs(encoder_1.getCurPos() - odoBaseL) + fabs(encoder_2.getCurPos() - odoBaseR)) / 2.0;
  return posMoy / 360.0 * CIRC_ROUE_CM;
}

void entrerVerification() {
  phaseVerif = -1;
  odoBaseL = encoder_1.getCurPos();
  odoBaseR = encoder_2.getCurPos();
  currentState = VERIFICATION;
}


void verificationTask(unsigned long currentTime) {
  static unsigned long dernierEchantillon = 0;
  static int nbEchantillons = 0, nbBloques = 0;

  if (phaseVerif == -1) {
    double erreur = zAngle - capCentre;
    double sortie = 6.0 * erreur;
    setMoteurs(moveSpeed - sortie, moveSpeed + sortie);

    if (distanceParcourueCm() >= DIST_AXE_CM) {
      stopEncoders();
      phaseVerif = 0;
    }
    return;
  }

  switch (phaseVerif) {
    case 0:
    case 2:
      if (spin(phaseVerif == 0 ? -angleDroit : 2 * angleDroit, currentTime)) {
        nbEchantillons = 0;
        nbBloques = 0;
        dernierEchantillon = currentTime;
        phaseVerif++;
      }
      break;

    case 1:
    case 3:
      {

        if (currentTime - dernierEchantillon < (nbEchantillons == 0 ? PIVOT_SETTLE_MS : 60)) break;
        dernierEchantillon = currentTime;

        float d = ultraSensor.distanceCm();
        if (d >= 2.0 && d < DIST_LIBRE_CM) nbBloques++;
        nbEchantillons++;
        if (nbEchantillons < 3) break;

        if (nbBloques < 2) {
          checkpoint(3 + nbTRencontres);  // C, D, ... : direction libre trouvée à ce T
          nbTRencontres++;
          capCentre = zAngle;
          resetPID();
          currentState = SUIVRE_LIGNE;
        } else if (phaseVerif == 1) {
          phaseVerif = 2;
        } else {
          stationnementAligne = false;
          currentState = STATIONNEMENT;
        }
        break;
      }
  }
}

// ------------------------------------------- encodeurs et moteurs -------------------------------------

void isr_process_encoder1(void) {
  if (digitalRead(encoder_1.getPortB()) == 0) encoder_1.pulsePosMinus();
  else encoder_1.pulsePosPlus();
}

void isr_process_encoder2(void) {
  if (digitalRead(encoder_2.getPortB()) == 0) encoder_2.pulsePosMinus();
  else encoder_2.pulsePosPlus();
}

void encoderConfig() {
  attachInterrupt(encoder_1.getIntNum(), isr_process_encoder1, RISING);
  attachInterrupt(encoder_2.getIntNum(), isr_process_encoder2, RISING);

  encoder_1.setPulse(9);
  encoder_2.setPulse(9);

  encoder_1.setRatio(39.267);
  encoder_2.setRatio(39.267);

  encoder_1.setPosPid(1.8, 0, 1.2);
  encoder_2.setPosPid(1.8, 0, 1.2);

  encoder_1.setSpeedPid(0.18, 0, 0);
  encoder_2.setSpeedPid(0.18, 0, 0);

  // PWM 8 kHz
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
}

void encodersTask() {
  encoder_1.loop();
  encoder_2.loop();
}


void setMoteurs(int gauche, int droite) {
  pwmGauche = gauche;
  pwmDroit = droite;
  encoder_2.setTarPWM(gauche);
  encoder_1.setTarPWM(-droite);
}

void stopEncoders() {
  setMoteurs(0, 0);
  encoder_1.setMotorPwm(0);
  encoder_2.setMotorPwm(0);
}

// ------------------------------------------- gyro  -------------------------------------

void gyroTask(unsigned long ct) {
  static double previousZ = 0.0;
  static bool firstTime = true;

  gyro.update();
  double z = gyro.getAngleZ();

  if (firstTime) {
    firstTime = false;
    previousZ = z;
    return;
  }

  // J'accumule la variation pour pouvoir pivoter de plus de 180 degrés
  double delta = z - previousZ;

  if (delta > 180) delta -= 360;
  else if (delta < -180) delta += 360;

  zAngle += delta;
  previousZ = z;
}

int limitSpeed(float value, int maxSpeed) {
  value = constrain(value, -maxSpeed, maxSpeed);

  if (fabs(value) < MIN_PWM) {
    value = value < 0 ? -MIN_PWM : MIN_PWM;
  }

  return (int)value;
}

bool pivotTask(unsigned long ct, float angleDeg, int speed, bool init) {
  static unsigned long previousTime = 0;
  const unsigned long rate = 20;

  static double zAngleGoal = 0.0;
  static double previousError = 0.0;

  const double kp = 3.0;
  const double kd = 4.0;

  if (init) {
    previousTime = ct;
    zAngleGoal = zAngle + angleDeg;
    previousError = angleDeg;

    return false;
  }

  if (ct - previousTime < rate) return false;

  previousTime = ct;

  double error = zAngleGoal - zAngle;

  if (fabs(error) <= ANGLE_TOLERANCE_DEG) {
    stopEncoders();
    return true;
  }

  double output = kp * error + kd * (error - previousError);
  previousError = error;

  int pivotSpeed = limitSpeed(output, speed);

  setMoteurs(pivotSpeed, -pivotSpeed);

  return false;
}


bool spin(double angleDeg, unsigned long currentTime) {
  if (!spinStarted) {
    spinStarted = true;
    pivotTask(currentTime, angleDeg, SPEED_PIVOT, true);
    return false;
  }

  if (pivotTask(currentTime, angleDeg, SPEED_PIVOT, false)) {
    spinStarted = false;
    return true;
  }

  return false;
}

// ------------------------------------------- télémétrie -------------------------------------

void checkpoint(int n) {
  cpEnAttente = n;
  nbCheckpoints = n;
  afficherAnneau();
}

void afficherAnneau() {
  for (int i = 1; i <= LEDNUM; i++) led.setColor(i, 0, 0, 0);

  for (int i = 0; i < nbCheckpoints && i < 6; i++) {
    led.setColor(LED_AVANT_DEBUT + i, 50, 0, 50);
  }

  if (colisEtat != 0) {
    for (int i = 0; i < 6; i++) {
      if (colisEtat == 1) led.setColor(LED_ARRIERE_DEBUT + i, 255, 80, 0);  // orange
      else led.setColor(LED_ARRIERE_DEBUT + i, 0, 255, 0);                  // vert
    }
  }

  led.show();
}

int etatTelemetrie() {
  if (currentState == CMD_INVALIDE || currentState == NON_CALIB) return ATTENTE;
  return (int)currentState;
}

void telemetrieTask(unsigned long ct) {
  if (!TELEMETRIE_ACTIVE) return;

  static unsigned long lastTime = 0;
  const unsigned long RATE = 1000;

  bool periodique = (ct - lastTime >= RATE);
  bool changementEtat = (etatTelemetrie() != dernierEtatEnvoye);
  bool checkpointAEnvoyer = (cpEnAttente >= 0);

  if (!periodique && !changementEtat && !checkpointAEnvoyer) return;

  StaticJsonDocument<256> doc;
  doc["ts"] = ct;
  doc["chrono"] = chronoMission();

  if (periodique) {
    lastTime = ct;
    doc["gz"] = round(gyro.getAngleZ() * 100) / 100.0;
    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = pwmGauche;
    pwm["r"] = pwmDroit;
    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < NB_IR; i++) capt.add(lireCapteur(i));
  }
  if (changementEtat) {
    doc["etat"] = etatTelemetrie();
    dernierEtatEnvoye = etatTelemetrie();
  }
  if (checkpointAEnvoyer) {
    doc["cp"] = cpEnAttente;
    cpEnAttente = -1;
  }

  serializeJson(doc, Serial);
  Serial.println();
}

// ------------------------------------------- ultrason  -------------------------------------

void readDistanceTask(unsigned long currentTime) {
  static unsigned long previousTime = 0;
  const unsigned long RATE_READ = 300;

  if (currentTime - previousTime >= RATE_READ) {
    previousTime = currentTime;

    float d = ultraSensor.distanceCm();
    if (d >= 2.0) ultrasonicDistance = d;  // J'ignore les lectures invalides
  }
}

void rainbowTask(unsigned long currentTime) {
  static unsigned long lastTime = 0;
  static int offset = 0;
  const unsigned long RATE = 80;

  if (currentTime - lastTime < RATE) return;
  lastTime = currentTime;
  offset = (offset + 12) % 256;

  for (int i = 1; i <= LEDNUM; i++) {
    int pos = (offset + i * 256 / LEDNUM) % 256;
    int r, g, b;
    if (pos < 85) {
      r = pos * 3;
      g = 255 - pos * 3;
      b = 0;
    } else if (pos < 170) {
      pos -= 85;
      r = 255 - pos * 3;
      g = 0;
      b = pos * 3;
    } else {
      pos -= 170;
      r = 0;
      g = pos * 3;
      b = 255 - pos * 3;
    }
    led.setColor(i, r, g, b);
  }
  led.show();
}