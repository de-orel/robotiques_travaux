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

// -- capteurs de ligne

#define NB_IR 5

const int ANGLE_CALIBRATION = 360;   // rotation cumulée pendant la calibration

float integral = 0;
float lastError = 0;

double capCentre = 0;           
double angleDemiTour = 180.0;   
double angleDroit = 90.0;
bool spinStarted = false;       
bool isCalibrated = false;

Adafruit_seesaw ss;

int moveSpeed = 75;

struct Capteur{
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

// -- machine à états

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

// -- télémétrie

int cpEnAttente = -1;          // checkpoint à annoncer (-1 = aucun)
int dernierEtatEnvoye = -1;    // -1 : force l'envoi du premier état

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);   // évite de bloquer la boucle si un message n'a pas de \n

  encoderConfig();
  led.setpin(LEDPIN);
  gyro.begin();

  if (!ss.begin()) {
    Serial.println("Erreur de connexion au LyneTracker");
    while (1);
  }
  Serial.println("Connexion réussie au LyneTracker!");
}

void loop() {

  unsigned long currentTime = millis();

  // readDistanceTask(currentTime); 
  encodersTask();
  gyroTask(currentTime);         
  commandeTask();
  gestState(currentTime);
  telemetrieTask(currentTime);   // J'annonce un changement d'état directement après gestState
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

void repondre(const String& cmd) {
  Serial.print("j'ai exécuté ");
  Serial.println(cmd);
}

void refuser(const String& cmd) {
  Serial.print("commande refusée : ");
  Serial.println(cmd);
}

void traiterCommande(String cmd) {
  int virgule = cmd.indexOf(',');
  String nom = (virgule < 0) ? cmd : cmd.substring(0, virgule);

  int valeurs[4];
  int n = extraireValeurs(cmd, valeurs, 4);

  if      (nom.equalsIgnoreCase("W")) cmdAvancer(cmd);
  else if (nom.equalsIgnoreCase("A")) cmdGauche(cmd);
  else if (nom.equalsIgnoreCase("S")) cmdReculer(cmd);
  else if (nom.equalsIgnoreCase("D")) cmdDroite(cmd);
  else if (nom.equalsIgnoreCase("T")) cmdArreter(cmd);
  else if (nom.equalsIgnoreCase("E")) cmdKlaxon(cmd);
  else if (nom.equalsIgnoreCase("l") && n == 3) cmdLumiere(0, valeurs[0], valeurs[1], valeurs[2], cmd);   // anneau complet
  else if (nom.equalsIgnoreCase("l") && n == 4) cmdLumiere(valeurs[0], valeurs[1], valeurs[2], valeurs[3], cmd);
  else if (nom.equalsIgnoreCase("p") && n == 1) cmdVitesse(valeurs[0], cmd);
  else if (nom.equalsIgnoreCase("C") || nom.equalsIgnoreCase("cal")) cmdCalibrer(cmd);
  else if (nom.equalsIgnoreCase("GO") || nom.equalsIgnoreCase("ligne")) cmdGo(cmd);
  else if (nom.equalsIgnoreCase("STOP")) cmdStop(cmd);
  else if (nom.equalsIgnoreCase("MAN")) cmdManuel(cmd);
  else cmdInconnue(cmd);
}

void cmdAvancer(const String& cmd)  { repondre(cmd); }
void cmdGauche(const String& cmd)   { repondre(cmd); }
void cmdReculer(const String& cmd)  { repondre(cmd); }
void cmdDroite(const String& cmd)   { repondre(cmd); }
void cmdArreter(const String& cmd)  { repondre(cmd); }
void cmdKlaxon(const String& cmd)   { repondre(cmd); }

// i = 0 : tout l'anneau, sinon la LED i (1 à 12)
void cmdLumiere(int i, int r, int g, int b, const String& cmd) { repondre(cmd); }

// x : vitesse de croisière (50 à 255)
void cmdVitesse(int x, const String& cmd) { repondre(cmd); }


void cmdCalibrer(const String& cmd) {
  if (!robotAuRepos()) { refuser(cmd); return; }

  repondre(cmd);
  currentState = CALIBRATION;
}

void cmdGo(const String& cmd) {
  if (!robotAuRepos()) { refuser(cmd); return; }

  if (!isCalibrated) {
    Serial.println("calibration requise (C)");
    currentState = NON_CALIB;
    return;
  }

  repondre(cmd);

  capCentre = zAngle;             
  resetPID();
  chronoStart();                  
  currentState = SUIVRE_LIGNE;    
}

void cmdStop(const String& cmd) {
  arreterTout();
  chronoStop();
  eteindreLeds();
  currentState = TERMINE;
  repondre(cmd);
}

void cmdManuel(const String& cmd) {
  arreterTout();
  currentState = MANUEL;
  repondre(cmd);
}

void cmdInconnue(const String& cmd) {
  Serial.println("cmd INCONNUE");
  if (robotAuRepos()) currentState = CMD_INVALIDE; 
}

void arreterTout() {
  stopEncoders();
  spinStarted = false;   // annule un pivot en cours, le prochain spin() repartira avec init = true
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

bool ligneVisible(){
  int somme = 0;
  for(int i = 0; i < NB_IR; i++) somme += 1000 - capteurs[i].valeurNormalisee;

  return somme >= 100;
}

void followLine(float adjustment){
  int leftSpeed = moveSpeed + adjustment;
  int rightSpeed = moveSpeed - adjustment;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setMoteurs(leftSpeed, rightSpeed);
}

void calibrer(){

  for (int i = 0; i < NB_IR; i++){
    capteurs[i].valeurLue = ss.analogRead(i);
    if (capteurs[i].valeurLue < capteurs[i].valeurMin){
      capteurs[i].valeurMin = capteurs[i].valeurLue;
    }
    if (capteurs[i].valeurLue > capteurs[i].valeurMax){
      capteurs[i].valeurMax = capteurs[i].valeurLue;
    }
  }
}

float capteurLectureNormalisee(int index){
  float range = capteurs[index].valeurMax - capteurs[index].valeurMin;
  if (range < 1) return 1000;   // capteur non calibré 

  return (capteurs[index].valeurLue - capteurs[index].valeurMin) / range * 1000.0;
}

float calculerPositionLigne(){
  float numerateur = 0;
  float denominateur = 0;

  for(int i = 0; i < NB_IR; i++){
    float v = 1000 - capteurs[i].valeurNormalisee;   // noir = grand poids
    numerateur += v * (i - 2);
    denominateur += v;
  }

  if (denominateur < 100) return 0;   // ligne perdue
  return numerateur / (float)denominateur * 1000; 
}

void resetPID(){integral = 0.0; lastError = 0.0;}  

float computePID(float position, float consigne = 0.0f) {
    static float kp = 0.05; // Coefficient proportionnel
    static float ki = 0.0;  // Coefficient intégral
    static float kd = 1;    // Coefficient dérivé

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

void normaliserValeurs(){
  for(int i = 0; i < 5; i++){
    capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
    capteurs[i].onLine = (capteurs[i].valeurNormalisee <= 600) ? true : false; 
  }
}

int lireCapteur(int i){
  capteurs[i].valeurLue = ss.analogRead(i);
  return constrain((int)capteurLectureNormalisee(i), 0, 1000);
}

// ------------------------------------------- états -------------------------------------

void calibrationTask(){

  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurMin = 1023;
    capteurs[i].valeurMax = 0;
  }

  while(!spin(ANGLE_CALIBRATION, millis())){
    gyroTask(millis());
    encodersTask();
    calibrer();
    telemetrieTask(millis());
  }

  isCalibrated = true; 
  currentState = ATTENTE;
}

void demiTourTask(unsigned long currentTime){  // lorsqu'on perd la ligne
  if(spin(angleDemiTour, currentTime)){
    capCentre = zAngle;
    resetPID();
    currentState = SUIVRE_LIGNE;
  }
}

void followLineTask(unsigned long currentTime){

  if (!isCalibrated) {
    currentState = NON_CALIB;
    return;
  }

  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurLue = ss.analogRead(i);
  }

  normaliserValeurs();

  int nbOnline = 0;
  for(int i = 0; i < NB_IR; i++) nbOnline += capteurs[i].onLine;

  if(nbOnline >= 3){
    stopEncoders();
    entrerVerification();   // remet phaseVerif à 0 et passe à l'état VERIFICATION
    return;               
  } 
  float position = calculerPositionLigne();

  if (fabs(position) < 300) {
    capCentre = zAngle;   // robot bien centré, on retient son cap
  }

  float adjustment = computePID(position, 0.0f);
  followLine(adjustment);
}

void InvalidCommandTask(unsigned long currentTime){
  const int BLINK_RATE = 250;
  const int DELAY = 3000;
  static unsigned long exitTime = 0;

  static unsigned long lastTimeBlink = 0;
  static bool isOn = false;
  static bool first = true;

  if(first){
    exitTime = currentTime + DELAY;
    lastTimeBlink = currentTime;
    first = false;
  }

  if(currentTime - lastTimeBlink >= BLINK_RATE){
    isOn = !isOn;
    if(isOn){
      led.setColor(0, 0, 0);
    }
    else{
      led.setColor(0, 255, 0, 0);   // rouge
    }

    led.show();
    lastTimeBlink = currentTime;
  }

  bool transition = (currentTime >= exitTime);

  if(transition){
    led.setColor(0, 0, 0);
    led.show();
    first = true;
    currentState = ATTENTE;
  }

}

void notCalibratedTask(unsigned long currentTime){
  const int BLINK_RATE = 250;
  const int DELAY = 3000;
  static unsigned long exitTime = 0;

  static unsigned long lastTimeBlink = 0;
  static bool isOn = false;
  static bool first = true;

  if(first){
    exitTime = currentTime + DELAY;
    lastTimeBlink = currentTime;
    first = false;
  }

  if(currentTime - lastTimeBlink >= BLINK_RATE){
    isOn = !isOn;
    if(isOn){
      led.setColor(0, 0, 0);
    }
    else{
      led.setColor(0, 255, 255, 0);   // jaune
    }

    led.show();
    lastTimeBlink = currentTime;
  }

  bool transition = (currentTime >= exitTime);

  if(transition){
    led.setColor(0, 0, 0);
    led.show();
    first = true;
    currentState = ATTENTE;
  }
}

void eteindreLeds(){
  for(int i = 1; i <= LEDNUM; i++){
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
    case APPROCHE_COLIS: break;
    case DEMI_TOUR: demiTourTask(currentTime); break;
    case ATTENTIF: break;
    case VERIFICATION: verificationTask(currentTime); break;
    case STATIONNEMENT: break;
    case MANUEL: break;
    case TERMINE: break;
    case CMD_INVALIDE: InvalidCommandTask(currentTime); break;
    case NON_CALIB: notCalibratedTask(currentTime); break;
    default: currentState = ATTENTE; break;
  }
}

int phaseVerif = 0;          // 0 : pivot 1er côté, 1 : mesure, 2 : pivot 180°, 3 : mesure
const int DIST_LIBRE_CM = 30;

const float CIRC_ROUE_CM = 20.26;  
const float DIST_AXE_CM = 6.0;     
float odoBaseL = 0, odoBaseR = 0;

void rechercherLigneTask(){
  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurLue = ss.analogRead(i);
  }

  normaliserValeurs();
  
  int nbOnLine = 0
  for(int i = 0; i < NB_IR; i++) nbOnLine += capteur[i].onLine;

  if(onLine >= 3){
    stopMotors();
    currentState = VIRAGE;
  }
}

void virageTask(unsigned long currentTime){
  if(spin(-angleDroit, currentTime)){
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
    case 3: {
      
      if (currentTime - dernierEchantillon < (nbEchantillons == 0 ? PIVOT_SETTLE_MS : 60)) break;
      dernierEchantillon = currentTime;

      float d = ultraSensor.distanceCm();
      if (d >= 2.0 && d < DIST_LIBRE_CM) nbBloques++;   
      nbEchantillons++;
      if (nbEchantillons < 3) break;

      if (nbBloques < 2) {                  
        capCentre = zAngle;
        resetPID();
        currentState = SUIVRE_LIGNE;
      } else if (phaseVerif == 1) {         
        phaseVerif = 2;
      } else {                           
        currentState = STATIONNEMENT;
      }
      break;
    }
  }
}

// ------------------------------------------- encodeurs et moteurs -------------------------------------

void isr_process_encoder1(void)
{
  if (digitalRead(encoder_1.getPortB()) == 0) encoder_1.pulsePosMinus();
  else encoder_1.pulsePosPlus();
}

void isr_process_encoder2(void)
{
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

// Garde la vitesse entre MIN_PWM et maxSpeed en conservant le signe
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

void checkpoint(int n) { cpEnAttente = n; }   // à appeler quand un checkpoint est complété (A = 1, B = 2, ...)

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
    if (d >= 2.0) ultrasonicDistance = d;   // J'ignore les lectures invalides
  }
}
