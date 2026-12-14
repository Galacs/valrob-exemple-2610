#include <Arduino.h>

#include <cnfx_can/cnfx_can.h>
#include <cnfx_line_sensor/line_sensor.h>
#include <cnfx_motor/motor.h>

using cnfx::can::CanController;
using cnfx::line::LineSensor;
using cnfx::motor::Mode;
using cnfx::motor::Motor;


// Un capteur est "sur la ligne" au-dessus de cette valeur.
constexpr uint16_t kBlackThreshold = 3700;

// Vitesse de croisiere, en pourcentage de PWM.
constexpr int kBaseSpeed = 45;

// Gains du correcteur PD.
//   kP : pourcentage de PWM par unite d'ecart (0 = ligne au centre, 1 = bord).
//   kD : pourcentage de PWM par (unite d'ecart par seconde), amortit les
//        oscillations. Mettre 0 si le robot tremble sur une piste bruyante.
constexpr float kKp = 55.0f;
constexpr float kKd = 0.5f;

// Sens de chaque moteur : -1 parce qu'une PWM positive fait reculer le robot.
constexpr int kLeftSign = -1;
constexpr int kRightSign = -1;

// Mettre false si ls1 est monte a droite et ls10 a gauche.
constexpr bool kLs1IsLeft = false;

// Canaux du driver : 0 a 3 sur la carte quad (J6 a J9).
constexpr uint8_t kLeftChannel = 1;
constexpr uint8_t kRightChannel = 0;

// Adresses CAN des cartes (cavaliers JP2 a JP4 du driver, JP1 a JP3 des capteurs).
constexpr uint8_t kDriverNode = 0;
constexpr uint8_t kSensorNode = 2;

// Periode de la boucle de regulation, et delai avant de tout arreter quand la
// ligne est perdue.
constexpr uint32_t kPeriodMs = 10;
constexpr uint32_t kLostTimeoutMs = 600;

// Affichage de la barre de capteurs et des consignes sur la console USB.
constexpr bool kDebug = true;

// ---------------------------------------------------------------------------
// Objets CNFX
// ---------------------------------------------------------------------------

CanController can;
LineSensor sensors(can, kSensorNode);
Motor leftMotor(can, kDriverNode, kLeftChannel);
Motor rightMotor(can, kDriverNode, kRightChannel);

namespace {

constexpr uint8_t kSensorCount = 10;

struct TrackPosition {
  bool onLine;  // au moins un capteur voit du noir
  float error;  // -1 = ligne a gauche, 0 = au centre, +1 = a droite
};

float clampf(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

int roundToInt(float value) {
  return static_cast<int>(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

// Convertit une consigne "avance positive" en pourcentage de PWM moteur.
int pwmCommand(float forwardPercent, int sign) {
  return sign * roundToInt(clampf(forwardPercent, -100.0f, 100.0f));
}

// Envoie les consignes seulement quand elles changent : la carte driver garde
// la derniere valeur recue.
void drive(int leftCommand, int rightCommand) {
  static int lastLeft = 999;
  static int lastRight = 999;

  if (leftCommand != lastLeft) {
    leftMotor.set(Mode::PWM, static_cast<float>(leftCommand));
    lastLeft = leftCommand;
  }
  if (rightCommand != lastRight) {
    rightMotor.set(Mode::PWM, static_cast<float>(rightCommand));
    lastRight = rightCommand;
  }
}

// Moyenne ponderee des capteurs qui voient du noir : c'est la position de la
// ligne sous la barre. Une ligne large (carrefour, virage serre) donne 0.
TrackPosition readLine(const cnfx::line::Reading& reading) {
  const uint16_t values[kSensorCount] = {reading.ls1, reading.ls2, reading.ls3,
                                         reading.ls4, reading.ls5, reading.ls6,
                                         reading.ls7, reading.ls8, reading.ls9,
                                         reading.ls10};

  float sum = 0.0f;
  int count = 0;

  for (uint8_t i = 0; i < kSensorCount; ++i) {
    if (values[i] <= kBlackThreshold) continue;

    float position = (static_cast<float>(i) - 4.5f) / 4.5f;  // -1 .. +1
    if (!kLs1IsLeft) position = -position;

    sum += position;
    ++count;
  }

  if (count == 0) return {false, 0.0f};
  return {true, sum / static_cast<float>(count)};
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);

  // Sur la carte CB-1 des docs, le CAN est sur GPIO 47 (RX) / 48 (TX).
  if (!can.begin(GPIO_NUM_11, GPIO_NUM_12)) {
    Serial.println("CAN : initialisation impossible");
  }

  sensors.begin();
  sensors.configure(255, 1000, 50);  // LED, modulation Hz, rafraichissement Hz

  // La carte driver conserve sa derniere consigne : on demarre a l'arret.
  leftMotor.set(Mode::PWM, 0.0f);
  rightMotor.set(Mode::PWM, 0.0f);

  Serial.println("Suiveur de ligne pret");
}

void loop() {
  can.poll();  // indispensable, sinon aucune trame n'est recue

  static uint32_t lastTick = 0;
  static uint32_t lastSeen = 0;
  static uint32_t lastPrint = 0;
  static float error = 0.0f;
  static float previousError = 0.0f;
  static float filteredDerivative = 0.0f;
  static bool everSeen = false;

  const uint32_t now = millis();
  if (now - lastTick < kPeriodMs) return;

  float dt = (now - lastTick) * 0.001f;
  lastTick = now;
  if (dt > 0.05f) dt = 0.05f;  // premiere boucle ou longue pause

  const TrackPosition position = readLine(sensors.reading());

  if (position.onLine) {
    // Derivee filtree : les sauts d'un capteur a l'autre sont bruites.
    const float derivative = (position.error - previousError) / dt;
    filteredDerivative = 0.7f * filteredDerivative + 0.3f * derivative;

    error = position.error;
    previousError = position.error;
    lastSeen = now;
    everSeen = true;
  } else if (!everSeen) {
    drive(0, 0);  // ligne jamais vue depuis le demarrage
    return;
  } else if (now - lastSeen > kLostTimeoutMs) {
    drive(0, 0);  // ligne perdue trop longtemps : on s'arrete
    return;
  } else {
    // Ligne perdue : on braque a fond du cote ou on l'a vue pour la retrouver.
    error = (previousError < 0.0f) ? -1.0f : 1.0f;
    filteredDerivative = 0.0f;
  }

  const float correction =
      clampf(kKp * error + kKd * filteredDerivative, -100.0f, 100.0f);

  const int leftCommand = pwmCommand(kBaseSpeed + correction, kLeftSign);
  const int rightCommand = pwmCommand(kBaseSpeed - correction, kRightSign);
  drive(leftCommand, rightCommand);

  if (kDebug && now - lastPrint >= 200) {
    lastPrint = now;

    const cnfx::line::Reading& r = sensors.reading();
    const uint16_t values[kSensorCount] = {r.ls1, r.ls2, r.ls3, r.ls4, r.ls5,
                                          r.ls6, r.ls7, r.ls8, r.ls9, r.ls10};

    char bar[kSensorCount + 1];
    for (uint8_t i = 0; i < kSensorCount; ++i) {
      bar[i] = values[i] > kBlackThreshold ? '#' : '.';
    }
    bar[kSensorCount] = '\0';

    Serial.printf("%s  err=%+.2f  L=%+4d R=%+4d%s\n", bar, error, leftCommand,
                  rightCommand, position.onLine ? "" : "  (ligne perdue)");
  }
}