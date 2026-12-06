#include <Arduino.h>

constexpr uint8_t RELAY_PIN = 17;
constexpr uint8_t CONTACT_PIN = 16;
constexpr uint8_t MEASUREMENTS = 10;
constexpr uint32_t DEBOUNCE_US = 20000;
constexpr uint32_t TIMEOUT_MS = 3000;

volatile uint32_t edgeCount = 0;
volatile uint32_t firstEdgeUs = 0;
volatile uint32_t lastEdgeUs = 0;

void IRAM_ATTR contactChanged() {
    uint32_t edgeTime = micros();
    if (edgeCount == 0) firstEdgeUs = edgeTime;
    lastEdgeUs = edgeTime;
    ++edgeCount;
}

bool measureRelay(bool turnOn, uint32_t &latencyUs) {
    noInterrupts();
    edgeCount = 0;
    firstEdgeUs = 0;
    lastEdgeUs = 0;
    interrupts();

    uint32_t commandTimeUs = micros();
    digitalWrite(RELAY_PIN, turnOn ? HIGH : LOW);
    uint32_t startMs = millis();
    uint8_t expectedLevel = turnOn ? LOW : HIGH;

    while (millis() - startMs < TIMEOUT_MS) {
        uint32_t edges;
        uint32_t first;
        uint32_t last;
        noInterrupts();
        edges = edgeCount;
        first = firstEdgeUs;
        last = lastEdgeUs;
        interrupts();

        if (edges > 0 && static_cast<uint32_t>(micros() - last) >= DEBOUNCE_US &&
            digitalRead(CONTACT_PIN) == expectedLevel) {
            latencyUs = first - commandTimeUs;
            return true;
        }
        delay(1);
    }

    Serial.printf("Тайм-аут: GPIO%u зараз %s, фронтів: %lu\n", CONTACT_PIN,
                  digitalRead(CONTACT_PIN) == HIGH ? "HIGH" : "LOW",
                  static_cast<unsigned long>(edgeCount));
    return false;
}

void setup() {
    Serial.begin(115200);
    pinMode(RELAY_PIN, OUTPUT);
    pinMode(CONTACT_PIN, INPUT_PULLUP);
    digitalWrite(RELAY_PIN, LOW);
    attachInterrupt(digitalPinToInterrupt(CONTACT_PIN), contactChanged, CHANGE);

    Serial.println("Вимірювання затримки реле: 10 увімкнень і 10 вимкнень");
    Serial.println("Підключіть COM до GND, NO до GPIO16.");
}

void loop() {
    static bool finished = false;
    if (finished) return;

    if (digitalRead(CONTACT_PIN) != HIGH) {
        Serial.println("Помилка: початковий контакт має бути розімкнений (GPIO16 = HIGH).");
        finished = true;
        return;
    }

    uint64_t onTotalUs = 0;
    uint64_t offTotalUs = 0;
    uint8_t onCount = 0;
    uint8_t offCount = 0;

    for (uint8_t i = 1; i <= MEASUREMENTS; ++i) {
        uint32_t latencyUs;
        if (!measureRelay(true, latencyUs)) break;
        ++onCount;
        onTotalUs += latencyUs;
        Serial.printf("Увімкнення %u: %lu мкс (%.3f мс)\n", i,
                      static_cast<unsigned long>(latencyUs), latencyUs / 1000.0);
        delay(500);

        if (!measureRelay(false, latencyUs)) break;
        ++offCount;
        offTotalUs += latencyUs;
        Serial.printf("Вимкнення %u: %lu мкс (%.3f мс)\n", i,
                      static_cast<unsigned long>(latencyUs), latencyUs / 1000.0);
        delay(500);
    }

    if (onCount > 0 && offCount > 0) {
        Serial.printf("Середній час увімкнення: %.3f мс (%u вимірювань)\n",
                      (onTotalUs / 1000.0) / onCount, onCount);
        Serial.printf("Середній час вимкнення: %.3f мс (%u вимірювань)\n",
                      (offTotalUs / 1000.0) / offCount, offCount);
    }
    if (onCount < MEASUREMENTS || offCount < MEASUREMENTS) {
        Serial.printf("Завершено частково: увімкнення %u/%u, вимкнення %u/%u.\n",
                      onCount, MEASUREMENTS, offCount, MEASUREMENTS);
    }
    finished = true;
}
