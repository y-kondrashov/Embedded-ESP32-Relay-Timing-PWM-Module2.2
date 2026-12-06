#include <Arduino.h>

constexpr uint8_t LDR_PIN = 2;
constexpr uint8_t RELAY_PIN = 17;
constexpr uint8_t CONTACT_PIN = 16;

// Пороги освітленості: підлаштуй під свої вимірювання.
constexpr uint16_t THRESHOLD_DARK = 1800;
constexpr uint16_t THRESHOLD_LIGHT = 2200;

// Кількість вимірювань для ковзного середнього.
constexpr uint8_t FILTER_SIZE = 8;

// Інтервали часу.
constexpr uint32_t ADC_INTERVAL_MS = 20;
constexpr uint32_t PRINT_INTERVAL_MS = 500;
constexpr uint32_t CONFIRM_TIME_MS = 500;
constexpr uint32_t CONTACT_DEBOUNCE_US = 20000;
constexpr uint8_t REQUIRED_MEASUREMENTS = 10;

static_assert(
    FILTER_SIZE > 0,
    "FILTER_SIZE must be greater than zero"
);

static_assert(
    THRESHOLD_DARK < THRESHOLD_LIGHT,
    "THRESHOLD_DARK must be less than THRESHOLD_LIGHT"
);

// Дані для усереднення.
uint16_t readings[FILTER_SIZE] = {};
uint32_t sum = 0;
uint8_t readingIndex = 0;
uint8_t readingCount = 0;

// Останні покази датчика.
uint16_t rawValue = 0;
uint16_t filteredValue = 0;

// Стан реле та очікування перемикання.
bool relayOn = false;
bool switchPending = false;

// Мітки часу.
uint32_t lastAdcTime = 0;
uint32_t lastPrintTime = 0;
uint32_t pendingSince = 0;

// Дані переривання сухого контакту.
volatile uint32_t contactEdgeUs = 0;
volatile uint32_t contactFirstEdgeUs = 0;
volatile uint32_t contactEdgeCount = 0;

bool timingRelay = false;
uint32_t relayCommandUs = 0;
uint32_t processedEdgeCount = 0;
uint32_t lastProcessedEdgeUs = 0;
uint8_t onMeasurements = 0;
uint8_t offMeasurements = 0;
uint64_t onTimeTotalUs = 0;
uint64_t offTimeTotalUs = 0;

void IRAM_ATTR contactChanged() {
    const uint32_t edgeTime = micros();
    if (contactEdgeCount == 0) {
        contactFirstEdgeUs = edgeTime;
    }
    contactEdgeUs = edgeTime;
    ++contactEdgeCount;
}

void printAverage() {
    Serial.printf("Середній час увімкнення: %.3f мс (%u/%u)\n",
                  onMeasurements ? (onTimeTotalUs / 1000.0) / onMeasurements : 0.0,
                  onMeasurements, REQUIRED_MEASUREMENTS);
    Serial.printf("Середній час вимкнення: %.3f мс (%u/%u)\n",
                  offMeasurements ? (offTimeTotalUs / 1000.0) / offMeasurements : 0.0,
                  offMeasurements, REQUIRED_MEASUREMENTS);
}

void setRelay(bool turnOn) {
    noInterrupts();
    contactEdgeCount = 0;
    contactFirstEdgeUs = 0;
    contactEdgeUs = 0;
    interrupts();
    processedEdgeCount = 0;

    relayCommandUs = micros();
    timingRelay = true;
    digitalWrite(RELAY_PIN, turnOn ? HIGH : LOW);
}

void checkContactMeasurement() {
    uint32_t edgeCount;
    uint32_t firstEdgeUs;
    uint32_t lastEdgeUs;
    noInterrupts();
    edgeCount = contactEdgeCount;
    firstEdgeUs = contactFirstEdgeUs;
    lastEdgeUs = contactEdgeUs;
    interrupts();

    if (!timingRelay || edgeCount == 0 || edgeCount == processedEdgeCount ||
        static_cast<uint32_t>(micros() - lastEdgeUs) < CONTACT_DEBOUNCE_US ||
        digitalRead(CONTACT_PIN) != (relayOn ? LOW : HIGH)) {
        return;
    }

    // Фронти контакту в межах вікна брязкоту ігноруються, але часом
    // спрацювання вважаємо перший фронт після команди реле.
    const uint32_t latencyUs = firstEdgeUs - relayCommandUs;
    processedEdgeCount = edgeCount;
    timingRelay = false;

    if (relayOn) {
        ++onMeasurements;
        onTimeTotalUs += latencyUs;
        Serial.printf("Увімкнення %u: %lu мкс (%.3f мс)\n", onMeasurements,
                      static_cast<unsigned long>(latencyUs), latencyUs / 1000.0);
    } else {
        ++offMeasurements;
        offTimeTotalUs += latencyUs;
        Serial.printf("Вимкнення %u: %lu мкс (%.3f мс)\n", offMeasurements,
                      static_cast<unsigned long>(latencyUs), latencyUs / 1000.0);
    }
    if (onMeasurements == REQUIRED_MEASUREMENTS && offMeasurements == REQUIRED_MEASUREMENTS) {
        printAverage();
    }
}

// Обчислення середнього останніх FILTER_SIZE вимірювань.
uint16_t filterADC(uint16_t value) {
    // Віднімаємо найстаріше значення.
    sum -= readings[readingIndex];

    // Записуємо нове значення та додаємо його до суми.
    readings[readingIndex] = value;
    sum += value;

    // Перехід до наступної комірки по колу: 0...7, потім 0.
    readingIndex = (readingIndex + 1) % FILTER_SIZE;

    // Під час заповнення враховуємо лише отримані вимірювання.
    if (readingCount < FILTER_SIZE) {
        ++readingCount;
    }

    return static_cast<uint16_t>(sum / readingCount);
}

// Гістерезис із підтвердженням зміни освітлення.
void updateRelay(uint16_t value, uint32_t now) {
    bool requestedState = relayOn;

    if (value < THRESHOLD_DARK) {
        requestedState = true;
    }
    else if (value > THRESHOLD_LIGHT) {
        requestedState = false;
    }

    // Якщо зміна не потрібна або покази між порогами,
    // скасовуємо очікування та зберігаємо стан реле.
    if (requestedState == relayOn) {
        switchPending = false;
        return;
    }

    // Умова перемикання виникла: починаємо відлік.
    if (!switchPending) {
        switchPending = true;
        pendingSince = now;
        return;
    }

    // Перемикаємо реле, якщо умова тримається 500 мс.
    if (now - pendingSince >= CONFIRM_TIME_MS) {
        relayOn = requestedState;

        // Для нашої схеми через BC547B:
        // HIGH відкриває транзистор, IN реле стає LOW.
        setRelay(relayOn);

        switchPending = false;
    }
}

void setup() {
    Serial.begin(115200);

    pinMode(LDR_PIN, INPUT);
    pinMode(RELAY_PIN, OUTPUT);
    pinMode(CONTACT_PIN, INPUT_PULLUP);

    // Початковий стан: реле вимкнене.
    digitalWrite(RELAY_PIN, LOW);
    attachInterrupt(digitalPinToInterrupt(CONTACT_PIN), contactChanged, CHANGE);

    // 12-бітний ADC: значення від 0 до 4095.
    analogReadResolution(12);
    analogSetPinAttenuation(LDR_PIN, ADC_11db);
}

void loop() {
    checkContactMeasurement();
    const uint32_t now = millis();

    // Зчитування датчика та керування реле кожні 20 мс.
    if (now - lastAdcTime >= ADC_INTERVAL_MS) {
        lastAdcTime = now;

        rawValue = analogRead(LDR_PIN);
        filteredValue = filterADC(rawValue);

        updateRelay(filteredValue, now);
    }

    // Виведення інформації кожні 500 мс.
    if (now - lastPrintTime >= PRINT_INTERVAL_MS) {
        lastPrintTime = now;

        Serial.printf("ADC raw: %u | ADC avg: %u | Relay: %s | Pending: %s\n",
                      rawValue, filteredValue, relayOn ? "ON" : "OFF",
                      switchPending ? "YES" : "NO");
    }
}