
#include <Arduino.h>
#include <U8g2lib.h>
#include <stdio.h>
#include <stdlib.h>

// =====================================================
// HLK-LD2451 + ARDUINO NANO + SSD1309 SPI OLED
// Версия 2.0
//
// OLED:
// CS    -> D10
// DC    -> D9
// RESET -> D8
// MOSI  -> D11
// SCK   -> D13
//
// Радар TX -> Nano RX D0 (115200 бод)
// Зуммер   -> D6 (активный, HIGH = включен)
// Голос    -> D7 (имитация кнопки на GND)
//
// При прошивке отключить TX радара от D0,
// если загрузчик не может загрузить скетч.
// =====================================================

U8G2_SSD1309_128X64_NONAME0_1_4W_HW_SPI
  u8g2(U8G2_R0, 10, 9, 8);

// =====================================================
// 1. ОСНОВНЫЕ НАСТРОЙКИ
// =====================================================

// Угол захвата новой цели, градусы.
const int ANGLE_ENTER_DEG = 2;

// Угол удержания уже захваченной цели.
// Разница между 2 и 4 градусами - гистерезис.
const int ANGLE_EXIT_DEG = 4;

// Максимальная отображаемая дистанция, метры.
const int MAX_DIST_M = 100;

// Максимальная скорость сближения, км/ч.
// Если скорость выше 165 - игнорируем цель полностью.
const int MAX_CLOSING_SPEED_KMH = 165;

// Минимальная скорость сближения для TTC, км/ч.
const int MIN_CLOSING_SPEED_KMH = 3;

// Порог TTC для предупреждения, секунды.
const float WARNING_TTC_SEC = 6.0f;

// Время подтверждения опасности, мс.
const unsigned long TARGET_CONFIRM_MS = 200;

// Максимальный интервал без обновления цели, мс.
const unsigned long TARGET_GAP_RESET_MS = 500;

// Максимальный интервал между достоверными
// измерениями для непрерывного подтверждения TTC.
const unsigned long WARNING_SAMPLE_GAP_MS = 300;

// =====================================================
// 2. ФИЛЬТР ДИСТАНЦИИ
// =====================================================

// Максимальный обычный скачок дистанции, метры.
const int MAX_DISTANCE_JUMP_M = 15;

// Максимальное расхождение двух измерений,
// подтверждающих большой скачок, метры.
const int NEW_DISTANCE_CONFIRM_M = 10;

// Максимальное время подтверждения скачка, мс.
const unsigned long JUMP_CONFIRM_TIMEOUT_MS = 300;

// Сколько удерживать последнюю принятую дистанцию.
const unsigned long DIST_HOLD_TIMEOUT_MS = 500;

// =====================================================
// 3. ЗВУК И ГОЛОС
// =====================================================

const uint8_t BUZZ_PIN = 6;
const uint8_t VOICE_BTN_PIN = 7;

// Продолжительность замыкания кнопки голоса, мс.
const unsigned long VOICE_PRESS_MS = 120;

// Минимальный интервал между голосовыми запусками.
const unsigned long VOICE_COOLDOWN_MS = 1000;

// =====================================================
// 4. ВРЕМЕННЫЕ НАСТРОЙКИ
// =====================================================

// Интервал обновления OLED, мс.
const unsigned long UI_REFRESH_MS = 120;

// Тайм-аут отсутствия пакетов радара, мс.
const unsigned long NO_DATA_TIMEOUT_MS = 2000;

// Через сколько показывать "РАДАР НЕ НАЙДЕН".
const unsigned long NEVER_SEEN_ERROR_MS = 4000;

// Тайм-аут приема неполного UART-пакета.
const unsigned long UART_PACKET_TIMEOUT_MS = 100;

// =====================================================
// 5. КООРДИНАТЫ OLED 128x64
//
// X увеличивается вправо.
// Y увеличивается вниз.
// =====================================================

// Ширина дисплея.
const int SCREEN_W = 128;

// Базовая линия надписи "ПРЕПЯТСТВИЕ".
// Увеличение значения опускает надпись.
const int HEADER_BASE_Y = 12;

// Верхняя координата трапеции.
const int WEDGE_Y = 16;

// Левая координата области трапеции.
const int WEDGE_X = 0;

// Ширина области трапеции.
const int WEDGE_W = 62;

// Высота трапеции до нижнего края дисплея.
const int WEDGE_H = 48;

// Ширина трапеции сверху и снизу.
const int WEDGE_TOP_W = 18;
const int WEDGE_BOTTOM_W = 56;

// Количество секторов.
const int SEGMENTS = 5;

// Левая граница области больших цифр.
const int NUM_X = 65;

// Правая граница области больших цифр.
const int NUM_RIGHT_X = 115;

// Базовая линия больших цифр.
const int NUM_BASE_Y = 55;

// Координаты единицы измерения.
const int UNIT_X = 120;
const int UNIT_BASE_Y = 62;

// =====================================================
// 6. СОСТОЯНИЕ РАДАРА
// =====================================================

int targets = 0;
int angleDeg = 0;
int rawDistM = 0;
int distM = 0;
int speedKmh = 0;
int dir = 0;
int snr = 0;

bool radarSeenEver = false;
bool screenTarget = false;
bool angleLocked = false;

// =====================================================
// 7. СОСТОЯНИЕ ФИЛЬТРА ДИСТАНЦИИ
// =====================================================

int lastGoodDistM = 0;
bool haveGoodDist = false;

int pendingDistM = 0;
bool pendingDist = false;

unsigned long pendingSinceMs = 0;
unsigned long lastAcceptedDistMs = 0;
unsigned long lastTargetMs = 0;

// =====================================================
// 8. СОСТОЯНИЕ ПРЕДУПРЕЖДЕНИЯ
// =====================================================

bool candidateTarget = false;
unsigned long candidateSinceMs = 0;
unsigned long lastWarningSampleMs = 0;

bool wasAlertTarget = false;

// =====================================================
// 9. СОСТОЯНИЕ ГОЛОСА
// =====================================================

bool voicePressActive = false;
bool voiceWasTriggered = false;

unsigned long voicePressEndMs = 0;
unsigned long lastVoiceTriggerMs = 0;

// =====================================================
// 10. ТАЙМЕРЫ
// =====================================================

unsigned long lastFrameMs = 0;
unsigned long lastUiMs = 0;

// =====================================================
// 11. UART ПАРСЕР
// =====================================================

const uint8_t HDR[4] = {
  0xF4, 0xF3, 0xF2, 0xF1
};

enum ParserState {
  FIND_HDR,
  READ_LEN,
  READ_PAYLOAD
};

ParserState parserState = FIND_HDR;

uint8_t hdrIndex = 0;
uint8_t lenIndex = 0;
uint8_t lenBytes[2];

uint16_t payloadLen = 0;
uint8_t payload[16];
uint8_t payloadIndex = 0;

unsigned long lastParserByteMs = 0;

// =====================================================
// СБРОС ФИЛЬТРА ДИСТАНЦИИ
// =====================================================

void resetDistanceFilter() {
  lastGoodDistM = 0;
  haveGoodDist = false;

  pendingDistM = 0;
  pendingDist = false;
  pendingSinceMs = 0;

  lastAcceptedDistMs = 0;
  distM = 0;
}

// =====================================================
// СБРОС ПРЕДУПРЕЖДЕНИЯ
// =====================================================

void resetWarning() {
  candidateTarget = false;
  candidateSinceMs = 0;
  lastWarningSampleMs = 0;

  wasAlertTarget = false;

  digitalWrite(BUZZ_PIN, LOW);
}

// =====================================================
// СБРОС СОПРОВОЖДЕНИЯ
// =====================================================

void resetTargetTracking() {
  resetDistanceFilter();
  resetWarning();

  angleLocked = false;
  screenTarget = false;
  lastTargetMs = 0;
}

// =====================================================
// ГИСТЕРЕЗИС УГЛА
// =====================================================

bool updateAngleLock(int angle) {
  int a = abs(angle);

  if (!angleLocked) {
    if (a <= ANGLE_ENTER_DEG) {
      angleLocked = true;
    }
  } else {
    if (a > ANGLE_EXIT_DEG) {
      angleLocked = false;
    }
  }

  return angleLocked;
}

// =====================================================
// ФИЛЬТР ДИСТАНЦИИ
//
// Возвращает true, если измерение принято.
//
// 38 -> 99 -> 37 : 99 отклоняется.
// 12 -> 88 -> 87 : 87 подтверждает скачок.
// =====================================================

bool updateFilteredDistance(
  int rawDist,
  unsigned long now
) {

  if (rawDist <= 0 || rawDist > MAX_DIST_M) {
    pendingDist = false;
    return false;
  }

  if (!haveGoodDist) {
    lastGoodDistM = rawDist;
    distM = rawDist;

    haveGoodDist = true;
    pendingDist = false;
    lastAcceptedDistMs = now;

    return true;
  }

  int jump = abs(rawDist - lastGoodDistM);

  if (jump <= MAX_DISTANCE_JUMP_M) {
    lastGoodDistM = rawDist;
    distM = rawDist;

    pendingDist = false;
    lastAcceptedDistMs = now;

    return true;
  }

  if (!pendingDist) {
    pendingDistM = rawDist;
    pendingSinceMs = now;
    pendingDist = true;

    distM = lastGoodDistM;
    return false;
  }

  if (now - pendingSinceMs >
      JUMP_CONFIRM_TIMEOUT_MS) {

    pendingDistM = rawDist;
    pendingSinceMs = now;

    distM = lastGoodDistM;
    return false;
  }

  if (abs(rawDist - pendingDistM) <=
      NEW_DISTANCE_CONFIRM_M) {

    lastGoodDistM = rawDist;
    distM = rawDist;

    pendingDist = false;
    lastAcceptedDistMs = now;

    return true;
  }

  pendingDistM = rawDist;
  pendingSinceMs = now;

  distM = lastGoodDistM;
  return false;
}

// =====================================================
// ГОЛОСОВОЙ ИНФОРМАТОР
// =====================================================

void voiceButtonRelease() {
  pinMode(VOICE_BTN_PIN, INPUT);
  voicePressActive = false;
}

void voiceButtonPressStart() {
  if (voicePressActive) return;

  digitalWrite(VOICE_BTN_PIN, LOW);
  pinMode(VOICE_BTN_PIN, OUTPUT);

  voicePressActive = true;
  voicePressEndMs = millis() + VOICE_PRESS_MS;
}

void serviceVoiceButton() {
  if (voicePressActive &&
      (long)(millis() - voicePressEndMs) >= 0) {

    voiceButtonRelease();
  }
}

// =====================================================
// МИГАНИЕ СЕКТОРОВ
// =====================================================

unsigned long blinkPeriodByDistance(int d) {
  if (d > 0 && d < 10) return 140;
  if (d > 0 && d < 20) return 320;

  return 0;
}

// =====================================================
// КОЛИЧЕСТВО ЗАПОЛНЕННЫХ СЕКТОРОВ
// =====================================================

uint8_t segmentsByDistance(int d) {
  if (d >= 60) return 2;
  if (d >= 40) return 3;
  if (d >= 20) return 4;

  return 5;
}

// =====================================================
// ГЕОМЕТРИЯ ТРАПЕЦИИ
// =====================================================

void wedgeBoundsAtY(
  int y,
  int &xLeft,
  int &xRight
) {

  const int cx = WEDGE_X + WEDGE_W / 2;

  const int yTop = WEDGE_Y;

  int dy = constrain(
    y - yTop,
    0,
    WEDGE_H - 1
  );

  int width = WEDGE_TOP_W +
    (long)(WEDGE_BOTTOM_W - WEDGE_TOP_W) *
    dy / (WEDGE_H - 1);

  xLeft = cx - width / 2;
  xRight = cx + width / 2;
}

// =====================================================
// ОТРИСОВКА ТРАПЕЦИИ
// =====================================================

void drawWedge(
  uint8_t filledCount,
  bool blinkVisible,
  uint8_t blinkCount
) {

  const int yTop = WEDGE_Y;
  const int yBottom = WEDGE_Y + WEDGE_H - 1;

  // Сначала заливка секторов.
  for (int segment = 0;
       segment < SEGMENTS;
       segment++) {

    int fromBottom = SEGMENTS - 1 - segment;

    if (fromBottom >= filledCount) {
      continue;
    }

    bool blinking = (fromBottom < blinkCount);

    if (blinking && !blinkVisible) {
      continue;
    }

    int y0 = yTop +
      (long)WEDGE_H * segment / SEGMENTS;

    int y1 = yTop +
      (long)WEDGE_H * (segment + 1) / SEGMENTS - 1;

    for (int y = y0 + 1; y <= y1; y++) {

      int xL, xR;
      wedgeBoundsAtY(y, xL, xR);

      if (xR - xL > 2) {
        u8g2.drawLine(
          xL + 1, y,
          xR - 1, y
        );
      }
    }
  }

  // Контур.
  int topL, topR;
  int bottomL, bottomR;

  wedgeBoundsAtY(yTop, topL, topR);
  wedgeBoundsAtY(yBottom, bottomL, bottomR);

  u8g2.drawLine(topL, yTop, topR, yTop);

  u8g2.drawLine(
    topL, yTop,
    bottomL, yBottom
  );

  u8g2.drawLine(
    topR, yTop,
    bottomR, yBottom
  );

  u8g2.drawLine(
    bottomL, yBottom,
    bottomR, yBottom
  );

  // Разделители секторов.
  for (int i = 1; i < SEGMENTS; i++) {

    int y = yTop +
      (long)WEDGE_H * i / SEGMENTS;

    int xL, xR;
    wedgeBoundsAtY(y, xL, xR);

    u8g2.drawLine(xL, y, xR, y);
  }
}

// =====================================================
// ЗАГОЛОВОК "ПРЕПЯТСТВИЕ"
// =====================================================

void drawHeader() {
  const char* title = "ПРЕПЯТСТВИЕ";

  u8g2.setFont(u8g2_font_6x13_t_cyrillic);

  int textWidth = u8g2.getUTF8Width(title);
  int x = (SCREEN_W - textWidth) / 2;

  if (x < 0) x = 0;

  u8g2.drawUTF8(x, HEADER_BASE_Y, title);
}

// =====================================================
// КРУПНАЯ ДИСТАНЦИЯ
// =====================================================

void drawBigDistance(bool hasTarget) {
  char numberText[5];

  if (hasTarget) {
    int d = constrain(distM, 0, MAX_DIST_M);

    snprintf(
      numberText,
      sizeof(numberText),
      "%d",
      d
    );
  } else {
    snprintf(
      numberText,
      sizeof(numberText),
      "--"
    );
  }

  int availableWidth = NUM_RIGHT_X - NUM_X;

  u8g2.setFont(u8g2_font_logisoso32_tn);
  int textWidth = u8g2.getStrWidth(numberText);

  if (textWidth > availableWidth) {
    u8g2.setFont(u8g2_font_logisoso24_tn);
    textWidth = u8g2.getStrWidth(numberText);
  }

  int x = NUM_X +
    (availableWidth - textWidth) / 2;

  if (x < NUM_X) x = NUM_X;

  u8g2.drawStr(x, NUM_BASE_Y, numberText);

  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(UNIT_X, UNIT_BASE_Y, "m");
}

// =====================================================
// ОСНОВНОЙ ЭКРАН
// =====================================================

void drawMainScreen(bool hasTarget) {
  unsigned long frameNow = millis();

  uint8_t filledCount = 0;
  uint8_t blinkCount = 0;
  bool blinkVisible = true;

  if (hasTarget) {
    filledCount = segmentsByDistance(distM);

    unsigned long period =
      blinkPeriodByDistance(distM);

    if (distM > 0 && distM < 20) {
      blinkCount = 2;
    }

    if (period > 0) {
      blinkVisible =
        ((frameNow / period) % 2) == 0;
    }
  }

  u8g2.firstPage();

  do {
    if (hasTarget) {
      drawHeader();
    }

    drawWedge(
      filledCount,
      blinkVisible,
      blinkCount
    );

    drawBigDistance(hasTarget);

  } while (u8g2.nextPage());
}

// =====================================================
// ЭКРАН ЗАПУСКА
// =====================================================

void drawStarting() {
  u8g2.firstPage();

  do {
    u8g2.setFont(u8g2_font_cu12_t_cyrillic);

    u8g2.drawUTF8(0, 23, "ЗАПУСК...");
    u8g2.drawUTF8(0, 50, "Ожидание радара");

  } while (u8g2.nextPage());
}

// =====================================================
// РАДАР НЕ НАЙДЕН
// =====================================================

void drawErrorNeverSeen() {
  u8g2.firstPage();

  do {
    u8g2.setFont(u8g2_font_cu12_t_cyrillic);

    u8g2.drawUTF8(39, 24, "РАДАР");
    u8g2.drawUTF8(18, 43, "НЕ НАЙДЕН");
    u8g2.drawUTF8(14, 61, "< нет данных >");

  } while (u8g2.nextPage());
}

// =====================================================
// ОБРАБОТКА ПАКЕТА РАДАРА
// =====================================================

void decodePayload(const uint8_t* p, uint16_t n) {
  if (n < 7) return;

  unsigned long now = millis();

  targets = p[0];
  angleDeg = (int)p[2] - 128;
  rawDistM = p[3];
  dir = p[4];
  speedKmh = p[5];
  snr = p[6];

  // Предполагаемая интерпретация направления:
  // dir == 0 - удаление;
  // иначе - сближение.
  //
  // Нужно проверить на реальном радаре.
  if (dir == 0) {
    speedKmh = -abs(speedKmh);
  } else {
    speedKmh = abs(speedKmh);
  }

  radarSeenEver = true;
  lastFrameMs = now;

  // Нет целей.
  if (targets == 0) {
    resetTargetTracking();
    return;
  }

  // Слишком большой перерыв.
  if (angleLocked &&
      now - lastTargetMs >
      TARGET_GAP_RESET_MS) {

    resetTargetTracking();
  }

  // Проверка угла.
  if (!updateAngleLock(angleDeg)) {
    resetTargetTracking();
    return;
  }

  // Фильтр максимальной скорости сближения.
  if (speedKmh > MAX_CLOSING_SPEED_KMH) {
    resetTargetTracking();
    return;
  }

  lastTargetMs = now;

  // Фильтр дистанции.
  bool acceptedDistance =
    updateFilteredDistance(rawDistM, now);

  // Проверка устаревшей дистанции.
  if (haveGoodDist &&
      now - lastAcceptedDistMs >
      DIST_HOLD_TIMEOUT_MS) {

    resetDistanceFilter();
    resetWarning();

    screenTarget = false;
    return;
  }

  bool distanceValid =
    haveGoodDist &&
    distM > 0 &&
    distM <= MAX_DIST_M;

  screenTarget = distanceValid;

  // TTC только по свежему измерению.
  bool warningCandidate = false;

  if (acceptedDistance && distanceValid) {

    float closingSpeedKmh =
      speedKmh > 0 ? (float)speedKmh : 0.0f;

    if (closingSpeedKmh >= MIN_CLOSING_SPEED_KMH &&
        closingSpeedKmh <= MAX_CLOSING_SPEED_KMH) {

      float closingSpeedMs =
        closingSpeedKmh / 3.6f;

      float ttcSec =
        (float)distM / closingSpeedMs;

      warningCandidate =
        (ttcSec <= WARNING_TTC_SEC);
    }
  }

  // Подтверждение опасности.
  if (warningCandidate) {

    if (!candidateTarget ||
        now - lastWarningSampleMs >
        WARNING_SAMPLE_GAP_MS) {

      candidateTarget = true;
      candidateSinceMs = now;
    }

    lastWarningSampleMs = now;

  } else if (acceptedDistance) {

    // Достоверное безопасное измерение
    // сбрасывает подтверждение опасности.
    candidateTarget = false;
    candidateSinceMs = 0;
    lastWarningSampleMs = 0;
  }

  // Если давно не было подтверждения опасности,
  // выключаем предупреждение.
  if (candidateTarget &&
      now - lastWarningSampleMs >
      WARNING_SAMPLE_GAP_MS) {

    candidateTarget = false;
  }

  bool hasAlertTarget =
    candidateTarget &&
    (now - candidateSinceMs >= TARGET_CONFIRM_MS);

  // Зуммер.
  digitalWrite(
    BUZZ_PIN,
    hasAlertTarget ? HIGH : LOW
  );

  // Голосовой информатор.
  if (hasAlertTarget && !wasAlertTarget) {

    bool cooldownOk =
      !voiceWasTriggered ||
      now - lastVoiceTriggerMs >=
      VOICE_COOLDOWN_MS;

    if (cooldownOk && !voicePressActive) {

      voiceButtonPressStart();

      lastVoiceTriggerMs = now;
      voiceWasTriggered = true;
    }
  }

  wasAlertTarget = hasAlertTarget;
}

// =====================================================
// СБРОС UART ПАРСЕРА
// =====================================================

void resetParser() {
  parserState = FIND_HDR;

  hdrIndex = 0;
  lenIndex = 0;

  payloadLen = 0;
  payloadIndex = 0;
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  pinMode(BUZZ_PIN, OUTPUT);
  digitalWrite(BUZZ_PIN, LOW);

  digitalWrite(VOICE_BTN_PIN, LOW);
  voiceButtonRelease();

  u8g2.begin();
  u8g2.enableUTF8Print();

  drawStarting();

  Serial.begin(115200);

  lastFrameMs = millis();
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  serviceVoiceButton();

  // Тайм-аут неполного UART-пакета.
  if (parserState != FIND_HDR &&
      millis() - lastParserByteMs >
      UART_PACKET_TIMEOUT_MS) {

    resetParser();
  }

  // Прием UART.
  while (Serial.available()) {

    uint8_t b = Serial.read();
    lastParserByteMs = millis();

    switch (parserState) {

      case FIND_HDR:

        if (b == HDR[hdrIndex]) {

          hdrIndex++;

          if (hdrIndex == 4) {
            hdrIndex = 0;
            lenIndex = 0;

            parserState = READ_LEN;
          }

        } else {
          hdrIndex = (b == HDR[0]) ? 1 : 0;
        }

        break;

      case READ_LEN:

        lenBytes[lenIndex++] = b;

        if (lenIndex == 2) {

          payloadLen =
            (uint16_t)lenBytes[0] |
            ((uint16_t)lenBytes[1] << 8);

          if (payloadLen < 7 ||
              payloadLen > sizeof(payload)) {

            resetParser();

          } else {
            payloadIndex = 0;
            parserState = READ_PAYLOAD;
          }
        }

        break;

      case READ_PAYLOAD:

        payload[payloadIndex++] = b;

        if (payloadIndex >= payloadLen) {

          decodePayload(payload, payloadLen);
          resetParser();
        }

        break;
    }
  }

  unsigned long now = millis();

  // Радар еще ни разу не обнаружен.
  if (!radarSeenEver) {

    if (now >= NEVER_SEEN_ERROR_MS &&
        now - lastUiMs >= 500) {

      lastUiMs = now;
      drawErrorNeverSeen();
    }

    return;
  }

  // Потеря сопровождения.
  if (angleLocked &&
      now - lastTargetMs >
      TARGET_GAP_RESET_MS) {

    resetTargetTracking();
  }

  // Пропали пакеты радара.
  if (now - lastFrameMs >
      NO_DATA_TIMEOUT_MS) {

    resetTargetTracking();
  }

  // Тайм-аут подтверждения опасности.
  if (candidateTarget &&
      now - lastWarningSampleMs >
      WARNING_SAMPLE_GAP_MS) {

    resetWarning();
  }

  // Обновление OLED.
  if (now - lastUiMs >= UI_REFRESH_MS) {

    lastUiMs = now;
    drawMainScreen(screenTarget);
  }
}
