// Осциллограф-минимум для ATtiny13 / ATtiny13A (MicroCore, 1 КБ Flash / 64 Б RAM)
// Фикс "уезжает в линию": сдвиг кадра без разрыва формы + опция честного roll-режима.

#include <avr/io.h>      // Регистры ввода-вывода, АЦП и таймера AVR
#include <util/delay.h>  // Программные задержки (_delay_us / _delay_ms)

static const uint8_t OLED_ADDR    = 0x3C;  // 7-битный I2C-адрес дисплея SSD1306
static const uint8_t SDA_PIN      = PB0;   // Линия данных программного I2C (SDA)
static const uint8_t PWM_PIN      = PB1;   // Выход тестового ШИМ (Timer0, OC0B)
static const uint8_t SCL_PIN      = PB2;   // Линия тактирования программного I2C (SCL)
static const uint8_t ADC_MUX      = 2;     // Канал АЦП: ADC2 = PB4 (вход сигнала)

static const uint8_t N_PTS        = 32;    // Число отсчётов в буфере (32 * 4 px = 128 px)
static const uint8_t PWM_DUTY     = 128;   // Скважность тестового ШИМ (~50%, OCR0B)
static const bool    FLIP_X       = true;  // Горизонтальный разворот развёртки SSD1306
static const bool    FLIP_Y       = true;  // Вертикальный разворот строк SSD1306

// 0 = целый кадр (меандр не рвётся и не уходит в линию, фаза меняется от кадра к кадру)
// 1 = сдвиг окна с сохранением хвоста (медленный "проезд" без полного стирания)
static const uint8_t SCROLL_MODE  = 0;
static const bool    LERP_Y       = false; // Для меандра лучше false (чёткие полки)

static uint8_t samples[N_PTS];               // Буфер захваченных отсчётов (вмещается в 64 Б SRAM)

// ================= ПРОГРАММНЫЙ I2C =================
static inline void sdaLow()  { DDRB |=  (1 << SDA_PIN); }  // Притянуть SDA к GND (выход 0)
static inline void sdaHigh() { DDRB &= ~(1 << SDA_PIN); }  // Отпустить SDA (open-drain / подтяжка)
static inline void sclLow()  { DDRB |=  (1 << SCL_PIN); }  // Притянуть SCL к GND (выход 0)
static inline void sclHigh() { DDRB &= ~(1 << SCL_PIN); }  // Отпустить SCL (open-drain / подтяжка)
static inline void i2cDelay() { _delay_us(2); }             // Полупериод программного такта I2C

static void i2cStart() {
  sdaHigh(); sclHigh(); i2cDelay(); // Исходное состояние шины перед стартом
  sdaLow();  i2cDelay();             // Фронт SDA при высоком SCL — условие START
  sclLow();  i2cDelay();             // Захват тактовой линии для передачи байта
}

static void i2cStop() {
  sdaLow();  sclLow();  i2cDelay(); // Подготовка линии данных к останову
  sclHigh(); i2cDelay();             // Подъём SCL перед условием STOP
  sdaHigh(); i2cDelay();             // Фронт SDA при высоком SCL — условие STOP
}

static void i2cWrite(uint8_t b) {
  for (uint8_t m = 0x80; m; m >>= 1) {       // Передаём бит за битом от старшего (MSB)
    if (b & m) sdaHigh(); else sdaLow();   // Выставляем уровень текущего бита
    i2cDelay();
    sclHigh(); i2cDelay();                 // Строб SCL — ведомый читает бит
    sclLow();  i2cDelay();
  }
  sdaHigh(); i2cDelay();                   // Освобождаем линию под ACK/NACK от дисплея
  sclHigh(); i2cDelay();                   // Такт подтверждения (ACK игнорируется)
  sclLow();  i2cDelay();
}

static void oledBeginCmd() {
  i2cStart();
  i2cWrite(OLED_ADDR << 1);                // Адрес SSD1306 + бит записи (R/W = 0)
  i2cWrite(0x00);                          // Control byte: последующие байты — команды
}

static void oledBeginData() {
  i2cStart();
  i2cWrite(OLED_ADDR << 1);                // Адрес SSD1306 + бит записи (R/W = 0)
  i2cWrite(0x40);                          // Control byte: последующие байты — пиксельные данные
}

// ================= SSD1306 =================
static void oledInit() {
  // Последовательность команд инициализации панели 128x32 и горизонтального режима
  static const uint8_t initTab[] = {
    0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0x20, 0x00,
    FLIP_X ? 0xA1 : 0xA0,
    FLIP_Y ? 0xC8 : 0xC0,
    0xDA, 0x02, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40,
    0xA4, 0xA6, 0xAF
  };
  oledBeginCmd();
  for (uint8_t i = 0; i < sizeof(initTab); i++) i2cWrite(initTab[i]);
  i2cStop();
}

// ================= АЦП И ШИМ =================
static void adcInit() {
  ADMUX  = (1 << ADLAR) | (ADC_MUX & 0x03); // Выравнивание влево (8 бит в ADCH), выбор канала
  ADCSRA = (1 << ADEN) | (1 << ADPS2);      // Включение АЦП, предделитель тактирования 16
}

static inline uint8_t adcRead8() {
  ADCSRA |= (1 << ADSC);            // Запуск единичного преобразования
  while (ADCSRA & (1 << ADSC)) {}   // Ожидание окончания измерения
  return ADCH;                      // Возврат старших 8 бит результата (0..255)
}

static void pwmInit() {
  DDRB |= (1 << PWM_PIN);                           // Настройка вывода ШИМ как выхода
  TCCR0A = (1 << COM0B1) | (1 << WGM01) | (1 << WGM00); // Fast PWM, неинверсный выход OC0B
  TCCR0B = (1 << CS01); // Делитель 8 — меандр ниже и заметнее на 32 точках
  OCR0B  = PWM_DUTY;                                // Задание длительности импульса
}

// ================= ЗАХВАТ =================
static void captureWave() {
  if (SCROLL_MODE == 0) {
    // Целый кадр подряд — форма меандра сохраняется
    for (uint8_t i = 0; i < N_PTS; i++) {
      samples[i] = adcRead8();
    }
  } else {
    // Сдвигаем буфер влево на 4 точки и добираем только правый край
    for (uint8_t i = 0; i < N_PTS - 4; i++) {
      samples[i] = samples[i + 4];
    }
    for (uint8_t i = N_PTS - 4; i < N_PTS; i++) {
      samples[i] = adcRead8();
    }
  }
}

static inline uint8_t sampleToY(uint8_t s) {
  return 29 - (uint8_t)(((uint16_t)s * 28) / 255); // Перевод уровня 0..255 в координату Y (29..1)
}

// ================= ОТРИСОВКА =================
static void drawWave() {
  for (uint8_t page = 0; page < 4; page++) { // Проход по 4 страницам SSD1306 (32 строки / 8)
    oledBeginCmd();
    i2cWrite(0x21); i2cWrite(0);    i2cWrite(127);  // Окно столбцов: 0..127
    i2cWrite(0x22); i2cWrite(page); i2cWrite(page); // Окно текущей страницы: page..page
    i2cStop();

    oledBeginData();

    for (uint8_t x = 0; x < 128; x++) { // Формирование байта вертикального столбца для X
      uint8_t col = 0;

      if (page == 3) col |= 0x80; // Нижняя ось y=31
      if (x == 0)    col |= 0xFF; // Левая ось x=0

      if (x == 1 || x == 2) {     // Засечки шкалы у левой границы
        if (page == 0) col |= 0x01;
        if (page == 1) col |= 0x80;
        if (page == 3) col |= 0x80;
      }

      if (x >= 4) { // Область графика правее шкалы
        if (((x - 4) % 24) == 0 && page == 3) col |= 0xC0; // Горизонтальные засечки по нижней оси

        uint8_t relX = x - 4;        // Координата внутри области осциллограммы
        uint8_t idx  = relX >> 2;     // Индекс отсчёта (каждые 4 пикселя по X)
        uint8_t frac = relX & 0x03;   // Позиция внутри 4-пиксельного шага (0..3)
        if (idx >= N_PTS) idx = N_PTS - 1;

        uint8_t s0 = samples[idx];
        uint8_t y  = sampleToY(s0);

        if (LERP_Y && idx + 1 < N_PTS) { // Опциональная линейная интерполяция по Y
          int16_t diff = (int16_t)samples[idx + 1] - (int16_t)s0;
          y = sampleToY((uint8_t)((int16_t)s0 + ((diff * (int16_t)frac) >> 2)));
        }

        uint8_t y0 = y, y1 = y;
        if (idx > 0 && frac == 0) { // Соединение с предыдущим отсчётом на границе блока
          uint8_t py = sampleToY(samples[idx - 1]);
          if (py < y0) y0 = py;
          if (py > y1) y1 = py;
        }

        uint8_t pMin = page * 8; // Верхняя граница текущей страницы в пикселях
        uint8_t pMax = pMin + 7; // Нижняя граница текущей страницы в пикселях
        if (y1 >= pMin && y0 <= pMax) { // Отсечение и установка битов текущего байта
          uint8_t lo = (y0 > pMin) ? (y0 - pMin) : 0;
          uint8_t hi = (y1 < pMax) ? (y1 - pMin) : 7;
          for (uint8_t b = lo; b <= hi; b++) col |= (uint8_t)(1 << b);
        }
      }

      i2cWrite(col); // Отправка сформированного столбца в GDDRAM экрана
    }
    i2cStop();
  }
}

int main() {
  PORTB &= ~((1 << SDA_PIN) | (1 << SCL_PIN)); // Нулевые выходы для режима open-drain
  sdaHigh(); // Начальное отпускание SDA
  sclHigh(); // Начальное отпускание SCL

  adcInit();  // Инициализация АЦП
  oledInit(); // Инициализация SSD1306
  pwmInit();  // Запуск тестового ШИМ

  while (1) {
    captureWave(); // Сбор выборки
    drawWave();    // Постраничная отрисовка кадра
    _delay_ms(30); // Пауза между кадрами
  }
}
