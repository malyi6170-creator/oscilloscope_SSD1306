#include <Wire.h>

// ================= НАСТРОЙКИ ЖЕЛЕЗА И ЭКРАНА =================
static const uint8_t OLED_ADDR = 0x3C; // I2C-адрес контроллера SSD1306 (обычно 0x3C или 0x3D)
static const uint8_t WIDTH     = 128;  // Ширина матрицы в пикселях (128x32)
static const uint8_t PAGES     = 4;    // Число страниц памяти (4 * 8 строк = 32 px по вертикали)
static const uint8_t WAVE_X0   = 4;    // Первый столбец графика после левой оси и засечек (4..127)
static const uint8_t ADC_PIN   = 0;    // Номер аналогового канала АЦП (A0 = ADC0), диапазон 0..5 В

// ================= ТЕСТОВЫЙ ГЕНЕРАТОР ШИМ =================
static const uint8_t PWM_PIN   = 3;    // Вывод аппаратного ШИМ (D3, Timer2, ~490 Гц) -> A0 через 1 кОм
static const uint8_t PWM_DUTY  = 128;  // Скважность ШИМ 0..255 (128 = 50%, 64 = 25%, 192 = 75%)

// ================= РЕЖИМЫ РАБОТЫ =================
static const bool USE_TRIGGER = false; // false = бегущий кадр без привязки к фронту, true = авто-триггер
static const bool THICK_TRACE = false; // false = тонкий луч (1 px), true = утолщённый луч (±1 px)
static const bool FLIP_X      = true;  // Разворот столбцов (SEG): true = 0xA1, false = 0xA0
static const bool FLIP_Y      = true;  // Разворот строк (COM): true = 0xC8, false = 0xC0

// Буфер захваченных отсчётов АЦП (0..255 соответствуют 0..5 В при опоре AVcc)
uint8_t samples[WIDTH];

// Отправка одиночной командной байтовой посылки в SSD1306
void oledCmd(uint8_t cmd) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00); // Control byte: 0x00 = поток команд
  Wire.write(cmd);
  Wire.endTransmission();
}

// Минимальная инициализация SSD1306 128x32 в горизонтальном режиме без сторонних библиотек
void oledInit() {
  const uint8_t segCmd = FLIP_X ? 0xA1 : 0xA0; // Направление развёртки по X
  const uint8_t comCmd = FLIP_Y ? 0xC8 : 0xC0; // Направление развёртки по Y

  const uint8_t initSeq[] = {
    0xAE,       // Выключить матрицу на время конфигурации
    0xD5, 0x80, // Тактирование дисплея: делитель по умолчанию
    0xA8, 0x1F, // Коэффициент мультиплексирования 1/32 (32 строки: 0x1F = 31)
    0xD3, 0x00, // Вертикальный сдвиг дисплея = 0
    0x40,       // Начальная строка GDDRAM = 0
    0x8D, 0x14, // Включить внутренний преобразователь заряда (charge pump)
    0x20, 0x00, // Горизонтальная адресация (автоинкремент X, затем переход на следующую page)
    segCmd,     // Применить ориентацию по горизонтали
    comCmd,     // Применить ориентацию по вертикали
    0xDA, 0x02, // Конфигурация COM-пинов для панели 128x32
    0x81, 0xDF, // Контрастность (чуть выше среднего для читаемости тонкого луча)
    0xD9, 0xF1, // Период предзаряда (pre-charge)
    0xDB, 0x40, // Уровень опорного напряжения VCOMH
    0xA4,       // Отображать содержимое памяти GDDRAM (игнорировать принудительный засвет)
    0xA6,       // Прямая полярность (1 = светлый пиксель)
    0xAF        // Включить матрицу
  };

  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00); // Все последующие байты в транзакции — команды
  for (uint8_t i = 0; i < sizeof(initSeq); i++) {
    Wire.write(initSeq[i]);
  }
  Wire.endTransmission();
}

// Настройка АЦП ATmega328P на опору AVcc (5 В) и 8-битное выравнивание влево
void adcInit5V() {
  // REFS0=1: опора AVcc (5 В); ADLAR=1: старшие 8 бит результата в ADCH; MUX: канал ADC_PIN
  ADMUX = (1 << REFS0) | (1 << ADLAR) | (ADC_PIN & 0x07);
  // ADEN=1: включить АЦП; ADPS2=1: предделитель 16 (1 МГц такта АЦП при 16 МГц F_CPU)
  ADCSRA = (1 << ADEN) | (1 << ADPS2);

  // Холостое преобразование для стабилизации опоры и тракта выборки
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) {}
}

// Быстрое одиночное преобразование АЦП с возвратом старшего байта (0..255)
inline uint8_t adcReadFast() {
  ADCSRA |= (1 << ADSC);          // Запуск преобразования
  while (ADCSRA & (1 << ADSC)) {} // Ожидание завершения
  return ADCH;                    // 8-битный результат
}

// Захват окна из 128 отсчётов в буфер samples[]
void captureWave() {
  if (USE_TRIGGER) {
    // Оцениваем размах сигнала по 48 коротким выборкам
    uint8_t lo = 255, hi = 0;
    for (uint8_t i = 0; i < 48; i++) {
      uint8_t v = adcReadFast();
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }

    uint8_t span = hi - lo;
    if (span >= 16) {
      // Пороги гистерезиса (~25% и ~75% размаха) для удержания фронта
      uint8_t lowTh  = lo + (span >> 2);
      uint8_t highTh = hi - (span >> 2);
      uint16_t timeout = 8000;
      while (adcReadFast() > lowTh && --timeout) {}
      timeout = 8000;
      while (adcReadFast() < highTh && --timeout) {}
    }
  }

  // Непосредственный захват 128 точек по ширине экрана
  for (uint8_t i = 0; i < WIDTH; i++) {
    samples[i] = adcReadFast();
  }
}

// Устанавливает бит координаты y (0..31) в байте столбца текущей страницы (0..3)
inline void setPixelInPage(uint8_t &colByte, uint8_t y, uint8_t page) {
  if (y >= 32) return;
  uint8_t yMin = page * 8;
  uint8_t yMax = yMin + 7;
  if (y >= yMin && y <= yMax) {
    colByte |= (uint8_t)(1 << (y - yMin));
  }
}

// Постраничная отрисовка осей, засечек и графика без полноэкранного буфера в ОЗУ
void drawWave() {
  // Переводим отсчёты 0..255 в координаты Y (1..29), оставляя нижнюю ось y=31 свободной
  uint8_t yPos[WIDTH];
  for (uint8_t x = 0; x < WIDTH; x++) {
    uint8_t y = 29 - (uint8_t)(((uint16_t)samples[x] * 28) / 255);
    if (y < 1)  y = 1;
    if (y > 29) y = 29;
    yPos[x] = y;
  }

  for (uint8_t page = 0; page < PAGES; page++) {
    // Задаём окно адресации: вся ширина 0..127 и ровно одна страница page
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x00);
    Wire.write(0x21); Wire.write(0);    Wire.write(WIDTH - 1); // Column address
    Wire.write(0x22); Wire.write(page); Wire.write(page);      // Page address
    Wire.endTransmission();

    // Режем строку на пакеты по 16 байт, чтобы не упираться в буфер Wire
    for (uint8_t xStart = 0; xStart < WIDTH; xStart += 16) {
      Wire.beginTransmission(OLED_ADDR);
      Wire.write(0x40); // Control byte: 0x40 = поток пиксельных данных

      for (uint8_t dx = 0; dx < 16; dx++) {
        uint8_t x = xStart + dx;
        uint8_t colByte = 0;

        // Нижняя ось (y = 31 -> page 3, бит 7) на всю ширину
        if (page == 3) colByte |= 0x80;

        // Левая ось (x = 0) на всю высоту
        if (x == 0) colByte |= 0xFF;

        // Засечки левой оси: ориентиры 5 В (y=0), 2.5 В (y=16), 0 В (y=31)
        if (x == 1 || x == 2) {
          if (page == 0) colByte |= 0x01;
          if (page == 1) colByte |= 0x80;
          if (page == 3) colByte |= 0x80;
        }
        if (x == 1) {
          if (page == 0) colByte |= 0x03;
          if (page == 3) colByte |= 0xC0;
        }

        // Засечки нижней оси каждые 24 пикселя по горизонтали
        if (x >= WAVE_X0 && ((x - WAVE_X0) % 24) == 0 && page == 3) {
          colByte |= 0xC0;
        }

        // Отрисовка осциллограммы с соединением соседних отсчётов по вертикали
        if (x >= WAVE_X0) {
          uint8_t y = yPos[x];
          setPixelInPage(colByte, y, page);

          if (x > WAVE_X0) {
            uint8_t prevY = yPos[x - 1];
            uint8_t lo = (prevY < y) ? prevY : y;
            uint8_t hi = (prevY > y) ? prevY : y;
            for (uint8_t yy = lo; yy <= hi; yy++) {
              setPixelInPage(colByte, yy, page);
            }
          }

          // Опциональное утолщение луча на 1 пиксель вверх/вниз
          if (THICK_TRACE) {
            if (y > 1)  setPixelInPage(colByte, (uint8_t)(y - 1), page);
            if (y < 29) setPixelInPage(colByte, (uint8_t)(y + 1), page);
          }
        }

        Wire.write(colByte);
      }

      Wire.endTransmission();
    }
  }
}

void setup() {
  Wire.begin();
  Wire.setClock(400000); // Быстрый I2C (при длинных проводах можно вернуть 100000)
  adcInit5V();
  oledInit();

  // Запуск внутреннего тестового меандра на D3 для проверки тракта через A0
  pinMode(PWM_PIN, OUTPUT);
  analogWrite(PWM_PIN, PWM_DUTY);
}

void loop() {
  captureWave(); // Новый кадр со случайной фазой — даёт эффект «бегущего» сигнала
  drawWave();    // Перерисовка экрана по страницам
  delay(25);     // Небольшая пауза, чтобы движение было читаемым на глаз и камеру
}
