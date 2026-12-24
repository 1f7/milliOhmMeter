#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <LovyanGFX.hpp>
#include <EncButton.h>
#include <Adafruit_ADS1X15.h>
#include <Preferences.h>

// --- Настройка дисплея и тачскрина WT32-SC01 v3.3 ---
class LGFX : public lgfx::LGFX_Device
{
  lgfx::Panel_ST7796 _panel_instance;
  lgfx::Bus_SPI _bus_instance;
  lgfx::Light_PWM _light_instance;
  lgfx::Touch_FT5x06 _touch_instance;

public:
  LGFX(void)
  {
    {
      auto cfg = _bus_instance.config();
      cfg.spi_host = HSPI_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read = 20000000;
      cfg.spi_3wire = false;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = 14;
      cfg.pin_mosi = 13;
      cfg.pin_miso = 12;
      cfg.pin_dc = 21;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs = 15;
      cfg.pin_rst = 22;
      cfg.pin_busy = -1;
      cfg.panel_width = 320;
      cfg.panel_height = 480;
      cfg.offset_rotation = 0;
      cfg.readable = true;
      cfg.invert = false;
      cfg.rgb_order = false;
      _panel_instance.config(cfg);
    }
    {
      auto cfg = _light_instance.config();
      cfg.pin_bl = 23;
      cfg.invert = false;
      cfg.freq = 44100;
      cfg.pwm_channel = 7;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }
    {
      auto cfg = _touch_instance.config();
      cfg.x_min = 0;
      cfg.x_max = 319;
      cfg.y_min = 0;
      cfg.y_max = 479;
      cfg.pin_int = 39;
      cfg.bus_shared = true;
      cfg.offset_rotation = 0;
      cfg.i2c_port = 1;
      cfg.i2c_addr = 0x38;
      cfg.pin_sda = 18;
      cfg.pin_scl = 19;
      cfg.freq = 400000;
      _touch_instance.config(cfg);
      _panel_instance.setTouch(&_touch_instance);
    }
    setPanel(&_panel_instance);
  }
};

LGFX tft;
LGFX_Sprite valSprite(&tft);
EncButton eb(25, 26, 27);
Adafruit_ADS1115 ads;
Preferences prefs;

// --- Пины и константы ---
const int LOAD_MOSFET_PIN = 32;         // Управление ключом 95N3LLH6
const float LOAD_RESISTOR_OHM = 3.8653; // Точное сопротивление по замеру НВ-17
const float DIVIDER_RATIO = 2.0034;     // Откалиброванный делитель 10к/10к на A2

// --- Переменные прибора ---
int menuIndex = 0;
const int MENU_ITEMS = 3;
bool editCurrentMode = false;

float sourceCurrent_mA = 100.0; // Калибровочный ток ИОН (мА)
float resistance_mOhm = 0.0;
float shuntVoltage_mV = 0.0;
float cellVoltage_V = 0.0; // напряжение аккумулятора
float zeroOffset_mOhm = 0.0;
bool relMode = false;
bool isOpenCircuit = false;
bool highRangeMode = false;

// Переменные режима тестирования АКБ (18650)
bool batModeActive = false;
bool batTested = false;
float batIR_mOhm = 0.0;
float batOCV_V = 0.0;
float batDrop_mV = 0.0;
uint32_t batAttachTime = 0;

const int FILTER_SIZE = 4;
float voltageBuffer[FILTER_SIZE] = {0};
int bufIdx = 0;

// Чтение напряжения на A2 (среднее из N выборок на высокой скорости)
float readBatteryVoltage(int samples = 8)
{
  ads.setGain(GAIN_ONE);
  ads.setDataRate(RATE_ADS1115_250SPS);
  int32_t sumRaw = 0;
  for (int i = 0; i < samples; i++)
  {
    sumRaw += ads.readADC_SingleEnded(2);
  }
  float avgRaw = (float)sumRaw / samples;
  return (avgRaw * 0.125 * DIVIDER_RATIO) / 1000.0;
}

// Импульсный тест внутреннего сопротивления АКБ
void runBatteryIRTest()
{
  // 1. Измеряем точное напряжение холостого хода U1
  float u1 = readBatteryVoltage(16);

  // 2. Включаем нагрузку 3.8653 Ом (ток ~1.06 А)
  digitalWrite(LOAD_MOSFET_PIN, HIGH);
  delay(80); // Даём переходным процессам устаканиться

  // 3. Измеряем напряжение под нагрузкой U2 (занимает ~64 мс при 250 SPS)
  float u2 = readBatteryVoltage(16);

  // 4. Немедленно выключаем нагрузку!
  digitalWrite(LOAD_MOSFET_PIN, LOW);

  // 5. Расчёт DC IR
  float drop_V = u1 - u2;
  float current_A = u2 / LOAD_RESISTOR_OHM;

  batOCV_V = u1;
  batDrop_mV = drop_V * 1000.0;

  if (current_A > 0.1 && drop_V >= 0)
  {
    batIR_mOhm = (drop_V / current_A) * 1000.0;
  }
  else
  {
    batIR_mOhm = 0.0;
  }
  batTested = true;

  // Возвращаем настройки АЦП для миллиомметра
  ads.setDataRate(RATE_ADS1115_8SPS);
  ads.setGain(highRangeMode ? GAIN_TWO : GAIN_SIXTEEN);
}

void drawStaticUI()
{
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 480, 40, tft.color565(30, 35, 45));
  tft.setTextColor(TFT_CYAN);
  tft.setTextSize(2);
  tft.setCursor(15, 12);
  tft.print("MILLIOHMMETER & 18650 TESTER");

  tft.drawRoundRect(10, 50, 460, 175, 8, TFT_DARKGREY);
}

void drawMenu()
{
  int yStart = 238;
  int boxW = 148;
  char buf[32];

  for (int i = 0; i < MENU_ITEMS; i++)
  {
    int x = 10 + i * (boxW + 8);
    uint16_t bg = (i == menuIndex) ? tft.color565(0, 110, 180) : tft.color565(35, 35, 35);
    if (i == 1 && editCurrentMode)
      bg = tft.color565(180, 90, 0); // Оранжевый при настройке тока

    uint16_t fg = (i == menuIndex) ? TFT_WHITE : TFT_LIGHTGREY;
    tft.fillRoundRect(x, yStart, boxW, 65, 6, bg);
    tft.drawRoundRect(x, yStart, boxW, 65, 6, (i == menuIndex) ? TFT_CYAN : TFT_DARKGREY);

    tft.setTextColor(fg);
    tft.setTextSize(1);
    tft.setCursor(x + 12, yStart + 28);

    if (i == 0)
    {
      tft.print(relMode ? "ZERO: ON" : "ZERO (REL)");
    }
    else if (i == 1)
    {
      snprintf(buf, sizeof(buf), "I: %.1f mA", sourceCurrent_mA);
      tft.print(buf);
    }
    else if (i == 2)
    {
      if (batModeActive)
      {
        tft.print("RE-TEST BAT");
      }
      else
      {
        tft.print(highRangeMode ? "RANGE: 5 Ohm" : "RANGE: 2.5 Ohm");
      }
    }
  }
}

void updateReadings()
{
  valSprite.fillSprite(TFT_BLACK);

  // --- РЕЖИМ ТЕСТИРОВАНИЯ АККУМУЛЯТОРА 18650 ---
  if (batModeActive)
  {
    if (!batTested)
    {
      valSprite.setTextColor(TFT_YELLOW);
      valSprite.setTextSize(4);
      valSprite.setCursor(35, 35);
      valSprite.print("TESTING 18650...");
    }
    else
    {
      float displayIR = relMode ? (batIR_mOhm - zeroOffset_mOhm) : batIR_mOhm;
      if (displayIR < 0)
        displayIR = 0.0;

      valSprite.setTextColor(TFT_CYAN);
      valSprite.setTextSize(6);
      valSprite.setCursor(10, 20);
      valSprite.printf("%7.2f", displayIR);

      valSprite.setTextColor(TFT_WHITE);
      valSprite.setTextSize(3);
      valSprite.setCursor(310, 42);
      valSprite.print("mOhm");

      valSprite.setTextColor(TFT_GREENYELLOW);
      valSprite.setTextSize(2);
      valSprite.setCursor(15, 118);
      valSprite.printf("OCV: %.3f V", batOCV_V);

      valSprite.setTextColor(TFT_LIGHTGREY);
      valSprite.setCursor(215, 118);
      valSprite.printf("dV: %.1f mV", batDrop_mV);
    }
    valSprite.pushSprite(20, 60);
    return;
  }

  // --- ОБЫЧНЫЙ РЕЖИМ МИЛЛИОММЕТРА ---
  if (isOpenCircuit)
  {
    valSprite.setTextColor(TFT_RED);
    valSprite.setTextSize(5);
    valSprite.setCursor(80, 30);
    valSprite.print("OPEN / >MAX");
  }
  else
  {
    float displayVal = relMode ? (resistance_mOhm - zeroOffset_mOhm) : resistance_mOhm;

    // Если больше 1000 мОм, показываем в Омах для удобства, иначе в мОм
    if (abs(displayVal) >= 1000.0)
    {
      valSprite.setTextColor(TFT_YELLOW);
      valSprite.setTextSize(6);
      valSprite.setCursor(10, 20);
      valSprite.printf("%7.4f", displayVal / 1000.0);

      valSprite.setTextColor(TFT_WHITE);
      valSprite.setTextSize(3);
      valSprite.setCursor(310, 42);
      valSprite.print("Ohm");
    }
    else
    {
      valSprite.setTextColor(TFT_GREENYELLOW);
      valSprite.setTextSize(6);
      valSprite.setCursor(10, 20);
      valSprite.printf("%7.2f", displayVal);

      valSprite.setTextColor(TFT_WHITE);
      valSprite.setTextSize(3);
      valSprite.setCursor(310, 42);
      valSprite.print("mOhm");
    }
  }

  valSprite.setTextColor(TFT_LIGHTGREY);
  valSprite.setTextSize(2);
  valSprite.setCursor(15, 118);
  valSprite.printf("Vs: %.2fmV", shuntVoltage_mV);

  valSprite.setTextColor(TFT_CYAN);
  valSprite.setCursor(175, 118);
  valSprite.printf("BAT: %.3fmV", cellVoltage_V * 1000);

  if (relMode)
  {
    valSprite.setTextColor(TFT_ORANGE);
    valSprite.setCursor(350, 118);
    valSprite.print("[REL]");
  }

  valSprite.pushSprite(20, 60);
}

void handleMenuAction(int idx)
{
  if (idx == 0)
  {
    relMode = !relMode;
    if (relMode)
    {
      zeroOffset_mOhm = batModeActive ? batIR_mOhm : resistance_mOhm;
    }
    drawMenu();
    updateReadings();
  }
  else if (idx == 1)
  {
    editCurrentMode = !editCurrentMode;
    if (!editCurrentMode)
    {
      prefs.putFloat("curr_ma", sourceCurrent_mA);
    }
    drawMenu();
  }
  else if (idx == 2)
  {
    if (batModeActive)
    {
      // Повторный замер подключённого аккумулятора
      batTested = false;
      updateReadings();
      runBatteryIRTest();
      updateReadings();
    }
    else
    {
      highRangeMode = !highRangeMode;
      ads.setGain(highRangeMode ? GAIN_TWO : GAIN_SIXTEEN);
      // Сбрасываем буфер фильтра при смене диапазона
      for (int i = 0; i < FILTER_SIZE; i++)
        voltageBuffer[i] = 0;
      drawMenu();
    }
  }
}

void setup()
{
  Serial.begin(115200);

  // Обязательно сразу прижимаем затвор MOSFET к земле!
  pinMode(LOAD_MOSFET_PIN, OUTPUT);
  digitalWrite(LOAD_MOSFET_PIN, LOW);

  prefs.begin("milliohm", false);
  sourceCurrent_mA = prefs.getFloat("curr_ma", 100.0);

  Wire.begin(18, 19);
  Wire.setClock(400000);

  if (!ads.begin(0x48, &Wire))
  {
    Serial.println("ADS1115 не найден по адресу 0x48!");
  }
  ads.setDataRate(RATE_ADS1115_8SPS); // Медленно, но чисто (подавление 50 Гц)
  ads.setGain(GAIN_SIXTEEN);          // +-0.256 В (7.8125 мкВ на шаг)

  tft.init();
  tft.setRotation(1);
  tft.setBrightness(200);

  valSprite.setPsram(true);
  valSprite.setColorDepth(16);
  valSprite.createSprite(440, 155);

  drawStaticUI();
  drawMenu();
  updateReadings();
}

void loop()
{
  eb.tick();

  // Обработка вращения энкодера
  if (eb.turn())
  {
    if (editCurrentMode)
    {
      // Подстройка тока с шагом 0.1 мА (ускорение при быстром вращении)
      float step = eb.fast() ? 1.0 : 0.1;
      sourceCurrent_mA += eb.dir() * step;
      if (sourceCurrent_mA < 10.0)
        sourceCurrent_mA = 10.0;
      if (sourceCurrent_mA > 500.0)
        sourceCurrent_mA = 500.0;
      drawMenu();
    }
    else
    {
      menuIndex += eb.dir();
      if (menuIndex < 0)
        menuIndex = MENU_ITEMS - 1;
      if (menuIndex >= MENU_ITEMS)
        menuIndex = 0;
      drawMenu();
    }
  }

  // Обработка нажатия кнопки энкодера
  if (eb.click())
  {
    handleMenuAction(menuIndex);
  }

  // Обработка тачскрина
  uint16_t tx, ty;
  static uint32_t touchTmr = 0;
  if (millis() - touchTmr > 200 && tft.getTouch(&tx, &ty))
  {
    touchTmr = millis();
    if (ty >= 238 && ty <= 303)
    {
      int boxW = 148;
      for (int i = 0; i < MENU_ITEMS; i++)
      {
        int xStart = 10 + i * (boxW + 8);
        if (tx >= xStart && tx <= xStart + boxW)
        {
          if (menuIndex == i)
          {
            handleMenuAction(i); // Повторный тап активирует пункт
          }
          else
          {
            editCurrentMode = false;
            menuIndex = i;
            drawMenu();
          }
          break;
        }
      }
    }
  }
  // Основной цикл опроса АЦП
  static uint32_t adcTmr = 0;
  if (millis() - adcTmr >= 160)
  {
    adcTmr = millis();
    // Проверяем напряжение на канале A2 (подключена ли ячейка 18650)
    float vBat = readBatteryVoltage(4);
    cellVoltage_V = (vBat > 0.05) ? vBat : 0.0;
    if (cellVoltage_V > 2.5)
    {
      if (!batModeActive)
      {
        batModeActive = true;
        batTested = false;
        batAttachTime = millis();
        drawMenu();
        updateReadings();
      }
      // Ждём 1.8 секунды, чтобы вы успели спокойно отпустить крокодилы на банке
      if (!batTested && (millis() - batAttachTime >= 1800))
      {
        runBatteryIRTest();
        updateReadings();
      }
      return;
    }
    else
    {
      // Аккумулятор отключён — возвращаемся в режим обычного миллиомметра
      if (batModeActive)
      {
        batModeActive = false;
        batTested = false;
        digitalWrite(LOAD_MOSFET_PIN, LOW);
        drawMenu();
      }
    }
    // Обычный замер сопротивления (A0 - A1)
    ads.setDataRate(RATE_ADS1115_8SPS);
    ads.setGain(highRangeMode ? GAIN_TWO : GAIN_SIXTEEN);
    int16_t raw = ads.readADC_Differential_0_1();
    // конец измерения напряжения
    float lsb_mV = highRangeMode ? 0.0625 : 0.0078125;
    float current_mV = raw * lsb_mV;

    // Порог обрыва: 250 мВ для предела 2.5 Ом и 520 мВ для предела 5 Ом (ниже порога 1N4148)
    float limit_mV = highRangeMode ? 520.0 : 250.0;
    if (abs(current_mV) > limit_mV)
    {
      isOpenCircuit = true;
      shuntVoltage_mV = current_mV;
      // Очищаем буфер усреднения при обрыве
      for (int i = 0; i < FILTER_SIZE; i++)
        voltageBuffer[i] = 0;
    }
    else
    {
      isOpenCircuit = false;
      voltageBuffer[bufIdx] = current_mV;
      bufIdx = (bufIdx + 1) % FILTER_SIZE;
      float sum = 0;
      for (int i = 0; i < FILTER_SIZE; i++)
        sum += voltageBuffer[i];
      shuntVoltage_mV = sum / FILTER_SIZE;
      resistance_mOhm = (shuntVoltage_mV / sourceCurrent_mA) * 1000.0;
    }
    updateReadings();
  }
}