#include <Arduino.h>

#include <Adafruit_SSD1306.h>

#include "ESPNowEz.h"

#include "L6470_kitanokuni.h"
#include "InputManager.h"

#include "ControllerAddress.h"

#define FRONT_SWITCH_PIN D0
#define REAR_SWITCH_PIN D1
#define CENTER_SWITCH_PIN D2

#define SPI_MOSI_PIN D10
#define SPI_MISO_PIN D9
#define SPI_SCK_PIN D8
// L6470のCSはL6470_InterfacePin.hの中でD3をdefineしている

#define SPI_CLOCK_FREQ 2000000

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define DISPLAY_NORESET -1

// 数値は適当で良い
#define DEBUG_TEXT_LEN 30

// タイマー関連
hw_timer_t* timer = NULL;
volatile uint32_t timerCount = 0;

#define TIMER_FREQ 1000 // 1000Hz、つまり1msごとにtimer関数が呼ばれる

// タイマー処理で発動する時間、単位はms
#define SWITCH_CHECK_TIMING 20 // ボタンチェックの間隔、TIMER_COUNT_RESET_TIMINGの約数であること
#define OLED_DRAW_TIMING 20 // OLED更新の間隔、TIMER_COUNT_RESET_TIMINGの約数であること
#define HEART_BEAT_SEND_TIMING 1000 // ハートビート信号を送る間隔、TIMER_COUNT_RESET_TIMINGの約数であること
#define TIMER_COUNT_RESET_TIMING 600000UL // 600[sec.] = 10[min.] このタイミングで強制消灯 

CESPNowEZ espnow(DEVICE_NUMBER); // Deviceは1以上で必ずかぶらないこと、DEVICE_NUMBERはビルドオプションで指定

// Cotroller -> Deviceデータ
ESPNOW_Con2DevData controllerData;

// Device -> Controllerデータ、未使用の予定
ESPNOW_Dev2ConData deviceData;

enum class CurrentMotorDriveMode {STOP, STOP_HOLD, NORMAL, REVERSAL};
CurrentMotorDriveMode motorStatus = CurrentMotorDriveMode::STOP;

// スイッチ入力補助クラス
InputManager frontSW(FRONT_SWITCH_PIN);
InputManager rearSW(REAR_SWITCH_PIN);

volatile bool serialOutQueue_;
volatile bool motorControlQueue_;
volatile bool switchCheckQueue_;
volatile bool drawQueue_;

char debugText_[DEBUG_TEXT_LEN];

// [0]: ESP32 Macアドレス
// [1]: スイッチ状態
// [2]: モーター状態
char statusText[3][20];

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, DISPLAY_NORESET);

void onTimer();
void SwitchCheck();
void OnDataReceived(const esp_now_recv_info* info, const uint8_t* data, int data_len);
void L6470Setup();
void MotorDrive(int mode, int speed); // mode = 0：停止、mode = 1：正転、mode = 2：逆転
void DrawStatus();

void setup() {
  // put your setup code here, to run once:

  // EPSNow関連
  espnow.Initialize(OnDataReceived, nullptr);  // 引数は受信用コールバック関数、送信用コールバック関数の順
  espnow.SetControllerMacAddr(controllerAddress);

  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  SPI.beginTransaction(SPISettings(SPI_CLOCK_FREQ, MSBFIRST, SPI_MODE3));
  pinMode(L6470_CS_PIN, OUTPUT);
  digitalWrite(L6470_CS_PIN, HIGH);

  L6470Setup();
  L6470_softhiz();
  motorStatus = CurrentMotorDriveMode::STOP;

  pinMode(LED_BUILTIN, OUTPUT);

  pinMode(FRONT_SWITCH_PIN, INPUT_PULLUP);
  pinMode(REAR_SWITCH_PIN, INPUT_PULLUP);

  Wire.begin();
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C))
  {
    Serial.println(F("SSD1306:0 allocation failed"));
    while(1)
      ;
  }

  display.setRotation(0);
  display.setTextColor(SSD1306_WHITE);

  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(1);

  statusText[0][0] = '\0';
  statusText[1][0] = '\0';
  statusText[2][0] = '\0';

  motorControlQueue_ = false;
  serialOutQueue_ = false;
  switchCheckQueue_ = false;
  drawQueue_ = false;

  Serial.begin(115200);
  Serial.println(espnow.GetMacAddrChar());

  strcpy(statusText[0], espnow.GetMacAddrChar());

  timer = timerBegin(TIMER_FREQ);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 1, true, 0); // 1msごとにonTimer関数が呼ばれる
}

void loop() {
  // put your main code here, to run repeatedly:
  if(switchCheckQueue_)
  {
    noInterrupts();
    switchCheckQueue_ = false;
    interrupts();
    SwitchCheck();
  }

  if(motorControlQueue_)
  {
    noInterrupts();
    motorControlQueue_ = false;
    MotorDrive(controllerData.cmd, controllerData.speed);
    interrupts();
  }

  if(drawQueue_)
  {
    noInterrupts();
    drawQueue_ = false;
    interrupts();
    DrawStatus();
    display.display();
  }

  if(serialOutQueue_)
  {
    serialOutQueue_ = false;

    Serial.println(debugText_);
  }
}

void OnDataReceived(const esp_now_recv_info* info, const uint8_t* data, int data_len)
{
  // 受信時の処理
  memcpy(&controllerData, data, data_len);

  switch(controllerData.cmd)
  {
    case 0:
      motorControlQueue_ = true;
      sprintf(debugText_, "cmd %d : STOP", controllerData.cmd);
      break;
    case 1:
      motorControlQueue_ = true;
      sprintf(debugText_, "cmd %d : LEFT v = %d", controllerData.cmd, controllerData.speed);
      break;
    case 2:
      motorControlQueue_ = true;
      sprintf(debugText_, "cmd %d : RIGHT v = %d", controllerData.cmd, controllerData.speed);
      break;
    default:
      sprintf(debugText_, "cmd %d : unknown", controllerData.cmd);
      break;
  }
  serialOutQueue_ = true;
}

void L6470Setup()
{
  L6470_setparam_acc(0x40); //[R, WS] 加速度default 0x08A (12bit) (14.55*val+14.55[step/s^2])
  L6470_setparam_dec(0x40); //[R, WS] 減速度default 0x08A (12bit) (14.55*val+14.55[step/s^2])
  L6470_setparam_maxspeed(0x40); //[R, WR]最大速度default 0x041 (10bit) (15.25*val+15.25[step/s])
  L6470_setparam_minspeed(0x01); //[R, WS]最小速度default 0x000 (1+12bit) (0.238*val[step/s])
  L6470_setparam_fsspd(0x3ff); //[R, WR]μステップからフルステップへの切替点速度default 0x027 (10bit) (15.25*val+7.63[step/s])
  L6470_setparam_kvalhold(0x50); //[R, WR]停止時励磁電圧default 0x29 (8bit) (Vs[V]*val/256)
  L6470_setparam_kvalrun(0xFF); //[R, WR]定速回転時励磁電圧default 0x29 (8bit) (Vs[V]*val/256)
  L6470_setparam_kvalacc(0xFF); //[R, WR]加速時励磁電圧default 0x29 (8bit) (Vs[V]*val/256)
  L6470_setparam_kvaldec(0x50); //[R, WR]減速時励磁電圧default 0x29 (8bit) (Vs[V]*val/256)

  L6470_setparam_stepmood(0x03); //ステップモードdefault 0x07 (1+3+1+3bit)
}

void MotorDrive(int mode, int speed)
{
  switch(mode)
  {
    case 1:
      // 正転
      L6470_run(L6470_NORMAL, speed);
      motorStatus = CurrentMotorDriveMode::NORMAL;
      Serial.println("Run Normal");
      break;
    case 2:
      // 逆転
      L6470_run(L6470_REVERSAL, speed);
      motorStatus = CurrentMotorDriveMode::REVERSAL;
      Serial.println("Run Reversal");
      break;
    default:
      // 停止
      L6470_softhiz(); //保持トルクなし
      motorStatus = CurrentMotorDriveMode::STOP;
      break;
  }
}

void IRAM_ATTR onTimer()
{
  if(timerCount % SWITCH_CHECK_TIMING == 0)
  {
    // 車体の接触状況チェック
    switchCheckQueue_ = true;
  }

  if(timerCount % OLED_DRAW_TIMING == 0)
  {
    drawQueue_ = true;
  }

  timerCount+=1;
  if(timerCount == TIMER_COUNT_RESET_TIMING)
  {
    timerCount = 0; // TIMER_COUNT_RESET_TIMING[ms]でカウンターリセット
  }
}

void SwitchCheck()
{
  frontSW.CheckInput();
  rearSW.CheckInput();

  if(frontSW.GetKeyDown())
  {
    // 前方スイッチ反応
    sprintf(statusText[1], "Front Hit");

    switch(motorStatus)
    {
      case CurrentMotorDriveMode::NORMAL:
        MotorDrive(2, controllerData.speed);
        sprintf(statusText[2], "Run Reversal");
        break;
      case CurrentMotorDriveMode::REVERSAL:
        MotorDrive(1, controllerData.speed);
        sprintf(statusText[2], "Run Normal");
        break;
    }
  }

  if(rearSW.GetKeyDown())
  {
    // 後方スイッチ反応
    sprintf(statusText[1], "Rear Hit");

    switch(motorStatus)
    {
      case CurrentMotorDriveMode::NORMAL:
        MotorDrive(2, controllerData.speed);
        sprintf(statusText[2], "Run Reversal");
        break;
      case CurrentMotorDriveMode::REVERSAL:
        MotorDrive(1, controllerData.speed);
        sprintf(statusText[2], "Run Normal");
        break;
    }
  }

  frontSW.Update();
  rearSW.Update();
}

void DrawStatus()
{
  display.clearDisplay();

  // 1行目
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(statusText[0]);

  // 2行目
  display.setTextSize(2);
  display.setCursor(0, 8);
  display.print(statusText[1]);

  // 3行目
  display.setTextSize(1);
  display.setCursor(0, 23);
  display.print(statusText[2]);
}
