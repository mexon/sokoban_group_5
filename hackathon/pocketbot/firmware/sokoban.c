// Sokoban 執行程式：照 plan.h 的步驟在格子場地上走、推瓶蓋，並用 IR 跟另一台 Pocketbot 協調
// 循線、判斷交叉點、轉彎的做法直接沿用廠商的 gridnav.c
//
// 用法：先跑一次程式 0（line following）讓感測器自動校正並存進 EEPROM，
//       再把車子放在起點交叉點上、車頭朝 plan.h 指定的方向，選這個程式開跑

#include "programs/sokoban.h"
#include "programs/plan.h"

#include "drivers/linesensor.h"
#include "drivers/motor.h"
#include "drivers/led.h"
#include "drivers/button.h"
#include "drivers/clock.h"

#include "irmini/irmini.h"

#include "util/store.h"
#include "util/util.h"

#include <avr/eeprom.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <stdlib.h>

// - - - 可調參數（實際上場地測過再調） - - - //

#define TURN_SPEED 24             // 原地旋轉速度（四輪原地轉要側滑，太小會卡住或轉不夠）
#define TURN_KICK 45              // 起轉時先用大一點的力量踢一下，克服靜摩擦
#define TURN_KICK_MS 70
#define MAX_SPEED 30              // 循線最高速度（提高至馬達死區以上，維持穩定控制與定點停止）
#define MIN_BASE 20               // 循線修正時，兩輪共同往前的速度至少這麼多
#define PUSH_SPEED 24             // 推瓶蓋固定直推／直退速度
#define MIN_LINE_THRESHOLD 25     // 校正後讀值 > 這個 = 看到線
#define BAR_MM 286                // 黑直條長度（0.1 mm），實測 28.6 mm
#define ARM_MM 145                // 十字從中心往外伸的長度（0.1 mm），實測 14.5 mm
#define SENSOR_TO_AXLE_MM 190     // 感測器到輪軸（前後兩組輪子中間）的距離（0.1 mm），實測約 19 mm
#define ARRIVE_MM 135             // 踩到十字前緣後再開多遠（0.1 mm）；讓輪軸對準交叉點中心
                                  // 車身中間停在十字中心「前面（衝過頭）」就調小、停在「後面（不夠）」就調大
#define ARRIVE_DEFAULT_MS 170     // 量不到黑直條時間時的預設值
#define ARRIVE_MIN_MS 60          // arriveMs 上下限，避免加速段誤差導致暴衝或停太早
#define ARRIVE_MAX_MS 260
#define ARRIVE_SPEED 26           // 踩到交叉塊前緣後進中心的速度（夠高以避開低速死區與左右輪偏差，同時與循線速度接近）
#define TURN_EXTRA_MS 0           // 保留相容用
#define TURN90_MS 500             // 原地轉 90 度參考時間（不含 TURN_KICK_MS，TURN_SPEED=24）
#define TURN180_MS 1040           // 原地轉 180 度參考時間（不含 TURN_KICK_MS，TURN_SPEED=24）
#define TURN_BLIND_MS 110         // 轉彎開頭（或 180 度過第 1 條線後）屏蔽時間，避開十字交點上一條線
#define TURN_SIDE_THRESHOLD 65    // 轉彎側感測器（右轉看右、左轉看左）先感應到新線的門檻
#define TURN_CENTER_THRESHOLD 65  // 對側定位感測器（右轉看左、左轉看右）感應到新線停下的門檻
#define TURN90_MAX_MS 650         // 轉 90 度保底上限（避免中間感測器恰好掉進空隙時轉過頭）
#define TURN180_MAX_MS 1300       // 轉 180 度保底上限
#define LOST_MS 1500              // 直走時三顆都白超過這麼久 = 迷路了，停下來（紅燈），避免原地亂轉或衝出場地
#define TURN_TIMEOUT_MS 4000      // 轉彎超過這麼久還沒對到線就放棄並停下（紅燈）
#define PUSH_EXTRA_MS 850         // 推瓶蓋：到交叉點後固定直推的時間
#define BACKOFF_MS 780            // 推完後固定直退回原本交叉點的時間
#define IR_REPEAT_MS 300          // 等待時每隔多久廣播一次自己的進度
#define WHITE_LEVEL 30            // 校正後讀值 < 這個 = 白
#define GAP_CENTER_LEVEL 75       // 數空隙時：中間感測器 < 這個就算「變淺」（空隙太窄讀不到全白；drivelog 實測空隙上 36~63）
#define SIDE_WHITE_LEVEL 45       // 數空隙時：左右感測器 < 這個算白
#define BAR_MIN_MS 60             // 黑直條要連續黑這麼久才算真的上了直條（直條 28.6 mm，走過去要好幾百 ms）
#define GAP_MIN_MS 15             // 三顆都白要持續多久才算一個空隙（太大會漏數、太小會多數）

#define P_GAIN 0.25f
#define D_GAIN 0.15f

#define IR_MSG_CHECKPOINT 0xB0    // IR 訊息：[0xB0, 機器人 ID, 進度編號]
#define IR_BUF_LEN 8

// - - - 狀態 - - - //

static uint16_t sensors[NUM_LINE_SENSORS];
static uint16_t minReadings[NUM_LINE_SENSORS];
static uint16_t maxReadings[NUM_LINE_SENSORS];
static uint8_t heading;            // DIR_N / DIR_E / DIR_S / DIR_W
static uint8_t myCheckpoint;       // 自己最後完成的進度
static uint8_t otherCheckpoint;    // 收到的另一台進度
static uint8_t irBuffer[IR_BUF_LEN];
static uint8_t aborted;
static uint32_t lastPos = 100;    // 循線：上一次線的位置（0 = 左、100 = 中、200 = 右）
static int32_t lastErr = 0;

// - - - 小工具 - - - //

static void stopMotors()
{
	motorLeft(0);
	motorRight(0);
}

static void showStep(uint8_t idx, uint8_t r, uint8_t g, uint8_t b)
{
	ledClear();
	ledSet(idx % NUM_LEDS, r, g, b);
	ledRefresh();
}

static void readCalibratedSensors()
{
	uint8_t i;
	lineSensorRead(sensors);
	for(i = 0; i < NUM_LINE_SENSORS; ++ i)
	{
		sensors[i] = clamp(sensors[i], minReadings[i], maxReadings[i]);
		sensors[i] = ((sensors[i] - minReadings[i]) * 100) / (maxReadings[i] - minReadings[i] + 1);
	}
}

// 按鈕 = 緊急停止
static uint8_t checkAbort()
{
	if(buttonDown())
	{
		stopMotors();
		_delay_ms(50);
		while(buttonDown());
		aborted = 1;
	}
	return aborted;
}

// 廠商 gridnav 的 PD 循線；限制單輪最低為 1，避免傳入 0 或負值時觸發 motor.c 的 _isDirDifferent 5 ms 延遲頓挫與單輪急煞
static void followLine()
{
	uint32_t lineAvg = 0, lineSum = 0, linePos;
	uint8_t lineOn = 0, i;
	int32_t err, diff, base, left, right;

	for(i = 0; i < NUM_LINE_SENSORS; ++ i)
	{
		lineAvg += (uint32_t)sensors[i] * (i * 100);
		lineSum += sensors[i];
		if(sensors[i] > MIN_LINE_THRESHOLD) lineOn = 1;
	}
	if(lineSum > 0 && lineOn) { linePos = lineAvg / lineSum; lastPos = linePos; }
	else linePos = lastPos;

	err = (int32_t)linePos - 100;
	diff = (int32_t)(err * P_GAIN + (err - lastErr) * D_GAIN);
	lastErr = err;
	base = MAX_SPEED - labs(diff);
	if(base < MIN_BASE) base = MIN_BASE;
	left = clamp(base + diff, 1, MAX_SPEED);
	right = clamp(base - diff, 1, MAX_SPEED);
	motorLeft(left);
	motorRight(right);
}

// - - - IR 協調 - - - //

static void broadcastCheckpoint()
{
	uint8_t msg[3] = { IR_MSG_CHECKPOINT, PLAN_ROBOT_ID, myCheckpoint };
	irmSendBlocking(msg, 3);
}

static void pollIR()
{
	if(irmHasRX())
	{
		if(irmGetRXLength() >= 3 && irBuffer[0] == IR_MSG_CHECKPOINT && irBuffer[1] != PLAN_ROBOT_ID)
		{
			if(irBuffer[2] > otherCheckpoint) otherCheckpoint = irBuffer[2];
		}
		irmClearRX();
	}
	irmClearError();
}

// - - - 動作 - - - //

// 原地轉到指定方向（N=0 E=1 S=2 W=3，順時針）
//
// 兩段式感測器對線＋屏蔽：
// 1. 先盲轉 TURN_BLIND_MS 屏蔽十字交點上的上一條線
// 2. 先等「轉彎那一側」感測器感應到新線（右轉看右 sensors[2]、左轉看左 sensors[0]）
// 3. 確認「對側定位」感測器（右轉看左 sensors[0]、左轉看右 sensors[2]）已離開舊線變白後，等它感應到新線即停車（180 度則做兩次）
static void turnTo(uint8_t dir)
{
	uint8_t d = (dir - heading + 4) % 4;
	uint8_t targetSteps, step = 0, sideIdx, stopIdx, sideSeen = 0, stopCleared = 0;
	uint32_t t0, stepT0, now, maxMs;
	if(d == 0) return;

	targetSteps = (d == 2) ? 2 : 1;
	sideIdx = (d == 3) ? 0 : 2;                                    // 先看轉彎側（左轉看左、右轉／180 度看右）
	stopIdx = (d == 3) ? 2 : 0;                                    // 再用另一側定位（左轉看右、右轉／180 度看左）
	maxMs = (d == 2) ? TURN180_MAX_MS : TURN90_MAX_MS;

	ledClear(); ledSet(3, 0, 30, 30); ledRefresh();               // 青燈 = 轉彎中
	if(d == 3) { motorLeft(-TURN_KICK); motorRight(TURN_KICK); }     // 先踢一下，克服靜摩擦
	else       { motorLeft(TURN_KICK);  motorRight(-TURN_KICK); }
	_delay_ms(TURN_KICK_MS);
	if(d == 3) { motorLeft(-TURN_SPEED); motorRight(TURN_SPEED); }   // 左轉
	else       { motorLeft(TURN_SPEED);  motorRight(-TURN_SPEED); }  // 右轉

	t0 = clockMillis();
	stepT0 = t0;
	while(!checkAbort())
	{
		pollIR();
		readCalibratedSensors();
		now = clockMillis();
		if(now - t0 >= maxMs) break;
		if(now - stepT0 < TURN_BLIND_MS) continue;                 // 屏蔽開頭，避免誤觸十字交點上一條線

		if(!sideSeen)
		{
			if(sensors[sideIdx] > TURN_SIDE_THRESHOLD)
			{
				sideSeen = 1;
				stopCleared = (sensors[stopIdx] < SIDE_WHITE_LEVEL);
				ledSet(4, 0, 30, 30); ledRefresh();                // 第 5 顆亮青 = 轉彎側已看到新線，等待對側定位
			}
		}
		else if(!stopCleared)
		{
			if(sensors[stopIdx] < SIDE_WHITE_LEVEL) stopCleared = 1; // 確認定位側已離開上一條線，避免重疊誤觸
		}
		else if(sensors[stopIdx] > TURN_CENTER_THRESHOLD)
		{
			step ++;
			if(step >= targetSteps) break;
			sideSeen = 0;
			stopCleared = 0;
			stepT0 = now;                                          // 180 度過第 1 條線後再屏蔽一段，接續找第 2 條線
			ledClear(); ledSet(3, 0, 30, 30); ledRefresh();
		}
	}
	stopMotors();
	heading = dir;
}

// 沿線前進到下一個交叉點
// 場地每一段路是：交叉塊 → 白 → 黑直條 → 白 → 下一個交叉塊
// 修正：踩到下一個交叉塊後改低速直走進中心（避免邊界 T/L 字把車頭扯歪）
static void forwardOneNode()
{
	uint8_t state = 0, allWhite, isBlack, ok;
	uint32_t okSince = 0, whiteSince = 0, since, barStart = 0, arriveMs = ARRIVE_DEFAULT_MS;

	lastPos = 100;                    // 每段開始都假設線在正中間，不沿用上一段（轉彎前）的記憶
	lastErr = 0;

	readCalibratedSensors();
	if(sensors[0] < SIDE_WHITE_LEVEL && sensors[1] < GAP_CENTER_LEVEL && sensors[2] < SIDE_WHITE_LEVEL) state = 1;

	while(!checkAbort())
	{
		readCalibratedSensors();
		if(state >= 1) followLine();                                // 離開十字前（state==0）先直走，避免 T/L 單側橫臂把車頭扯歪
		else { motorLeft(MAX_SPEED); motorRight(MAX_SPEED); }
		pollIR();

		allWhite = sensors[0] < SIDE_WHITE_LEVEL && sensors[1] < GAP_CENTER_LEVEL && sensors[2] < SIDE_WHITE_LEVEL;
		isBlack = sensors[1] > 85;                                      // 黑直條上實測 99

		// 除錯燈號：前三顆藍燈 = 目前狀態（1 顆 = 找到第 1 個空隙、2 顆 = 在黑直條上、3 顆 = 找到第 2 個空隙）；白色上最後一顆亮紅燈
		ledClear();
		if(state >= 1) ledSet(0, 0, 0, 40);
		if(state >= 2) ledSet(1, 0, 0, 40);
		if(state >= 3) ledSet(2, 0, 0, 40);
		if(allWhite) ledSet(4, 40, 0, 0);
		ledRefresh();

		// 迷路保護：白太久
		if(allWhite) { if(whiteSince == 0) whiteSince = clockMillis(); }
		else whiteSince = 0;
		if(whiteSince && clockMillis() - whiteSince > LOST_MS) { aborted = 1; break; }

		// 這個狀態要等的條件；state == 3 踩到下一個十字前緣立即收尾，不再多等一幀延遲導致衝過頭
		ok = (state == 0 || state == 2) ? allWhite : isBlack;
		if(!ok) { okSince = 0; continue; }
		if(state == 3) break;
		if(okSince == 0) okSince = clockMillis();
		if(clockMillis() - okSince < ((state == 1) ? BAR_MIN_MS : GAP_MIN_MS)) continue;

		if(state == 1) barStart = okSince;                                 // 黑直條從 okSince 開始
		if(state == 2 && barStart)                                         // 第 2 個空隙從 okSince 開始 → 黑直條花了多久
		{
			arriveMs = (okSince - barStart) * ARRIVE_MM / BAR_MM;
			if(arriveMs < ARRIVE_MIN_MS) arriveMs = ARRIVE_MIN_MS;
			if(arriveMs > ARRIVE_MAX_MS) arriveMs = ARRIVE_MAX_MS;
		}
		state ++;
		okSince = 0;
	}
	// 踩到交叉塊前緣後低速直走到輪軸對準中心（不開 followLine，防止在邊界 T/L 被單側橫線扯歪，也降低慣性滑行）
	ledClear(); ledSet(4, 0, 30, 0); ledRefresh();
	if(!aborted)
	{
		motorLeft(ARRIVE_SPEED);
		motorRight(ARRIVE_SPEED);
	}
	since = clockMillis();
	while(!aborted && !checkAbort())
	{
		pollIR();
		if(clockMillis() - since >= arriveMs) break;
	}
	stopMotors();
}

// 推瓶蓋：到交叉點後固定距離往前推（PUSH_EXTRA_MS），再固定距離倒退回來（BACKOFF_MS）
static void pushOneNode()
{
	uint32_t since;

	forwardOneNode();
	if(aborted) return;

	motorLeft(PUSH_SPEED);
	motorRight(PUSH_SPEED);
	since = clockMillis();
	while(!aborted && !checkAbort())
	{
		pollIR();
		if(clockMillis() - since >= PUSH_EXTRA_MS) break;
	}
	if(aborted) { stopMotors(); return; }

	motorLeft(-PUSH_SPEED);
	motorRight(-PUSH_SPEED);
	since = clockMillis();
	while(!aborted && !checkAbort())
	{
		pollIR();
		if(clockMillis() - since >= BACKOFF_MS) break;
	}
	stopMotors();
}

// 除錯：原地右轉並記錄感測器讀值到 EEPROM
// 從 SPINLOG_ADDR 開始，每 SPINLOG_DT_MS 記一筆（左、中、右各 1 byte，0~100），共 SPINLOG_N 筆
// 開頭先寫 2 byte 標記 0xA5 0x5A，讀回來時用來確認有記到
#define SPINLOG_ADDR 0x40
#define SPINLOG_N 300
#define SPINLOG_DT_MS 10
static void spinLog()
{
	uint16_t i, addr = SPINLOG_ADDR + 2;
	uint32_t t;
	ledClear(); ledSet(3, 30, 30, 0); ledRefresh();      // 黃燈 = 記錄中
	motorLeft(TURN_SPEED); motorRight(-TURN_SPEED);
	t = clockMillis();
	for(i = 0; i < SPINLOG_N && !checkAbort(); ++ i)
	{
		readCalibratedSensors();
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)sensors[0]);
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)sensors[1]);
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)sensors[2]);
		while(clockMillis() - t < (uint32_t)(i + 1) * SPINLOG_DT_MS);   // 固定取樣間隔
	}
	stopMotors();
	t = clockMillis() - t;                                                // 實際花了多久（寫 EEPROM 很慢，每筆其實不只 10 ms）
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 4), (uint8_t)(t & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 3), (uint8_t)(t >> 8));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 2), (uint8_t)(i & 0xff));   // 實際記了幾筆（中途被按鈕停掉時會比較少）
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 1), (uint8_t)(i >> 8));
	eeprom_update_byte((uint8_t*)SPINLOG_ADDR, 0xA5);
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 1), 0x5A);
}

// 除錯：循線直走並記錄「原始」讀值（ADC / 4，0~255），用來檢查校正值對不對
// 標記 0xA6 0x5B（跟 spinlog 不同），資料格式相同
static void driveLog()
{
	uint16_t i, addr = SPINLOG_ADDR + 2, raw[NUM_LINE_SENSORS];
	uint32_t t;
	ledClear(); ledSet(3, 30, 30, 0); ledRefresh();      // 黃燈 = 記錄中
	lastPos = 100; lastErr = 0;
	t = clockMillis();
	for(i = 0; i < SPINLOG_N && !checkAbort(); ++ i)
	{
		lineSensorRead(raw);
		readCalibratedSensors();
		followLine();
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)(raw[0] >> 2));
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)(raw[1] >> 2));
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)(raw[2] >> 2));
		while(clockMillis() - t < (uint32_t)(i + 1) * SPINLOG_DT_MS);
	}
	stopMotors();
	t = clockMillis() - t;                                                // 實際花了多久（寫 EEPROM 很慢，每筆其實不只 10 ms）
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 4), (uint8_t)(t & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 3), (uint8_t)(t >> 8));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 2), (uint8_t)(i & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 1), (uint8_t)(i >> 8));
	eeprom_update_byte((uint8_t*)SPINLOG_ADDR, 0xA6);
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 1), 0x5B);
}

// 等另一台的進度到 k
static void waitFor(uint8_t k)
{
	uint32_t last = 0;
	stopMotors();
	while(otherCheckpoint < k && !checkAbort())
	{
		pollIR();
		if(clockMillis() - last > IR_REPEAT_MS)
		{
			broadcastCheckpoint();       // 對方可能也在等我
			last = clockMillis();
		}
		showStep(k, 40, 20, 0);          // 黃燈 = 等待中
	}
}

// - - - 主程式 - - - //

void runSokobanProgram()
{
	uint8_t i, op, arg;
	uint32_t t;

	ledClear(); ledRefresh();
	stopMotors();
	motorUseHardBrake(1);
	irmInit(irBuffer, IR_BUF_LEN);

	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	heading = PLAN_START_HEADING;
	myCheckpoint = 0;
	otherCheckpoint = 0;
	aborted = 0;
	_delay_ms(500);                       // 讓手離開

	for(i = 0; i < PLAN_LEN && !aborted; ++ i)
	{
		op = pgm_read_byte(&PLAN[i][0]);
		arg = pgm_read_byte(&PLAN[i][1]);
		showStep(i, 0, 30, 0);            // 綠燈 = 第幾步（5 顆輪流）
		if(op == OP_MOVE)        { turnTo(arg); forwardOneNode(); }
		else if(op == OP_PUSH)   { turnTo(arg); pushOneNode(); }
		else if(op == OP_SIGNAL) { myCheckpoint = arg; broadcastCheckpoint(); broadcastCheckpoint(); }
		else if(op == OP_WAIT)   { waitFor(arg); }
		else if(op == OP_SPINLOG) { spinLog(); }
		else if(op == OP_DRIVELOG) { driveLog(); }
	}
	stopMotors();

	// 結束：藍燈全亮（被按鈕中斷則紅燈），持續廣播最後進度，避免另一台還在等
	for(i = 0; i < NUM_LEDS; ++ i) ledSet(i, aborted ? 40 : 0, 0, aborted ? 0 : 40);
	ledRefresh();
	t = clockMillis();
	while(!aborted && clockMillis() - t < 10000)
	{
		broadcastCheckpoint();
		_delay_ms(IR_REPEAT_MS);
		if(buttonDown()) break;
	}
	while(buttonDown());
	irmShutdown();
	clockResume();   // IR 跟系統計時器共用 Timer1，irmShutdown 會把計時器一起關掉；不重開的話回到選單後長按會失效
}
