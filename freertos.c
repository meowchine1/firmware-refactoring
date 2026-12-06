/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * This notice applies to any and all portions of this file
 * that are not between comment pairs USER CODE BEGIN and
 * USER CODE END. Other portions of this file, whether
 * inserted by the user or by software development tools
 * are owned by their respective copyright owners.
 *
 * Copyright (c) 2018 STMicroelectronics International N.V.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted, provided that the following conditions are met:
 *
 * 1. Redistribution of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 * 3. Neither the name of STMicroelectronics nor the names of other
 *    contributors to this software may be used to endorse or promote products
 *    derived from this software without specific written permission.
 * 4. This software, including modifications and/or derivative works of this
 *    software, must execute solely and exclusively on microcontroller or
 *    microprocessor devices manufactured by or for STMicroelectronics.
 * 5. Redistribution and use of this software other than as permitted under
 *    this license is void and will automatically terminate your rights under
 *    this license.
 *
 * THIS SOFTWARE IS PROVIDED BY STMICROELECTRONICS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS, IMPLIED OR STATUTORY WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
 * PARTICULAR PURPOSE AND NON-INFRINGEMENT OF THIRD PARTY INTELLECTUAL PROPERTY
 * RIGHTS ARE DISCLAIMED TO THE FULLEST EXTENT PERMITTED BY LAW. IN NO EVENT
 * SHALL STMICROELECTRONICS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
 * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
 * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "stdbool.h"
#include "WM.h"
#include "DIALOG.h"
#include "ds18b20.h"
#include "math.h"
#include "tim.h"
#include "dac.h"
#include "stm32f4xx_hal_dac.h"
#include "stm32f4xx_it.h"
#include <stdbool.h>
#include <string.h>
#include "GUI.h"
#include "stm32f4xx_it.h"
#include "stm32f4xx_hal_flash.h"
#include "stm32f4xx_hal_flash_ex.h"
#include "usbd_cdc_if.h"
#include "adc.h"
#include "usart.h"
#include <stdarg.h>
#include "version.h"


/* ПАРАМЕТРЫ НАСТРОЙКИ ПРОЕКТА:
 *
 * РЕЖИМ ИЗМЕРЕНИЙ.
   Включён на время опытов: задача нагревателя только измеряет ток
   (электрод 1 включён / электрод 2 выключен, затем наоборот), выводит
   значения на экран и в лог. ПИД, ШИМ и логика процедуры на нагрев не влияют.
   После определения порогов режим выключается. */
#define HEATER_MEASURE_MODE 0

/* Период цикла измерений и длительность окна, когда нагреватель включён.
   Нагреватель включён только на время замеров (остальное время выключен) —
   это ограничивает нагрев электрода на стенде.
   Для наблюдения полного цикла нагрева нового электрода (нагрев -> отключение
   -> остывание -> включение) увеличьте MEASURE_ON_MS до 900. */
#define MEASURE_CYCLE_MS   1000
#define MEASURE_ON_MS      300

/* Сколько замеров набираем за окно и с каким интервалом.
   Минимум/максимум по выборке нужны, чтобы поймать дребезг контактов. */
#define MEASURE_SAMPLES      16
#define MEASURE_SAMPLE_GAP_MS 5
#define HEATER_NO_CURRENT_SAMPLES 3

#define HEATER_SETTLE_MS 5 /* пауза на установление тока при переключении электродов */

// Если ток больше 600 или вообще 4095 -- значит просел шунт. Нормальный диапазон тока 400-500
#define NO_DS_HEATER_CURR_MIN   400
#define NO_DS_HEATER_CURR_MAX   650
/* Ток почти нулевой: аппаратный регулятор отключил нагрев. */
#define HEATER_CURR_OFF_MAX      20
/* Сколько секунд электрод может остывать без повторного нагрева,
   прежде чем считать, что с его вынули. */
#define HEATER_COOL_WARN_S        15
/* Сколько секунд без нагрева — считаем, что электродов нет. */
#define HEATER_NO_ELECTRODE_S    60


#define HEATER_CURR_NONE        5
#define HEATER_LEAK_MAX 		30
#define HEATER_SHORT_MAX  		4000

#define MEASURE_HIST_BUCKETS  	32
#define MEASURE_HIST_WIDTH    	128
/* Окно накопления гистограммы */
#define HIST_WINDOW_S          300

#define P1T_1 1249
#define P1T_2 624
#define P1T_3 416
#define P1T_4 207
#define P1T_5 138
#define P1T_6 103
#define TEMPERATURE_MIN 38
#define TEMPERATURE_MAX 44
#define COURSE_COUNT 6
#define prog_count 6
#define HeaterKoef 1

#define LOG_BUFFER_SIZE 20
#define LOG_LINE_HEIGHT 20
#define VISIBLE_LINES 18

enum {
	STATE_TRUE,
	STATE_FALSE,
	STATE_INIT,
	STATE_SHOW_COURSE,
	STATE_OK,
	STATE_ERR,
	STATE_RUN,
	STATE_PAUSE,
	STATE_ON,
	STATE_OFF,
	STATE_START,
	STATE_END,
	STATE_PROC_END,
	STATE_FULL_END,
	STATE_DIAG,
};

enum {
	ERR_NO,
	ERR_ON_MAX,
	ERR_ON_MIN,
	ERR_OFF_MIN,
	ERR_ON_TEST,
	ERR_OFF_TEST,
};

enum {
	STATUS_INITIAL,
	STATUS_OK,
	STATUS_ERR
};

enum {
	SCREEN_INIT,
	SCREEN_ERR,
	SCREEN_RUN,
	SCREEN_START,
	SCREEN_PAUSE,
	SCREEN_DEBUG,
	SCREEN_COURSE,
	SCREEN_PROC_END,
	SCREEN_END,
	SCREEN_FULL_END,
	SCREEN_DIAG,
	SCREEN_MEASURE,
};

enum cmd {
	CMD_PING,
	CMD_GET_PROC,
	CMD_SET_PROC,
	CMD_IN_DIAG,
	CMD_OUT_DIAG,
	CMD_SET_TEMP,
	CMD_SET_U1,
	CMD_SET_F1,
	CMD_SET_U2,
	CMD_SET_F2,
	CMD_SET_PROG,
	CMD_GET_DEVICE_ID,
	CMD_GET_TEMP,
	CMD_GET_CONFIG,
	CMD_SET_CONFIG,
	CMD_CLICK,
	CMD_GET_STATUS,
	CMD_GET_FW,
	CMD_END,
};

enum beep_type {
	BEEP_CLICK,
	BEEP_SPEAKER,
	BEEP_START,
	BEEP_ERR,
};

int screen = SCREEN_INIT;
int screen_change = 1;
int show_temp_blynk = 1;
int show_temp_state = 1;
bool P1meander_flg = true;
bool P2meander_flg = true;
bool P1_Pack_flg = true;
bool P2_Pack_flg = true;
bool P1_flg = true;
bool P2_flg = true;
int P1U = 0;
int P2U = 0;

#define SensorUpdateTime 1000	  // время опроса датчика в мс
#define korr 1000				  //
#define MaxPowerHeater 255		  // максимальная заданная мощность
#define KoeffRegTmpPr 0.1*korr 	  // пропорциональный коэффициент регулятора температуры
#define KoeffRegTmpInt 0.005*korr // интегральный коэффициент регулятора температуры
#define KoeffRegTmpDif 15*korr    // дифференцирующий коэффициент регулятора температуры
int32_t regTmpInt = 0; 			  // интегральное звено регулятора температуры
int32_t regTmpPr; 				// пропорциональное звено регулятора температуры
int32_t regTmpDif; 			    // дифференциальное звено регулятора температуры
int32_t regTmpErr; 		   	      // ошибка рассогласования температуры
int32_t regTmpErrPrev; 		    // предыдущая ошибка рассогласования температуры
bool click = false;

uint8_t readBuffer[100];
uint8_t writeBuffer[100];
uint8_t read_buffer_uart[100];
uint8_t write_buffer_uart[80];
uint8_t buffer[100];

xSemaphoreHandle screen_refresh;
xSemaphoreHandle sUart;
xSemaphoreHandle sPulse;
xSemaphoreHandle sHeater;
xSemaphoreHandle sDs;
xSemaphoreHandle sTemperatureUpdate;
xSemaphoreHandle sAdcDone;
char prog_str[6];

typedef struct {
	// char[6] temperature_str; // "nn °C"
	float temperature;
	uint8_t status;
	uint8_t state;
} dallas_t;

typedef struct {
	uint16_t val;
	uint8_t status;
	//uint8_t state;
} adc_t;

typedef struct {
	uint8_t status;
	uint8_t state;
} pid_t;

typedef struct {
	uint16_t val;
	uint8_t state;
} err_t;

typedef struct {
	uint16_t val;
	uint16_t min;
	uint16_t max;
} current_t;

typedef enum {
	CUR_UNDEF = 0,      /* значение вне рабочего диапазона */
	CUR_CURR_HIGH,      /* ток выше 600: шунт неисправен (проседает или оборван) */
	CUR_NO_DS_HEATER,   /* no-DS-heater: электрод греет */
	CUR_NO_DS_DONE,     /* no-DS-heater: регулятор отключил нагрев, электрод остывает */
} current_class_t;

typedef enum {
	WARN_NONE = 0,   /* предупреждения нет */
	WARN_SHUNT,      /* ток выше нормы: неисправен измерительный шунт */
	WARN_ADC,        /* ток выше нормы и неисправен канал АЦП */
	WARN_NO_HEATING  /* электроды не греются: проверить электроды */
} warn_kind_t;

typedef struct {
	const char *l1;   /* первая строка, CP1251 */
	const char *l2;   /* вторая строка, CP1251 */
	const char *en;   /* короткая надпись латиницей (экран измерений) */
} warn_text_t;

static const warn_text_t warn_texts[] = {
  { NULL,
	NULL,
	""   }, 	/* WARN_NONE       */

  { "\xcd\xc5\xc8\xd1\xcf\xd0\xc0\xc2\xc5\xcd\x20\xd8\xd3\xcd\xd2",
		  "",
		  "SHUNT FAULT"    }, 	/* WARN_SHUNT: НЕИСПРАВЕН ШУНТ */

  { "\xcd\xc5\xc8\xd1\xcf\xd0\xc0\xc2\xc5\xcd\x20\xc0\xd6\xcf",
		  "",
		  "ADC FAULT"      },	/* WARN_ADC:   НЕИСПРАВЕН АЦП */

  { "\xcf\xd0\xce\xc2\xc5\xd0\xdc\xd2\xc5\x20\xdd\xcb\xc5\xca\xd2\xd0\xce\xc4\xdb",
		  "",
		  "CHECK ELECTRODES" }	/* WARN_NO_HEATING: ПРОВЕРЬТЕ ЭЛЕКТРОДЫ */
};

typedef struct {
	uint8_t status;
	uint8_t state;
	err_t err;
	uint8_t power;
	current_t current;
	dallas_t dallas;
	adc_t adc;
	pid_t pid;
} heater_t;

/* Статистика измерений по электроду — инструмент определения порогов. */
typedef struct {
	uint16_t val;              /* последнее значение */
	uint16_t min;              /* минимум по текущей выборке */
	uint16_t max;              /* максимум по текущей выборке */
	uint16_t med;              /* медиана — по ней принимается решение */
	uint32_t sum;
	uint32_t sample_cnt;       /* всего замеров */
	uint32_t zero_cnt;         /* замеров с током ровно 0 */
	uint32_t low_cnt;          /* замеров с током 1..NO_DS_HEATER_CURR_MAX */
	uint32_t undef_cnt;        /* выборок, classified как плохие */
	uint32_t off_ms;           /* сколько миллисекунд ток НЕ был в рабочем
		                              диапазоне (электрод не греется). Сбрасывается
		                              только когда ток в норме. */
	current_class_t cls;       /* класс последней выборки */
	current_class_t prev_cls;  /* предыдущая — для фиксации переходов */
	bool trans;                /* класс изменился */
	/* Последний переход: когда электрод переключился, в какой класс
	   и при каком токе. Для нового типа это и есть признак
	   "нагрелся и отключился". */
	current_class_t trans_to;  /* в какой класс перешли */
	uint16_t trans_val;        /* ток в момент перехода */
	uint32_t trans_ms;         /* время перехода, мс от старта прибора */
	uint32_t hist[MEASURE_HIST_BUCKETS];
	uint16_t buf[MEASURE_SAMPLES];   /* текущая выборка */
} measure_t;

static measure_t meas1;
static measure_t meas2;
static uint16_t meas_bg;          /* фон в начале цикла */
static uint8_t measure_samples = MEASURE_SAMPLES;

typedef struct {
	uint8_t status;
	uint8_t state;
} pulse_t;

typedef struct {
	pulse_t pulse;
	heater_t heater;
} electrod_t;

typedef struct {
	uint8_t course;
	uint8_t state;
	uint8_t temperature;
	uint8_t prog_type;
	uint8_t u2;
	uint8_t f2;
	uint8_t u1;
	uint8_t f1;
	uint16_t time;
	uint8_t cnt;
} procedure_t;

typedef struct {
	uint8_t device_name[20];
	uint8_t device_uuid[36];
	uint8_t beep_type;
	uint8_t wifi_enable;
	uint8_t mqtt_psw[10];
	bool speeaker_enabled;
	bool debug_enabled;
	// нет гарантии что подключат два одинаковых электрода
	//uint8_t heater_type;
} config_t;

typedef struct {
    char lines[LOG_BUFFER_SIZE][64];
    int start_index;
    int count;
    int scroll_offset;
} LogBuffer;

LogBuffer debug_log = {0};
config_t config;
procedure_t proc;
electrod_t electrod1;
electrod_t electrod2;
uint16_t current_leak;
uint16_t adc_res[4];
procedure_t eeprom[7];
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ==================== 1. ИЗМЕРЕНИЕ ТОКА (новый слой) ==================== */

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);
uint16_t current_measurement(void);  // один замер канала АЦП (DMA+семафор)
static current_class_t current_classify(measure_t *m);
static const char *current_class_str(current_class_t c);
static warn_kind_t heat_warn_kind(const measure_t *m1, const measure_t *m2);
//static void heater_type_update(heater_t *e, current_class_t cls); // класс -> e->type
static uint16_t measure_median(const uint16_t *v, uint8_t n);
static uint16_t measure_avg(const measure_t *m);
static bool measure_electrode(uint8_t n, measure_t *m); // включить->выборка->статистика->класс->тип

/* ==================== 2. НАГРЕВАТЕЛИ (новый слой) ==================== */
static void heater_switch(uint8_t n, uint8_t on);
static void heater_all_off(void);
static void heater_short_protection(heater_t *e, uint16_t current); // КЗ: гасим, ERR_ON_MAX
static bool heater_leak_check(void);
static void check_heater(uint8_t n);

/* ==================== 3. ЭКРАН ==================== */
static void display_log(void);                           // экран лога
static void DrawWarning (void);                          // ВРЕМЕННО: токи и состояния в рабочем режиме
static void FillTriangle(void);
static void FillSpeeker(int enable);
static void DrawTemp(uint8_t type);                      // температура (электрод 1 — ds1820 один)
static void DrawTimeProc(void);
static void DrawStatusHeater(void);
static void ClearTimeProc(void);
static void screen_set(int new_screen);
static void DrawHist(const uint32_t *hist, int x0, int y0, int h);
static void DrawMeasure(void);

/* ==================== 4. ЗВУК ==================== */

static void beeep(int duration);                         // писк (блокирующий)
static void beep_(uint8_t type);                         // CLICK/SPEAKER/START/ERR

/* ==================== 5. FLASH-ХРАНИЛИЩЕ ==================== */

static void writeProcedure(void);                        //  курсы -> 0x080A0000
static void writeState(void);                            //  курс/сеанс -> 0x080E0000
static void procedure_init(void);
static void stateInit(void);
static void readProcedure(void);                         //  + валидация
static void readState(void);
static void readConfig(void);
static void writeConfig(void);                           //  -> 0x080C0000
static void InitNewProc(void);                           // параметры курса -> proc

/* ==================== 6. ПРОТОКОЛ: БУФЕРЫ И ПРИЁМ ==================== */

static void array_init(void);                            // USB
static void array_init_uart(void);                       // UART
static bool check_readBuffer(void);                      // НЕ ВЫЗЫВАЕТСЯ (мёртвая)
static uint8_t getWaitSize(uint8_t command);             // OOB при command==18
static uint8_t getByte(void);                            // маркер 0xFF + круговой DMA
static uint8_t read_command(void);                       //  поиск 0xFB
static bool read_uart(void);                             // разбор кадра UART (без таймаута)
static bool read_usb(void);                              // разбор кадра USB
static void sendBuffer(uint8_t size);
static uint8_t VCP_read(uint8_t *Buf, uint32_t Len);     // чтение из USB FIFO

/* ==================== 7. ПРОТОКОЛ: ОБРАБОТЧИКИ КОМАНД ==================== */

static uint8_t ping(uint8_t command);
static uint8_t get_proc(uint8_t command);
static uint8_t get_temp(uint8_t command);
static uint8_t get_device_id(uint8_t command);
static uint8_t get_config(uint8_t command);
static uint8_t set_config(uint8_t command);
static uint8_t set_proc(uint8_t command);
static uint8_t in_diag(uint8_t command);
static uint8_t out_diag(uint8_t command);
static uint8_t set_click(uint8_t command);
static uint8_t get_status(uint8_t command);
static uint8_t get_fw(uint8_t command);

/* ==================== 8. ИНИЦИАЛИЗАЦИЯ, ПИД, ПРОЧЕЕ ==================== */

static void device_init(void);                           // пины бипера/подсветки
static void electrod_init(void);
static void heater_test_and_detect(void);                           // самодиагностика: КЗ -> E1 -> E2 -> тип
static void pid_init(void);
static void pid_calc(void);                              // ПИД по температуре electrod1
static void proc_init(void);
static void add_debug_log(const char *format, ...);      // запись в кольцевой лог
static void prog2str(uint8_t prog);                      // "III"/"IV" для экрана

/* ==================== 9. ЗАДАЧИ И КОЛБЭКИ ==================== */

void StartDefaultTask(void const *argument);
void StartTask01(void const *argument);
void StartTask02(void const *argument);
void StartTask03(void const *argument);
void StartTask04(void const *argument);
void StartTask05(void const *argument);
void StartTask06(void const *argument);
void StartTask08(void const *argument);
void StartTask09(void const *argument);

void Callback01(void const *argument);
void Callback02(void const *argument);
void Callback03(void const *argument);
void Callback04(void const *argument);
void Callback05(void const *argument);
void Callback06(void const *argument);

void MX_FREERTOS_Init(void);
void vApplicationIdleHook(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);
void vApplicationGetIdleTaskMemory(StaticTask_t **, StackType_t **, uint32_t *);
void vApplicationGetTimerTaskMemory(StaticTask_t **, StackType_t **, uint32_t *);

/* Предупреждения — по-русски.
   Кириллица есть только в шрифтах проекта: GUI_FontCourierNew36_Bold_Cirillic
   (шаг символа 19 px), GUI_FontCourierNew47 (25 px) и
   GUI_FontCourierNew18_Bold_Cirillic (10 px) — последний сделан уменьшением
   36-пиксельного вдвое, в него надпись влезает в полосу над кружком.
   Строки записаны в кодировке CP1251, как остальные надписи экрана
   («Курс», «завершены»). Файл исходника в UTF-8, поэтому русский текст
   писать именно кодами — иначе на экране будет мусор. */
extern GUI_CONST_STORAGE GUI_FONT GUI_FontCourierNew36_Bold_Cirillic;
extern GUI_CONST_STORAGE GUI_FONT GUI_FontCourierNew22_Bold_Cirillic;


/* Геометрия надписи в шрифте Courier New 18: базовая линия на 13 px от
   верха строки, прописные занимают 10 px (краска с 3-го по 12-й ряд),
   шаг символа 10 px.
   Полоса 41..64 — под строкой статуса (краска до 36) и над кружком
   запуска (с 65); на финальных экранах — над заголовком (краска с 82).
   Полоса пуста, поэтому её можно чистить локально: экран не мигает. */
#define WARN_BAND_TOP    41   /* верх полосы */
#define WARN_BAND_BOT    64   /* низ полосы */
#define WARN_TEXT_Y      43   /* верх первой строки: краска 41..52 */
#define WARN_LINE_STEP   12   /* шаг между строками: краска 53..64 */

static void DrawWarning(void) {
	warn_kind_t kind;
	const warn_text_t *t;
	int x1, x2, w1, w2;
	int sx = GUI_GetScreenSizeX();
	static warn_kind_t warn_was = WARN_NONE;
	GUI_COLOR col;

	kind = heat_warn_kind(&meas1, &meas2);
	{
		if (kind != warn_was) {
			warn_was = kind;
			/* Надпись появилась, исчезла или сменилась — чистим ТОЛЬКО
			   полосу. Экран целиком не перерисовываем, поэтому не мигает. */
			col = GUI_GetColor();
			GUI_SetColor(GUI_DARKGREEN);
			GUI_FillRect(0, WARN_BAND_TOP, sx - 1, WARN_BAND_BOT);
			GUI_SetColor(col);
		}
	}
	if (kind == WARN_NONE) {
		return;                             /* предупреждения нет */
	}

	t = &warn_texts[kind];
	GUI_SetFont(&GUI_FontCourierNew22_Bold_Cirillic);
	GUI_SetColor(GUI_RED);
	w1 = GUI_GetStringDistX(t->l1);
	w2 = GUI_GetStringDistX(t->l2);
	x1 = (sx - w1) / 2;                      /* каждая строка по центру */
	x2 = (sx - w2) / 2;
	GUI_DispStringAt(t->l1, x1, WARN_TEXT_Y);
	GUI_DispStringAt(t->l2, x2, WARN_TEXT_Y + WARN_LINE_STEP);
	GUI_SetColor(GUI_WHITE);
}

//   иначе рамка останется на месте. */
//static void DrawWarning(void) {
//	char warn_buf[48];
//	const char *w;
//	int tw, x0;
//	int sx = GUI_GetScreenSizeX();
//	static uint8_t warn_was;
//
//	w = heat_warn_text(warn_buf, sizeof(warn_buf), &meas1, &meas2);
//	{
//		uint8_t warn_now = (w[0] != 0) ? 1 : 0;
//
//		if (warn_now != warn_was) {
//			warn_was = warn_now;
//			screen_change = 1;            /* экран перерисуется целиком */
//		}
//	}
//	if (w[0] != 0) {
//		GUI_SetFont(&GUI_Font20B_ASCII);
//		GUI_SetColor(GUI_RED);
//		tw = GUI_GetStringDistX(w);
//		x0 = (sx - (tw + 16)) / 2;
//		GUI_DrawRect(x0, 96, x0 + tw + 15, 96 + 30);
//		GUI_DispStringAt(w, x0 + 8, 102);
//	}
//}


// Функция добавления записи в лог
void add_debug_log(const char* format, ...) {
    va_list args;
    va_start(args, format);

    // Просто добавляем в следующую позицию
    int index = debug_log.count % LOG_BUFFER_SIZE;
    vsnprintf(debug_log.lines[index],
              sizeof(debug_log.lines[0]), format, args);

    va_end(args);

    debug_log.count++;
    if (debug_log.count > LOG_BUFFER_SIZE * 2) {
        // Предотвращаем переполнение счетчика
        debug_log.count = LOG_BUFFER_SIZE;
    }
}

void display_log() {
    GUI_SetFont(&GUI_Font6x8);
    GUI_SetColor(GUI_WHITE);
    int screenShiftY = 15;
    int y_pos = screenShiftY;

    int total_lines = debug_log.count;
    int lines_to_show = (total_lines > VISIBLE_LINES) ? VISIBLE_LINES : total_lines;
    int start_index = (total_lines > VISIBLE_LINES) ? (total_lines - VISIBLE_LINES) : 0;

    for (int i = 0; i < lines_to_show; i++) {
        int log_index = (start_index + i) % LOG_BUFFER_SIZE;
        GUI_DispStringAt(debug_log.lines[log_index], 10, y_pos + i * 12);
    }
}

void proc_init(void) {
	proc.state = STATE_INIT;
	proc.time = 0;
	proc.temperature = TEMPERATURE_MIN;
	proc.prog_type = 1;
	proc.u1 = 0;
	proc.f1 = 0;
	proc.u2 = 0;
	proc.f2 = 0;
}

static void buf_clear(void *b, uint16_t n, uint8_t fill) {
	memset(b, fill, n);
}

void array_init(void) {
	buf_clear((uint8_t*) &readBuffer, sizeof(readBuffer), 0x00);
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	buf_clear((uint8_t*) &buffer, sizeof(buffer), (uint8_t) 0x00);
}

void array_init_uart(void) {
	buf_clear((uint8_t*) &read_buffer_uart, sizeof(read_buffer_uart),  0xff);
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	buf_clear((uint8_t*) &buffer, sizeof(buffer), (uint8_t) 0x00);
}

void eeprom_init(void) {
	for (uint8_t i = 0; i < sizeof(eeprom) / sizeof(eeprom[0]); i++) {
		eeprom[i].temperature = TEMPERATURE_MIN;
		eeprom[i].prog_type = 1;
		eeprom[i].u1 = 0;
		eeprom[i].f1 = 1;
		eeprom[i].u2 = 0;
		eeprom[i].f2 = 1;
		eeprom[i].time = 0;
		eeprom[i].cnt = 0;
	}
}

void FillTriangle(void) {
	float y_lo = 110;
	float y_hi = 130;
	int x_max = 175;
	int x = 155;
	float kof = 0.5;
	while (x_max >= x) {
		GUI_DrawLine(x, (int) floor(y_lo), x, (int) floor(y_hi));
		x++;
		y_lo = y_lo + kof;
		y_hi = y_hi - kof;
	}
}

void FillSpeeker(int enable) {
	// рисуем динамик
	float y_hi = 40;
	float y_lo = 20;
	int x_hi = 175;
	int x = 160;
	float kof = 0.5;
	GUI_COLOR cur_color = GUI_GetColor();
	GUI_SetColor(GUI_DARKGREEN);
//	GUI_FillRect(130, 0, 190, 60);
	if (enable) {
		GUI_SetColor(cur_color);
	} else {
		GUI_SetColor(GUI_LIGHTGRAY);
//		GUI_SetColor(WHITE); //GUI_LIGHTGRAY);
	}
	GUI_FillRect(145, 20, 175, 40);
	while (x_hi >= x) {
		GUI_DrawLine(x, (int) floor(y_lo), x, (int) floor(y_hi));
		x++;
		y_lo = y_lo - kof;
		y_hi = y_hi + kof;
	}
//    if (!enable) {
//		GUI_SetColor(GUI_RED);
//		GUI_DrawLine (140, y_hi, x_hi+10, y_lo);
//		GUI_DrawLine (140+1, y_hi, x_hi+10+1, y_lo);
//    }
	GUI_SetColor(cur_color);
}

void DrawTemp(uint8_t type) {
	char str[12];
	(void) type;

	if ((electrod1.heater.status == STATUS_ERR)
			|| (electrod2.heater.status == STATUS_ERR)) {
		sprintf(str, "DEV FAULT");
		GUI_SetColor(GUI_RED);
		GUI_DispStringAt(str, 20, 200);
		GUI_SetColor(GUI_WHITE);
		return;
	}

	if ( show_temp_blynk == 1 ) {
		if (show_temp_state == 1) {
			sprintf(str, "\xcd\xc0\xc3\xd0\xc5\xc2");  // нагрев
			show_temp_state = 0;
		} else {
			sprintf(str, "      ");
			show_temp_state = 1;
		}
		GUI_DispStringAt(str, 20, 200);
	} else {
		show_temp_state = 1;
		sprintf(str, "\xcd\xc0\xc3\xd0\xc5\xc2");  // нагрев
		GUI_DispStringAt(str, 20, 200);
	}
}

void DrawTimeProc(void) {
	uint8_t minute;
	uint8_t sec;
	char str[10];
	// время процедуры
	minute = (int) floor(proc.time / 60);
	sec = (int) (proc.time - minute * 60);
	sprintf(str, "%02d:%02d", minute, sec);
	GUI_DispStringAt(str, 220, 200);
}

void ClearTimeProc(void) {
	char str[18];
	sprintf(str, "               ");
	GUI_DispStringAt(str, 220, 200);
}

void DrawStatusHeater(void) {
	// Статус нагревателя
	if ((electrod1.heater.status == STATUS_ERR)
			|| (electrod2.heater.status == STATUS_ERR)) {
		GUI_SetColor(GUI_RED);
		GUI_DispStringAt("!", 100, 10);
	} else {
		GUI_SetColor(GUI_DARKGREEN);
		GUI_DispStringAt("!", 100, 10);
	}
}

void beeep(int duration) {
	HAL_GPIO_WritePin(Buzz_GPIO_Port, Buzz_Pin, 1);
	if (config.beep_type == 0) {
		HAL_TIM_Base_Start_IT(&htim2);
		while (duration > 0) {
			duration--;
			osDelay(100);
		}
		HAL_TIM_Base_Stop_IT(&htim2);
	} else {
		HAL_TIM_Base_Stop_IT(&htim2);
		HAL_GPIO_WritePin(Beep1_GPIO_Port, Beep1_Pin, 1);
		HAL_GPIO_WritePin(Beep2_GPIO_Port, Beep2_Pin, 0);
		while (duration > 0) {
			duration--;
			osDelay(100);
		}
		HAL_GPIO_WritePin(Beep1_GPIO_Port, Beep1_Pin, 0);
		HAL_GPIO_WritePin(Beep2_GPIO_Port, Beep2_Pin, 0);
	}

	HAL_GPIO_WritePin(Beep1_GPIO_Port, Beep1_Pin, 1);
	HAL_GPIO_WritePin(Beep2_GPIO_Port, Beep2_Pin, 0);
	while (duration > 0) {
		duration--;
		osDelay(100);
	}
	HAL_GPIO_WritePin(Beep1_GPIO_Port, Beep1_Pin, 0);
	HAL_GPIO_WritePin(Beep2_GPIO_Port, Beep2_Pin, 0);
	HAL_GPIO_WritePin(Buzz_GPIO_Port, Buzz_Pin, config.speeaker_enabled);
}

void beep_(uint8_t type) {

	if (type == BEEP_CLICK) {
		beeep(10);
	} else if (type == BEEP_SPEAKER) {
		beeep(10);
	} else if (type == BEEP_START) {
		beeep(25);
	} else if (type == BEEP_ERR) {
		beeep(10);
		osDelay(500);
		beeep(10);
		osDelay(500);
		beeep(10);
		osDelay(5000);
	}
}

void screen_set(int new_screen) {
	if (screen != new_screen) {
		screen_change = 1;
		screen = new_screen;
	}
}

void writeProcedure(void) {
	uint32_t address = 0x080A0000;
	// Стереть секторы
	// Стираем память
	HAL_FLASH_Unlock();
	__HAL_FLASH_CLEAR_FLAG(
			FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
	FLASH_Erase_Sector(FLASH_SECTOR_9, VOLTAGE_RANGE_3);
	osDelay(100);
	// запись температуры
	HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[0].temperature);
	for (uint8_t i = 1; i < sizeof(eeprom) / sizeof(eeprom[0]); i++) {
		//Записываем в память значение
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[i].prog_type);
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[i].u1);
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[i].f1);
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[i].u2);
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[i].f2);
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[i].time);
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, eeprom[i].cnt);
	}
	HAL_FLASH_Lock();
}

void writeState(void) {
	uint32_t address = 0x080E0000;
	HAL_FLASH_Unlock();
	__HAL_FLASH_CLEAR_FLAG(
			FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
	FLASH_Erase_Sector(FLASH_SECTOR_11, VOLTAGE_RANGE_3);
	osDelay(100);
	// запись текущего курса
	HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, proc.course);
	// запись текущего сеанса
	HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, proc.cnt);
	// запись текущего времени
	HAL_FLASH_Lock();
	osDelay(100);
}

void procedure_init(void) {
	eeprom_init();
	writeProcedure();
}

void stateInit(void) {
	proc.course = 1;
	proc.cnt = 0;
	writeState();
}

void readProcedure(void) {
	eeprom_init();
	uint8_t err = 0;
	uint32_t address = 0x080A0000;
	eeprom[0].temperature = *(uint8_t*) (address++);
	if (eeprom[0].temperature > TEMPERATURE_MAX) {
		eeprom[0].temperature = TEMPERATURE_MIN;
		err = 1;
	}
	for (uint8_t i = 1; i < sizeof(eeprom) / sizeof(eeprom[0]); i++) {
		eeprom[i].prog_type = *(uint8_t*) (address++);
		eeprom[i].u1 = *(uint8_t*) (address++);
		eeprom[i].f1 = *(uint8_t*) (address++);
		eeprom[i].u2 = *(uint8_t*) (address++);
		eeprom[i].f2 = *(uint8_t*) (address++);
		eeprom[i].time = *(uint8_t*) (address++);
		eeprom[i].cnt = *(uint8_t*) (address++);
		if (eeprom[i].prog_type > prog_count) {
			eeprom[i].prog_type = prog_count;
			err = 1;
		}
		if (eeprom[i].u2 > 40) {
			eeprom[i].u2 = 0;
			err = 1;
		}
		if (eeprom[i].f2 > 25) {
			eeprom[i].f2 = 0;
			err = 1;
		}
		if (eeprom[i].u1 > 40) {
			eeprom[i].u1 = 0;
			err = 1;
		}
		if (eeprom[i].f1 > 70) {
			eeprom[i].f1 = 0;
			err = 1;
		}
		if (eeprom[i].cnt > 200) {
			eeprom[i].cnt = 0;
			err = 1;
		}
	}
	if (err == 1) {
		procedure_init();
		stateInit();
	}
}

void readState(void) {
	readProcedure();
	uint32_t address = 0x080E0000;
	// чтение текущего курса
	proc.course = *(uint8_t*) (address++);
	if (proc.course > COURSE_COUNT)
		proc.course = 1;
	if (proc.course == 0)
		proc.course = 1;
	// чтение текущего сеанса
	proc.cnt = *(uint8_t*) (address++);
	if (proc.cnt > 200)
		proc.cnt = eeprom[proc.course].cnt;
}

void readConfig(void) {
	uint32_t address = 0x080C0000;
	// чтение типа бипера
	config.beep_type = *(uint8_t*) (address++);
	if (config.beep_type == 255)
		config.beep_type = 0;
	// чтение  config
	config.wifi_enable = *(uint8_t*) (address++);
	// запись device_uuid
	for (uint8_t i = 0; i < 36; i++) {
		config.device_uuid[i] = *(uint8_t*) (address++);
	}
	for (uint8_t i = 0; i < 10; i++) {
		config.mqtt_psw[i] = *(uint8_t*) (address++);
	}
	for (uint8_t i = 0; i < 20; i++) {
		config.device_name[i] = *(uint8_t*) (address++);
	}
	config.speeaker_enabled = true;
	config.debug_enabled = false;
}

void writeConfig(void) {
	uint32_t address = 0x080C0000;
	// Стереть секторы
	// Стираем память
	HAL_FLASH_Unlock();
	__HAL_FLASH_CLEAR_FLAG(
			FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
	FLASH_Erase_Sector(FLASH_SECTOR_10, VOLTAGE_RANGE_3);
	// HAL_Delay(100);
	osDelay(100);
	// запись config
	// запись типа бипера
	HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, config.beep_type);
	HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, config.wifi_enable);
	// запись device_uuid
	for (uint8_t i = 0; i < 36; i++) {
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, config.device_uuid[i]);
	}
	for (uint8_t i = 0; i < 10; i++) {
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, config.mqtt_psw[i]);
	}
	// запись имени прибора
	for (uint8_t i = 0; i < 20; i++) {
		HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, config.device_name[i]);
	}
	HAL_FLASH_Lock();
}

void InitNewProc(void) {
	// чтение температуры
	proc.temperature = eeprom[0].temperature;
	if (proc.temperature > TEMPERATURE_MAX) {
		proc.temperature = TEMPERATURE_MIN;
	}
	// чтение номера программы
	proc.prog_type = eeprom[proc.course].prog_type;
	if (proc.prog_type > prog_count) {
		proc.prog_type = prog_count;
	}
	// чтение текущего времени
	proc.time = eeprom[proc.course].time * 60;
	if (proc.time > 99 * 60) {
		proc.time = 99 * 60;
	}
	proc.u1 = eeprom[proc.course].u1;
	if (proc.u1 > 40) {
		proc.u1 = 40;
	}
	proc.f1 = eeprom[proc.course].f1;
	if (proc.f1 > 70) {
		proc.f1 = 70;
	}
	proc.u2 = eeprom[proc.course].u2;
	if (proc.u2 > 40) {
		proc.u2 = 40;
	}
	proc.f2 = eeprom[proc.course].f2;
	if (proc.f2 > 25) {
		proc.f2 = 25;
	}
	if (proc.cnt > 200) {
		proc.cnt = 1;
	}
}

void device_init(void) {
	HAL_GPIO_WritePin(Beep1_GPIO_Port, Beep1_Pin, 1);
	HAL_GPIO_WritePin(Beep2_GPIO_Port, Beep2_Pin, 0);
	HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, 1);
	HAL_GPIO_WritePin(Buzz_GPIO_Port, Buzz_Pin, 1);
}

uint8_t getWaitSize(uint8_t command) {
	static uint8_t size_in[] = { 4, 4, 47, 10, 4, 5, 5, 5, 5, 5, 5, 4, 4, 4, 72,
			4, 4, 4 };
	if (command > sizeof(size_in))
		return 0;
	return size_in[command];
}

uint8_t getByte(void) {
	static uint8_t uartCnt = 0;
	uint8_t ret;
//	while(read_buffer_uart[uartCnt] == 0xff) HAL_Delay(1);
	while (read_buffer_uart[uartCnt] == 0xff)
		osDelay(1);
	ret = read_buffer_uart[uartCnt];
	read_buffer_uart[uartCnt++] = 0xff;
	if (uartCnt == sizeof(read_buffer_uart))
		uartCnt = 0;
	return ret;
}

void sendBuffer(uint8_t size) {
	// передача в прибор
	CDC_Transmit_FS((uint8_t*) &writeBuffer, size);
	HAL_UART_Transmit(&huart1, (uint8_t*) &writeBuffer, size, size * 2);
}

uint8_t ping(uint8_t command) {
	uint8_t idx = 0;
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = 0x01;
	writeBuffer[idx++] = 0x01;
	writeBuffer[idx++] = 0xfe;
	return idx;
}

uint8_t get_proc(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	readProcedure();
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = eeprom[0].temperature;
	for (uint8_t i = 1; i < sizeof(eeprom) / sizeof(eeprom[0]); i++) {
		writeBuffer[idx++] = eeprom[i].prog_type;
		writeBuffer[idx++] = eeprom[i].u1;
		writeBuffer[idx++] = eeprom[i].f1;
		writeBuffer[idx++] = eeprom[i].u2;
		writeBuffer[idx++] = eeprom[i].f2;
		writeBuffer[idx++] = eeprom[i].time;
		writeBuffer[idx++] = eeprom[i].cnt;
	}
	writeBuffer[idx++] = proc.course;
	writeBuffer[idx++] = proc.cnt;
	for (uint8_t i = 1; i < idx; i++) {
		crc += writeBuffer[i];
	}
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	return idx;
}

uint8_t get_temp(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	crc = proc.temperature;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = proc.temperature;
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	return idx;
}

uint8_t get_device_id(uint8_t command) {
	// Чтение device id
	uint8_t idx = 0, crc = 0;
	static volatile uint32_t *UniqueID = (uint32_t*) 0x1FFF7A10;
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	for (uint8_t i = 0; i < 12; i++)
		writeBuffer[idx++] = UniqueID[i];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	return idx;
}

uint8_t get_config(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	readConfig();
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = config.beep_type;
	writeBuffer[idx++] = config.wifi_enable;
	for (uint8_t i = 0; i < 36; i++)
		writeBuffer[idx++] = config.device_uuid[i];
	for (uint8_t i = 0; i < 10; i++)
		writeBuffer[idx++] = config.mqtt_psw[i];
	for (uint8_t i = 0; i < 20; i++)
		writeBuffer[idx++] = config.device_name[i];
	for (uint8_t i = 0; i < strlen(fw); i++)
		writeBuffer[idx++] = fw[i];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	device_init();
	return idx;
}

uint8_t set_config(uint8_t command) {
	uint8_t idx = 0;
	writeBuffer[0] = 0xfb;
	writeBuffer[1] = command;
	config.beep_type = buffer[idx++];
	config.wifi_enable = buffer[idx++];
	for (uint8_t i = 0; i < 36; i++)
		config.device_uuid[i] = buffer[idx++];
	for (uint8_t i = 0; i < 10; i++)
		config.mqtt_psw[i] = buffer[idx++];
	for (uint8_t i = 0; i < 20; i++)
		config.device_name[i] = buffer[idx++];
	writeConfig();
	writeBuffer[2] = command;
	writeBuffer[3] = 0xfe;
	xSemaphoreGive(sPulse);
	return 4;
}

uint8_t set_proc(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[0] = 0xfb;
	writeBuffer[1] = command;
	eeprom[0].temperature = buffer[idx++];
	for (uint8_t i = 1; i < sizeof(eeprom) / sizeof(eeprom[0]); i++) {
		eeprom[i].course = i;
		eeprom[i].prog_type = buffer[idx++];
		eeprom[i].u1 = buffer[idx++];
		eeprom[i].f1 = buffer[idx++];
		eeprom[i].u2 = buffer[idx++];
		eeprom[i].f2 = buffer[idx++];
		eeprom[i].time = buffer[idx++];
		eeprom[i].cnt = buffer[idx++];
	}
	crc = command;
	writeBuffer[2] = crc & 0x7f;
	writeBuffer[3] = 0xfe;
	writeProcedure();
	proc.course = 1;
	proc.cnt = eeprom[proc.course].cnt;
	InitNewProc();
	writeState();
	proc.state = STATE_INIT;
	screen_set(SCREEN_INIT);
	xSemaphoreGive(sPulse);
	return 4;
}

uint8_t in_diag(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	proc.temperature = buffer[0];
	proc.u1 = buffer[1];
	proc.f1 = buffer[2];
	proc.u2 = buffer[3];
	proc.f2 = buffer[4];
	proc.prog_type = buffer[5];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	proc.state = STATE_DIAG;
	screen_set(SCREEN_DIAG);
	xSemaphoreGive(screen_refresh);
	xSemaphoreGive(sPulse);
	return idx;
}

uint8_t out_diag(uint8_t command) {
	//Завершение режима настройки
	uint8_t idx = 0, crc = 0;
	readState();
	InitNewProc();
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	proc.state = STATE_INIT;
	screen_set(SCREEN_INIT);
	xSemaphoreGive(screen_refresh);
	xSemaphoreGive(sPulse);
	return idx;
}

uint8_t set_click(uint8_t command) {
	uint8_t idx = 0;
	click = true;
	buf_clear((uint8_t*) &writeBuffer, sizeof(writeBuffer), 0x00);
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = 00;
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = 0xfe;
	return idx;
}

uint8_t get_status(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = screen;
	writeBuffer[idx++] = proc.course;
	writeBuffer[idx++] = proc.cnt;
	writeBuffer[idx++] = proc.time;
	writeBuffer[idx++] = proc.temperature;
	writeBuffer[idx++] = proc.prog_type;
	writeBuffer[idx++] = proc.u1;
	writeBuffer[idx++] = proc.f1;
	writeBuffer[idx++] = proc.u2;
	writeBuffer[idx++] = proc.f2;
	writeBuffer[idx++] = electrod1.heater.dallas.status;
	writeBuffer[idx++] = electrod1.heater.dallas.temperature;
	writeBuffer[idx++] = electrod1.heater.status;
	writeBuffer[idx++] = electrod1.pulse.state;
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	return idx;
}

uint8_t get_fw(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;

	// Копируем символы строки
	for (uint8_t i = 0; i < strlen(fw); i++) {
		writeBuffer[idx++] = fw[i];
	}
	// Если принимающей стороне нужен '\0' (как было при sizeof), раскомментируйте строку ниже:
	writeBuffer[idx++] = '\0';

	// Считаем CRC ровно ОДИН раз
	for (uint8_t i = 1; i < idx; i++) {
		crc += writeBuffer[i];
	}

	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	return idx;
}

bool check_readBuffer(void) {
	uint8_t count = 0;
	for (uint8_t i = 0; i < sizeof(readBuffer); i++) {
		if (readBuffer[i] == 0xfb)
			count++;
	}
	if (count > 1) {
		buf_clear((uint8_t*) &readBuffer, sizeof(readBuffer), 0x00);
		return false;
	}
	return true;
}

uint8_t read_command() {
	uint8_t ch = 0x00;
	ch = getByte();
	while (true) {
		if (ch != 0xfb) {
			ch = getByte();
			continue;
		}
		ch = getByte();
		return ch;
	}
}

static uint8_t set_param(uint8_t command, uint8_t *dst, bool pulse) {
	uint8_t idx = 0, crc = 0;

	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	*dst = buffer[0];
	for (uint8_t i = 1; i < idx; i++) {
		crc += writeBuffer[i];
	}
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;

	xSemaphoreGive(screen_refresh);
	if (pulse) {
		xSemaphoreGive(sPulse);
	}
	return idx;
}

bool read_uart(void) {
	// read cmd
	uint8_t command, buffer_size, size = 0, crc = 0, crc_calc = 0,
			cancel = 0xfc;
	buf_clear((uint8_t*) &buffer, sizeof(buffer), (uint8_t) 0x00);
	command = read_command();
	buffer_size = getWaitSize(command);
	crc_calc = command;
	for (uint8_t i = 0; i < buffer_size - 4; i++) {
		buffer[i] = getByte();
		crc_calc += buffer[i];
	}
	crc = getByte();
	if (getByte() != 0xfe) {
		HAL_UART_Transmit(&huart1, &cancel, 1, 10);
		return false;
	}
	crc_calc = crc_calc & 0x7f;
	if (crc != crc_calc) {
		HAL_UART_Transmit(&huart1, &cancel, 1, 10);
		return false;
	}
	switch (command) {
	case CMD_PING:          size = ping(command);          break;
	case CMD_GET_PROC:      size = get_proc(command);      break;
	case CMD_SET_PROC:      size = set_proc(command);      break;
	case CMD_IN_DIAG:       size = in_diag(command);       break;
	case CMD_OUT_DIAG:      size = out_diag(command);      break;
	case CMD_SET_TEMP:      size = set_param(command, &proc.temperature, false); break;
	case CMD_SET_U1:        size = set_param(command, &proc.u1,   true);  break;
	case CMD_SET_F1:        size = set_param(command, &proc.f1,   true);  break;
	case CMD_SET_U2:        size = set_param(command, &proc.u2,   true);  break;
	case CMD_SET_F2:        size = set_param(command, &proc.f2,   true);  break;
	case CMD_SET_PROG:      size = set_param(command, &proc.prog_type, true); break;
	case CMD_GET_DEVICE_ID: size = get_device_id(command); break;
	case CMD_GET_TEMP:      size = get_temp(command);      break;
	case CMD_GET_CONFIG:    size = get_config(command);    break;
	case CMD_SET_CONFIG:    size = set_config(command);    break;
	case CMD_CLICK:         size = set_click(command);     break;
	case CMD_GET_STATUS:    size = get_status(command);    break;
	case CMD_GET_FW:        size = get_fw(command);        break;
	default:
		return false;                   /* неизвестная команда */
	}
	sendBuffer(size);
	return true;

}

bool read_usb(void) {
	// read cmd
	uint8_t command, buffer_size, size = 0, crc = 0, crc_calc = 0,
			cancel = 0xfc, idx;
	buf_clear((uint8_t*) &buffer, sizeof(buffer), (uint8_t) 0x00);
	command = readBuffer[1];
	buffer_size = getWaitSize(command);
	crc_calc = command;
	idx = 0;
	for (uint8_t i = 2; i < buffer_size - 2; i++) {
		buffer[idx++] = readBuffer[i];
		crc_calc += readBuffer[i];
	}
	crc = readBuffer[buffer_size - 2];
	if (readBuffer[buffer_size - 1] != 0xfe) {
		CDC_Transmit_FS(&cancel, 1);
		return false;
	}
	crc_calc = crc_calc & 0x7f;
	if (crc != crc_calc) {
		CDC_Transmit_FS(&cancel, 1);
		return false;
	}

	switch (command) {
	case CMD_PING:          size = ping(command);          break;
	case CMD_GET_PROC:      size = get_proc(command);      break;
	case CMD_SET_PROC:      size = set_proc(command);      break;
	case CMD_IN_DIAG:       size = in_diag(command);       break;
	case CMD_OUT_DIAG:      size = out_diag(command);      break;
	case CMD_SET_TEMP:      size = set_param(command, &proc.temperature, false); break;
	case CMD_SET_U1:        size = set_param(command, &proc.u1,   true);  break;
	case CMD_SET_F1:        size = set_param(command, &proc.f1,   true);  break;
	case CMD_SET_U2:        size = set_param(command, &proc.u2,   true);  break;
	case CMD_SET_F2:        size = set_param(command, &proc.f2,   true);  break;
	case CMD_SET_PROG:      size = set_param(command, &proc.prog_type, true); break;
	case CMD_GET_DEVICE_ID: size = get_device_id(command); break;
	case CMD_GET_TEMP:      size = get_temp(command);      break;
	case CMD_GET_CONFIG:    size = get_config(command);    break;
	case CMD_SET_CONFIG:    size = set_config(command);    break;
	case CMD_CLICK:         size = set_click(command);     break;
	case CMD_GET_STATUS:    size = get_status(command);    break;
	case CMD_GET_FW:        size = get_fw(command);        break; // в исходной версии не было todo
	default:
		return false;                   /* неизвестная команда */
	}
	sendBuffer(size);
	return true;
}

void pid_init(void) {
	proc.temperature = TEMPERATURE_MIN;
	regTmpInt = 0;          // интегральное звено регулятора температуры
	regTmpPr = 0; 	  	    // пропорциональное звено регулятора температуры
	regTmpDif = 0; 			// дифференциальное звено регулятора температуры
	regTmpErr = 0; 		    // ошибка рассогласования температуры
	regTmpErrPrev = 0; 	    // предыдущая ошибка рассогласования температуры
	electrod1.heater.power = 5;
	electrod2.heater.power = 5;
}

void pid_calc(void) {
	int CalcPowerHeater = 0; 	    // Текущая мощность нагревателя
	regTmpErr = (proc.temperature * 10
			- (int32_t) (electrod1.heater.dallas.temperature * 10)); // вычисление ошибки рассогласования
	regTmpInt = regTmpInt + regTmpErr * KoeffRegTmpInt; // интегральная часть
	if (regTmpInt > MaxPowerHeater * korr)
		regTmpInt = MaxPowerHeater * korr;     			// ограничение сверху
	if (regTmpInt < 0)
		regTmpInt = 0;                                      // ограничение снизу
	regTmpPr = regTmpErr * KoeffRegTmpPr; 			// пропорциональная часть
	regTmpDif = (regTmpErr - regTmpErrPrev) * KoeffRegTmpDif; // дифференцирующая часть
	regTmpErrPrev = regTmpErr; 					// перегрузка предыдущей ошибки
	CalcPowerHeater = (regTmpInt + regTmpPr + regTmpDif) / korr;// сумма составляющих
	if (CalcPowerHeater > MaxPowerHeater)
		CalcPowerHeater = MaxPowerHeater; 				// ограничение сверху
	if (CalcPowerHeater < 0)
		CalcPowerHeater = 0;                    			// ограничение снизу
	if (regTmpErr < -20)
		CalcPowerHeater = 0;

	electrod1.heater.power = CalcPowerHeater;
	electrod2.heater.power = CalcPowerHeater;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	if (hadc->Instance != ADC1) {
			return;
	}

	BaseType_t hp = pdFALSE;
	xSemaphoreGiveFromISR(sAdcDone, &hp);
	portYIELD_FROM_ISR(hp);       /* сразу переключиться на задачу */
}

/* КЛАСС ТОКА И СОСТОЯНИЕ ОСТЫВАНИЯ — единственное место в проекте, где
   меняется класс и счётчик остывания. Экран и лог только читают.
   Класс решается здесь и сразу, с учётом предыдущего состояния:
   ничего не назначается «назад».

   Переходы:
     CUR_NO_DS_DONE — только из CUR_NO_DS_HEATER (нагрев закончился);
     CUR_UNDEF      — из CUR_NO_DS_DONE после минуты без тока,
                      либо стартовое значение (ток ещё не нормализовался);
     выход из CUR_UNDEF — только в CUR_NO_DS_HEATER (ток вернулся в норму). */
static current_class_t current_classify(measure_t *m) {
	current_class_t prev = m->cls;   /* состояние до этого такта */

	if (m->med > NO_DS_HEATER_CURR_MAX) {
		m->cls = CUR_CURR_HIGH;        /* ток выше нормы — шунт неисправен */

	} else if (m->med >= NO_DS_HEATER_CURR_MIN) {
		m->cls = CUR_NO_DS_HEATER;     /* электрод греет (400…650) */
		m->off_ms = 0;                 /* нагрев пошёл — счётчик сброс */

	} else {
		/* Тока нет (0…20) или тока мало (21…399) — остывание. */
		if (prev == CUR_NO_DS_HEATER) {
			/* Нагрев только что закончился — первая секунда остывания */
			m->cls = CUR_NO_DS_DONE;
			m->off_ms = 1000;

		} else if (prev == CUR_NO_DS_DONE) {
			/* Остывание продолжается. Минута без тока — электродов нет. */
			m->off_ms += 1000;         /* цикл замера — раз в секунду */
			if (m->off_ms >= (uint32_t) HEATER_NO_ELECTRODE_S * 1000U) {
				m->cls = CUR_UNDEF;    /* минута без тока — электродов нет */
			} else {
				m->cls = CUR_NO_DS_DONE;       /* остывание */
			}

		} else {
			/* prev == CUR_UNDEF: электродов нет (или при включении, пока
			   ток не нормализовался) — держим состояние, счётчик стоит. */
			m->cls = CUR_UNDEF;
		}
	}

	m->prev_cls = prev;
	m->trans = (m->cls != m->prev_cls);
	if (m->cls == CUR_UNDEF) {
		m->undef_cnt++;
	}
	return m->cls;
}

static const char *current_class_str(current_class_t c) {

	switch (c) {
	case CUR_CURR_HIGH: 	return "bad shunt";
	case CUR_NO_DS_HEATER: 	return "heating";
	case CUR_NO_DS_DONE: 	return "cooling";
	case CUR_UNDEF: 		return "undef";
	default: 			   	return "?";
	}
}

/* Опорный канал VREFINT при VDDA = 3.3 В даёт около 1500
   (1.2 В / 3.3 В * 4095). 0 или предел АЦП — АЦП неисправен,
   и тогда дело не в шунте. */
static bool adc_is_ok(void) {
	uint16_t vref = adc_res[2];

	return (vref > 1000) && (vref < 2500);
}

/* Какое предупреждение показывать. Текст не возвращаем — его выбирает
   вызывающий по виду предупреждения (см. таблицу warn_texts).
   Предупреждение «электроды не греются» живёт, пока хотя бы один электрод
   ждёт тока больше 15 с; на 60-й секунде электрод уходит в CUR_UNDEF —
   предупреждение исчезает само. */
static warn_kind_t heat_warn_kind(const measure_t *m1, const measure_t *m2) {

	uint32_t off1 = m1->off_ms;
	uint32_t off2 = m2->off_ms;

	if ((m1->cls == CUR_CURR_HIGH) || (m2->cls == CUR_CURR_HIGH)) {
		return adc_is_ok() ? WARN_SHUNT : WARN_ADC;
	}
	if (((m1->cls == CUR_NO_DS_DONE)
				&& (off1 >= (uint32_t) HEATER_COOL_WARN_S * 1000U))
			|| ((m2->cls == CUR_NO_DS_DONE)
				&& (off2 >= (uint32_t) HEATER_COOL_WARN_S * 1000U))) {
		return WARN_NO_HEATING;
	}
	return WARN_NONE;
}
//static const char *heat_warn_text(char *buf, uint32_t n,
//		const measure_t *m1, const measure_t *m2) {
//
//	uint32_t off1 = m1->off_ms;
//	uint32_t off2 = m2->off_ms;
//
//	if ((m1->cls == CUR_CURR_HIGH) || (m2->cls == CUR_CURR_HIGH)) {
//		if (adc_is_ok()) {
//			snprintf(buf, n, "%s", "SHUNT FAULT");
//		} else {
//			snprintf(buf, n, "%s", "ADC FAULT");
//		}
//	} else if (((m1->cls == CUR_NO_DS_DONE)
//				&& (off1 >= (uint32_t) HEATER_COOL_WARN_S * 1000U))
//			|| ((m2->cls == CUR_NO_DS_DONE)
//				&& (off2 >= (uint32_t) HEATER_COOL_WARN_S * 1000U))) {
//		/* Предупреждение живёт, пока хотя бы один электрод ждёт тока
//		   больше 15 с. На 60-й секунде электрод уходит в CUR_UNDEF —
//		   предупреждение исчезает само. */
//		snprintf(buf, n, "%s", "CHECK ELECTRODES");
//	} else {
//		buf[0] = 0;
//	}
//
//	return buf;
//}


/* Медиана выборки — устойчива к единичным провалам. */
static uint16_t measure_median(const uint16_t *v, uint8_t n) {
	uint16_t tmp[MEASURE_SAMPLES];
	uint8_t i, j;

	if (n == 0) {
		return 0;
	}
	for (i = 0; i < n; i++) {
		tmp[i] = v[i];
	}
	for (i = 1; i < n; i++) {                  /* сортировка вставками */
		uint16_t key = tmp[i];
		for (j = i; j > 0 && tmp[j - 1] > key; j--) {
			tmp[j] = tmp[j - 1];
		}
		tmp[j] = key;
	}
	return tmp[n / 2];
}

static uint16_t measure_avg(const measure_t *m) {
	if (m->sample_cnt == 0) {
		return 0;
	}
	return (uint16_t) (m->sum / m->sample_cnt);
}

/* ---------- Слой 1: Измерение тока ---------- */
/* Признак достоверности последнего замера АЦП. */
static bool current_ok;

/* Измерить ток в общем канале ADC1_IN5.
   Про электроды ничего не знает: канал-то один общий.
   Признак достоверности — в current_ok. */
uint16_t current_measurement(void) {
	(void) xSemaphoreTake(sAdcDone, 0);      /* сбросить хвостовой токен */

	if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *) adc_res, 4) != HAL_OK) {
		current_ok = false;
		return 0;
	}

	if (xSemaphoreTake(sAdcDone, pdMS_TO_TICKS(50)) != pdTRUE) {
		HAL_ADC_Stop_DMA(&hadc1);
		current_ok = false;
		return 0;
	}

	HAL_ADC_Stop_DMA(&hadc1);
	current_ok = true;
	return (uint16_t) adc_res[0];
}

/* ---------- Слой 2: только пины, без измерений ---------- */
static void heater_switch(uint8_t n, uint8_t on) {
	if (n == 1) {
		HAL_GPIO_WritePin(Heater1_GPIO_Port, Heater1_Pin,
				on ? GPIO_PIN_SET : GPIO_PIN_RESET);
		electrod1.heater.state = on ? STATE_ON : STATE_OFF;
	} else if (n == 2) {
		HAL_GPIO_WritePin(Heater2_GPIO_Port, Heater2_Pin,
				on ? GPIO_PIN_SET : GPIO_PIN_RESET);
		electrod2.heater.state = on ? STATE_ON : STATE_OFF;
	}
}

/* ---------- Слой 3: включение с измерением ---------- */
/* Аварийный предел тока: выше — короткое замыкание.
   Общий для обоих типов: это катастрофический уровень (ток замыкания
   примерно как у DS-heater, ≈500 и выше). Более мелкие отклонения
   (например ток выше 20 у no-DS-heater) аварийными не являются. */

/* Выключить оба и измерить ток утечки (контроль КЗ) */
static void heater_all_off (void) {
	heater_switch(1, 0);
	heater_switch(2, 0);
}

/* Выключить оба и измерить ток утечки (контроль КЗ) */


/* После КЗ нагрев не возобновляем — строго до перезагрузки прибора.
   Флаг статический: обнуляется только при старте, сбросить его в
   рабочем режиме нельзя. */
static bool heater_blocked;
/* Аварийное отключение при КЗ — действия как в исходном коде:
   гасим нагреватели, STATUS_ERR, ERR_ON_MAX, err.val = измеренный ток. */
static void heater_short_protection(heater_t *e, uint16_t current) {
	heater_all_off();

	e->status = STATUS_ERR;
	e->err.state = ERR_ON_MAX;
	e->err.val = current;

	// heater_blocked = true;                 /* ← нагрев больше не включаем */

	add_debug_log("SHORT: I=%u", current);
	xSemaphoreGive(screen_refresh);
}

static bool measure_electrode(uint8_t n, measure_t *m) {
	uint16_t v;
	uint16_t bucket;
	uint8_t cnt = 0;
	heater_t *e = (n == 1) ? &electrod1.heater : &electrod2.heater;

	if (n == 1) {
		heater_switch(2, 0);//heater2_switch(0);            /* второй электрод выключен */
		heater_switch(1, 1); // heater1_switch(1);
	} else if (n == 2) {
		heater_switch(1, 0); //heater1_switch(0);
		heater_switch(2, 1); //heater2_switch(1);
	} else {
		return false;
	}
	osDelay(HEATER_SETTLE_MS);        /* пауза на установление тока */

	m->zero_cnt = 0;
	m->low_cnt = 0;

	for (uint8_t i = 0; (i < measure_samples) && (i < MEASURE_SAMPLES); i++) {
		v = current_measurement();

		m->buf[cnt++] = v;
		m->sample_cnt++;
		m->sum += v;

		if (cnt == 1) {
			m->val = v;
			m->min = v;
			m->max = v;
		} else {
			if (v < m->min) {
				m->min = v;
			}
			if (v > m->max) {
				m->max = v;
			}
			m->val = v;
		}

		/* 0 и "малый ток no-DS-heater" в гистограмме попадают в одну
		   корзину — считаем их отдельно */
		if (v == 0) {
			m->zero_cnt++;
		} else if (v <= NO_DS_HEATER_CURR_MAX) {
			m->low_cnt++;
		}

		bucket = v / MEASURE_HIST_WIDTH;
		if (bucket >= MEASURE_HIST_BUCKETS) {
			bucket = MEASURE_HIST_BUCKETS - 1;
		}
		m->hist[bucket]++;

		osDelay(MEASURE_SAMPLE_GAP_MS);
	}

	m->med = measure_median(m->buf, cnt);
	current_classify(m);

	/* Окно накопления гистограммы */
	if (m->sample_cnt >= (uint32_t) (MEASURE_SAMPLES * HIST_WINDOW_S)) {
		for (uint8_t b = 0; b < MEASURE_HIST_BUCKETS; b++) {
			m->hist[b] = 0;
		}
		m->sample_cnt = 0;
		m->sum = 0;
	}

	/* Результат, статус, класс и тип — в тот электрод, который меряли */
	e->current.val = m->val;
	e->adc.status = current_ok ? STATUS_OK : STATUS_ERR;

	return true;
}


/* Гистограмма распределения значений тока по корзинам.
   Видны кластеры значений — основа для вывода закона определения. */
static void DrawHist(const uint32_t *hist, int x0, int y0, int h) {
	uint32_t max_cnt = 1;
	const int bw = 6;

	for (uint8_t i = 0; i < MEASURE_HIST_BUCKETS; i++) {
		if (hist[i] > max_cnt) {
			max_cnt = hist[i];
		}
	}
	for (uint8_t i = 0; i < MEASURE_HIST_BUCKETS; i++) {
		int bh = (int) ((uint32_t) h * hist[i] / max_cnt);
		if (bh > 0) {
			GUI_SetColor(GUI_GREEN);
			GUI_FillRect(x0 + i * bw, y0 + (h - bh), x0 + i * bw + 4, y0 + h);
		}
	}
}

static void DrawMeasure(void) {
	char str[48];
	//char warn_buf[48];
	const char *w;
	int sx = GUI_GetScreenSizeX();
	int sy = GUI_GetScreenSizeY();

	/* Рамка — границы экрана. Тёмно-серая на тёмно-зелёном фоне
	   не видна, берём обычный серый. */
	GUI_SetColor(GUI_GRAY);
	GUI_DrawRect(0, 0, sx - 1, sy - 1);
	GUI_DrawHLine(sx - 1, 0, sy - 1);
	GUI_DrawVLine(0, 0, sy - 1);

	/* ---- Одна пустая строка сверху (y=0) и один пустой столбец слева
	   (x=8): текст начинается с y=17 и x=8, ничего не срезается. ---- */

	/* Легенда: что означает каждое значение (шрифт 6x8) */
	GUI_SetFont(&GUI_Font6x8);
	GUI_SetColor(GUI_LIGHTGRAY);
	//w = heat_warn_text(warn_buf, sizeof(warn_buf), &meas1, &meas2);
	w = warn_texts[heat_warn_kind(&meas1, &meas2)].en;

	GUI_DispStringAt("E1,E2=electrode I=current [min..max]", 8, 17);
	if (w[0] != 0) {
		GUI_SetColor(GUI_RED);
		snprintf(str, sizeof(str), "%-34s", w);
		GUI_DispStringAt(str, 8, 26);
		GUI_SetColor(GUI_LIGHTGRAY);
	} else {
		/* Ширина строки постоянная (34 символа), как у строки
		   предупреждения, — иначе остаётся хвост прежней надписи. */
		snprintf(str, sizeof(str), "%-34s", "M=median LEAK=leak Z=zeros");
		GUI_DispStringAt(str, 8, 26);
	}

	/* ---- Данные (шрифт 8x16, шаг строки 17 px) ---- */
	GUI_SetFont(&GUI_Font8x16);
	GUI_SetColor(GUI_WHITE);

	/* Электрод 1: ток сейчас, разброс по выборке, медиана */
	sprintf(str, "EL1 I=%4u [%4u..%4u]M%4u",
			meas1.val, meas1.min, meas1.max, meas1.med);
	GUI_DispStringAt(str, 8, 36);

	/* Электрод 2 */
	sprintf(str, "EL2 I=%4u [%4u..%4u]M%4u",
			meas2.val, meas2.min, meas2.max, meas2.med);
	GUI_DispStringAt(str, 8, 53);

	/* Ток утечки (фон при выключенных нагревателях) и счётчик замеров
	   с нулевым током (0 = греет, 16 = отключился) */
	/* V: — значение опорного канала VREFINT (должно быть ~3000).
	   Если и оно 4095 — сломан весь канал чтения, а не токовый вход. */
	sprintf(str, "LEAK%4u  Z %2lu/%2lu  V:%4u",
			meas_bg, meas1.zero_cnt, meas2.zero_cnt, adc_res[2]);
	GUI_DispStringAt(str, 8, 70);

	/* Состояние всегда одной длины; сам переход показан в строке LAST
	   (она записывается навсегда). */
	sprintf(str, "E1 %-10s %3lus", current_class_str(meas1.cls),
			(uint32_t) (meas1.off_ms / 1000));
	GUI_DispStringAt(str, 10, 87);

	sprintf(str, "E2 %-10s %3lus", current_class_str(meas2.cls),
			(uint32_t) (meas2.off_ms / 1000));
	GUI_DispStringAt(str, 10, 104);

	/* Последний переход: в какой класс ушли, при каком токе, на какой
	   секунде. Хранится постоянно — видно и через секунды после события. */
	if (meas1.trans_ms == 0) {
		sprintf(str, "%-28s", "LAST1  ---        t:   0s");
	} else {
		sprintf(str, "LAST1 %-9s I%4u t:%3lus",
				current_class_str(meas1.trans_to), meas1.trans_val,
				(uint32_t) (meas1.trans_ms / 1000));
	}
	GUI_DispStringAt(str, 8, 121);

	if (meas2.trans_ms == 0) {
		sprintf(str, "%-28s", "LAST2  ---        t:   0s");
	} else {
		sprintf(str, "LAST2 %-9s I%4u t:%3lus",
				current_class_str(meas2.trans_to), meas2.trans_val,
				(uint32_t) (meas2.trans_ms / 1000));
	}
	GUI_DispStringAt(str, 8, 138);

	/* Гистограммы: слева подпись "E1"/"E2", сама гистограмма правее.
		   Это распределение замеров тока за последние HIST_WINDOW_S секунд.
		   Гистограмма занимает свою полосу (y=155…233) — текст не закрывает. */
	GUI_SetColor(GUI_DARKGREEN);
	GUI_FillRect(32, 155, 32 + MEASURE_HIST_BUCKETS * 6, 155 + 36);
	GUI_FillRect(32, 197, 32 + MEASURE_HIST_BUCKETS * 6, 197 + 36);

	GUI_SetColor(GUI_LIGHTGREEN);
	DrawHist(meas1.hist, 32, 155, 36);
	GUI_SetColor(GUI_GREEN);
	DrawHist(meas2.hist, 32, 197, 36);

	GUI_SetColor(GUI_WHITE);
	GUI_DispStringAt("E1", 8, 155);
	GUI_DispStringAt("E2", 8, 197);

	/* Шкала значений АЦП — поверх столбиков, внизу гистограмм */
	GUI_SetFont(&GUI_Font6x8);
	GUI_SetColor(GUI_LIGHTGRAY);
	GUI_DispStringAt("0", 32, 183);
	GUI_DispStringAt("2048", 126, 183);
	GUI_DispStringAt("4096", 198, 183);
	GUI_DispStringAt("0", 32, 225);
	GUI_DispStringAt("2048", 126, 225);
	GUI_DispStringAt("4096", 198, 225);
}

static bool heater_leak_check(void) {

	heater_all_off();
	osDelay(HEATER_SETTLE_MS);

	current_leak = current_measurement();

	if (current_leak <= HEATER_LEAK_MAX) {
		return true;
	} else {

	// влияют ли эти статусы на что то
	electrod1.heater.status = STATUS_ERR;
	electrod1.heater.err.state = ERR_OFF_MIN;
	electrod1.heater.err.val = current_leak;

	electrod2.heater.status = STATUS_ERR;
	electrod2.heater.err.state = ERR_OFF_MIN;
	electrod2.heater.err.val = current_leak;

	return false;
	}
}

/* Включение нагревателя N с контролем его тока.
   Внутри используется measure_electrode(): гасит соседний электрод,
   включает N, снимает выборку, обновляет статистику и тип.

   Замер остаточного тока здесь НЕ делается: он идёт отдельным шагом
   раз в такт, когда оба нагревателя выключены (heater_leak_check). */
static void check_heater(uint8_t n) {
	electrod_t *e = (n == 1) ? &electrod1 : &electrod2;
	measure_t *m = (n == 1) ? &meas1 : &meas2;

	/* После КЗ нагрев не включаем — строго до перезагрузки прибора. */
	if (heater_blocked) {
		return;
	}

	measure_electrode(n, m);

	/* Шунт неисправен (ток выше нормы: проседает или оборван).
	   Работу прекращаем до перезагрузки прибора: нагрева нет, прибор
	   нерабочий. */
	if (m->cls == CUR_CURR_HIGH) {
		heater_all_off();
		e->heater.status = STATUS_ERR;
		e->heater.err.state = ERR_ON_MAX;
		e->heater.err.val = m->val;
		heater_blocked = true;/* работа не возобновится */
		xSemaphoreGive(screen_refresh);
		return;
	}

	/* Запоминаем последний переход класса: он остаётся на экране
	   постоянно, а не только на один цикл. */
	if (m->trans) {
		m->trans_to = m->cls;
		m->trans_val = m->val;
		m->trans_ms = HAL_GetTick();
	}

	e->heater.status = STATUS_OK;
	e->heater.err.state = ERR_NO;
}

void electrod_init(void) {
	electrod1.pulse.state = STATE_OFF;
	electrod1.heater.dallas.temperature = TEMPERATURE_MIN;
	electrod1.heater.status = STATUS_INITIAL;
	electrod1.heater.err.state = ERR_NO;
	electrod1.heater.err.val = 0;
	electrod1.heater.current.val = 0;
	electrod1.heater.dallas.status = STATUS_INITIAL;
	electrod1.heater.pid.state = STATE_OFF;
	electrod1.heater.state = STATE_OFF;

	electrod2.pulse.state = STATE_OFF;
	electrod2.heater.dallas.temperature = TEMPERATURE_MIN;
	electrod2.heater.status = STATUS_INITIAL;
	electrod2.heater.err.state = ERR_NO;
	electrod2.heater.err.val = 0;
	electrod2.heater.current.val = 0;
	electrod2.heater.dallas.status = STATUS_INITIAL;
	electrod2.heater.pid.state = STATE_OFF;
	electrod2.heater.state = STATE_OFF;
}

void heater_test_and_detect(void) {
	electrod1.heater.pid.state = STATE_OFF;
	electrod2.heater.pid.state = STATE_OFF;

	electrod1.heater.status = STATUS_OK;
	electrod2.heater.status = STATUS_OK;
	electrod1.heater.err.state = ERR_NO;
	electrod2.heater.err.state = ERR_NO;
	electrod1.heater.err.val = 0;
	electrod2.heater.err.val = 0;

	heater_leak_check();

	if (!measure_electrode(1, &meas1)) {
		return;
	}
	if (meas1.cls == CUR_CURR_HIGH) {
		heater_all_off();
		electrod1.heater.status = STATUS_ERR;
		electrod1.heater.err.val = electrod1.heater.current.val;
		electrod1.heater.err.state = ERR_ON_TEST;
		xSemaphoreGive(screen_refresh);
		return;
	}

	if (!measure_electrode(2, &meas2)) {
		return;
	}

	if (meas2.cls == CUR_CURR_HIGH) {
		heater_all_off();
		electrod2.heater.status = STATUS_ERR;
		electrod2.heater.err.val = electrod2.heater.current.val;
		electrod2.heater.err.state = ERR_ON_TEST;
		xSemaphoreGive(screen_refresh);
		return;
	}

	heater_leak_check();

	electrod1.heater.pid.state = STATE_ON;
	electrod2.heater.pid.state = STATE_ON;
}

void prog2str(uint8_t prog) {
	switch (prog) {
	case 1:
		sprintf(prog_str, "\x49\x20\x20");
		break;
	case 2:
		sprintf(prog_str, "\x49\x49\x20");
		break;
	case 3:
		sprintf(prog_str, "\x49\x49\x49");
		break;
	case 4:
		sprintf(prog_str, "\x49\x56\x20");
		break;
	case 5:
		sprintf(prog_str, "\x56\x20\x20");
		break;
	case 6:
		sprintf(prog_str, "\x56\x49\x20");
		break;
	}
}

uint8_t VCP_read(uint8_t *Buf, uint32_t Len) {
	uint8_t count = 0;
	/* Check inputs */
	if ((Buf == NULL) || (Len == 0)) {
		return 0;
	}
	while (Len--) {
		if (RX_FIFO.head == RX_FIFO.tail)
			return count;
		count++;
		*Buf++ = RX_FIFO.data[RX_FIFO.tail];
		RX_FIFO.tail = FIFO_INCR(RX_FIFO.tail);
	}
	return count;
}

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId myTaskDallasHandle;
osThreadId myTaskSignalHandle;
osThreadId myTaskUartHandle;
osThreadId myTaskTouchHandle;
osThreadId myTaskScreenHandle;
osThreadId myTaskSecundHandle;
osThreadId myHeaterHandle;
osThreadId myTaskUsart1Handle;
osTimerId P1PackTimer01Handle;
osTimerId P1MeanderTimer02Handle;
osTimerId P2PackTimer03Handle;
osTimerId P2MeanderTimer04Handle;
osTimerId P2FTimer05Handle;
osTimerId HeaterTimerHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
extern GUI_CONST_STORAGE GUI_FONT GUI_FontCourierNew36_Bold_Cirillic;
extern bool TouchReadXY(uint16_t *px, uint16_t *py, bool isReadCorrected);
extern GUI_CONST_STORAGE GUI_FONT GUI_FontCourierNew36_Bold_Cirillic;
extern GUI_CONST_STORAGE GUI_FONT GUI_FontCourierNew47;
/* USER CODE END FunctionPrototypes */

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
		StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize);

/* GetTimerTaskMemory prototype (linked to static allocation support) */
void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
		StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize);

/* Hook prototypes */
void vApplicationIdleHook(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 2 */
__weak void vApplicationIdleHook(void) {
	/* vApplicationIdleHook() will only be called if configUSE_IDLE_HOOK is set
	 to 1 in FreeRTOSConfig.h. It will be called on each iteration of the idle
	 task. It is essential that code added to this hook function never attempts
	 to block in any way (for example, call xQueueReceive() with a block time
	 specified, or call vTaskDelay()). If the application makes use of the
	 vTaskDelete() API function (as this demo application does) then it is also
	 important that vApplicationIdleHook() is permitted to return to its calling
	 function, because it is the responsibility of the idle task to clean up
	 memory allocated by the kernel to any task that has since been deleted. */
}
/* USER CODE END 2 */

/* USER CODE BEGIN 4 */
__weak void vApplicationStackOverflowHook(xTaskHandle xTask,
		signed char *pcTaskName) {
	/* Run time stack overflow checking is performed if
	 configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
	 called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
__weak void vApplicationMallocFailedHook(void) {
	/* vApplicationMallocFailedHook() will only be called if
	 configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
	 function that will get called if a call to pvPortMalloc() fails.
	 pvPortMalloc() is called internally by the kernel whenever a task, queue,
	 timer or semaphore is created. It is also called by various parts of the
	 demo application. If heap_1.c or heap_2.c are used, then the size of the
	 heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
	 FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
	 to query the size of free heap space that remains (although it does not
	 provide information on how the remaining heap might be fragmented). */
}
/* USER CODE END 5 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
		StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize) {
	*ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
	*ppxIdleTaskStackBuffer = &xIdleStack[0];
	*pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
	/* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* USER CODE BEGIN GET_TIMER_TASK_MEMORY */
static StaticTask_t xTimerTaskTCBBuffer;
static StackType_t xTimerStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
		StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize) {
	*ppxTimerTaskTCBBuffer = &xTimerTaskTCBBuffer;
	*ppxTimerTaskStackBuffer = &xTimerStack[0];
	*pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
	/* place for user code */
}
/* USER CODE END GET_TIMER_TASK_MEMORY */

/**
 * @brief  FreeRTOS initialization
 * @param  None
 * @retval None
 */
void MX_FREERTOS_Init(void) {
	/* USER CODE BEGIN Init */
	electrod_init();
	proc_init();
	readConfig();
	readProcedure();
	readState();
	/* USER CODE END Init */

	/* USER CODE BEGIN RTOS_MUTEX */
	/* add mutexes, ... */
	/* USER CODE END RTOS_MUTEX */

	/* USER CODE BEGIN RTOS_SEMAPHORES */
	/* add semaphores, ... */
	screen_refresh = xSemaphoreCreateCounting(10, 0);
	sUart = xSemaphoreCreateCounting(10, 0);
	sPulse = xSemaphoreCreateCounting(10, 0);
	sDs = xSemaphoreCreateCounting(10, 0);
	sTemperatureUpdate = xSemaphoreCreateCounting(10, 0);
	sHeater = xSemaphoreCreateCounting(10, 0);
	sAdcDone = xSemaphoreCreateCounting(1, 0);   /* max=1: лишний give не накопит */
	/* USER CODE END RTOS_SEMAPHORES */

	/* Create the timer(s) */
	/* definition and creation of P1PackTimer01 */
	osTimerDef(P1PackTimer01, Callback01);
	P1PackTimer01Handle = osTimerCreate(osTimer(P1PackTimer01), osTimerOnce,
			NULL);

	/* definition and creation of P1MeanderTimer02 */
	osTimerDef(P1MeanderTimer02, Callback02);
	P1MeanderTimer02Handle = osTimerCreate(osTimer(P1MeanderTimer02),
			osTimerPeriodic, NULL);

	/* definition and creation of P2PackTimer03 */
	osTimerDef(P2PackTimer03, Callback03);
	P2PackTimer03Handle = osTimerCreate(osTimer(P2PackTimer03), osTimerOnce,
			NULL);

	/* definition and creation of P2MeanderTimer04 */
	osTimerDef(P2MeanderTimer04, Callback04);
	P2MeanderTimer04Handle = osTimerCreate(osTimer(P2MeanderTimer04),
			osTimerPeriodic, NULL);

	/* definition and creation of P2FTimer05 */
	osTimerDef(P2FTimer05, Callback05);
	P2FTimer05Handle = osTimerCreate(osTimer(P2FTimer05), osTimerPeriodic,
			NULL);

	/* definition and creation of HeaterTimer */
	osTimerDef(HeaterTimer, Callback06);
	HeaterTimerHandle = osTimerCreate(osTimer(HeaterTimer), osTimerOnce, NULL);

	/* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
	/* USER CODE END RTOS_TIMERS */

	/* USER CODE BEGIN RTOS_QUEUES */
	/* add queues, ... */
	/* USER CODE END RTOS_QUEUES */

	/* Create the thread(s) */
	/* definition and creation of defaultTask */
	osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 256);
	defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

	/* definition and creation of myTaskDallas */
//	osThreadDef(myTaskDallas, StartTask01, osPriorityIdle, 0, 256);
//	myTaskDallasHandle = osThreadCreate(osThread(myTaskDallas), NULL);

	/* definition and creation of myTaskSignal */
	osThreadDef(myTaskSignal, StartTask02, osPriorityIdle, 0, 256);
	myTaskSignalHandle = osThreadCreate(osThread(myTaskSignal), NULL);

	/* definition and creation of myTaskUart */
	osThreadDef(myTaskUart, StartTask03, osPriorityIdle, 0, 256);
	myTaskUartHandle = osThreadCreate(osThread(myTaskUart), NULL);

	/* definition and creation of myTaskTouch */
	osThreadDef(myTaskTouch, StartTask04, osPriorityIdle, 0, 256);
	myTaskTouchHandle = osThreadCreate(osThread(myTaskTouch), NULL);

	/* definition and creation of myTaskScreen */
	osThreadDef(myTaskScreen, StartTask05, osPriorityIdle, 0, 256);
	myTaskScreenHandle = osThreadCreate(osThread(myTaskScreen), NULL);

	/* definition and creation of myTaskSecund */
	osThreadDef(myTaskSecund, StartTask06, osPriorityIdle, 0, 256);
	myTaskSecundHandle = osThreadCreate(osThread(myTaskSecund), NULL);

	/* definition and creation of myHeater */
	osThreadDef(myHeater, StartTask08, osPriorityIdle, 0, 256);
	myHeaterHandle = osThreadCreate(osThread(myHeater), NULL);

	/* definition and creation of myTaskUsart1 */
	osThreadDef(myTaskUsart1, StartTask09, osPriorityIdle, 0, 256);
	myTaskUsart1Handle = osThreadCreate(osThread(myTaskUsart1), NULL);

	/* USER CODE BEGIN RTOS_THREADS */
	/* add threads, ... */
	/* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const *argument) {
	/* init code for USB_DEVICE */
	MX_USB_DEVICE_Init();
	/* USER CODE BEGIN StartDefaultTask */

	/* Infinite loop */
	for (;;) {
		osDelay(1);
	}
	/* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask01 */
/**
 * @brief Function implementing the myTaskDallas thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask01 */
void StartTask01(void const *argument) {
	/* USER CODE BEGIN StartTask01 */
	/* Infinite loop */
	// DS
	device_init();
	Ds18b20_Init(osPriorityHigh);
	int delay = 3000;
	for (;;) {
		if ( xSemaphoreTake( sDs, delay ) != pdPASS) {
			electrod1.heater.dallas.status = STATUS_ERR;
			electrod1.heater.dallas.temperature = TEMPERATURE_MIN;
			electrod1.heater.power = 50;
			electrod2.heater.power = 50;
			xSemaphoreGive(sTemperatureUpdate);
			Ds18b20_Init(osPriorityHigh);
		} else {
			electrod1.heater.dallas.status = STATUS_OK;
			electrod1.heater.dallas.temperature = ds18b20[0].Temperature;
			// if (ds18b20[0].DataIsValid){
			//	sprintf(electrod1.heater.dallas.temperature_str, "%d °C",floor(ds18b20[0].Temperature))
			// } else
			// sprintf(electrod1.heater.dallas.temperature_str, "*")
			//
			pid_calc();
			xSemaphoreGive(sTemperatureUpdate);
		}
		osDelay(1);
	}
	/* USER CODE END StartTask01 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
 * @brief Function implementing the myTaskSignal thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask02 */
void StartTask02(void const *argument) {
	/* USER CODE BEGIN StartTask02 */
	/* Infinite loop */
	// OUT
	float kof_dac = 102;
	int P1T = 0;
	device_init();
	for (;;) {
		xSemaphoreTake(sPulse, portMAX_DELAY);
		if ((proc.state == STATE_RUN) || (proc.state == STATE_DIAG)) {
			HAL_DAC_Start(&hdac, DAC_CHANNEL_1);
			P1meander_flg = true;
			P2meander_flg = true;
			osTimerStart(P1MeanderTimer02Handle, (int) floor(500 / proc.f1));
			osTimerStart(P2MeanderTimer04Handle, (int) floor(500 / proc.f2));
			osTimerStart(P2FTimer05Handle, 1);
			P1U = (int) floor(proc.u1 * kof_dac);
			P2U = (int) floor(proc.u2 * kof_dac);
			HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0);
			electrod2.pulse.state = STATE_ON;
			htim4.Init.Prescaler = 41;
			switch (proc.prog_type) {
			case 1:
				P1T = P1T_1;
				break;
			case 2:
				P1T = P1T_2;
				break;
			case 3:
				P1T = P1T_3;
				break;
			case 4:
				P1T = P1T_4;
				break;
			case 5:
				P1T = P1T_5;
				break;
			case 6:
				P1T = P1T_6;
				break;
			}
			// чтобы не менялся звук бипера при смене частоты первого сигнала
			if (P1U == 0)
				P1T = P1T_1;
			htim4.Init.Period = P1T;
			HAL_TIM_Base_Init(&htim4);
			HAL_TIM_Base_Start_IT(&htim4);

			htim7.Init.Prescaler = 83;
			htim7.Init.Period = 999;
//			HAL_TIM_Base_Init(&htim7);
//			HAL_TIM_Base_Start_IT(&htim7);
		} else {
			HAL_GPIO_WritePin(Buzz_GPIO_Port, Buzz_Pin, 1);
			HAL_TIM_Base_Stop_IT(&htim4);
			HAL_TIM_Base_Stop_IT(&htim7);
			P1meander_flg = false;
			P2meander_flg = false;
			osTimerStop(P1MeanderTimer02Handle);
			osTimerStop(P2MeanderTimer04Handle);
			HAL_DAC_Stop(&hdac, DAC_CHANNEL_1);
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
			electrod2.pulse.state = STATE_OFF;
		}
		osDelay(1);
	}
	/* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
 * @brief Function implementing the myTaskSignal thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask03 */
void StartTask03(void const *argument) {
	/* USER CODE BEGIN StartTask03 */
	/* Infinite loop */
	/*UART*/
	uint16_t idx;
	array_init();
	for (;;) {
		if (RX_FIFO.head != RX_FIFO.tail) {
			idx = (((RX_FIFO.head) - 1) & ((FIFO_SIZE) - 1));
			if ((RX_FIFO.data[idx] == 0xFE)) {
				buf_clear((uint8_t*) &readBuffer, sizeof(readBuffer), 0x00);
				if (VCP_read(readBuffer, 200) > 0)
					read_usb();
			}
		}
		osDelay(1);
	}
	/* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
 * @brief Function implementing the myTaskUart thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask04 */
void StartTask04(void const *argument) {
	/* USER CODE BEGIN StartTask04 */
	/* Infinite loop */
	//Touch task
	uint16_t x, y;
	GUI_PID_STATE TS_Pid_State;
	for (;;) {
		TS_Pid_State.Pressed = TouchReadXY(&x, &y, false);
		if ((TS_Pid_State.Pressed) || (click == true)) {
			TS_Pid_State.x = x;
			TS_Pid_State.y = y;

			// button speeaker
			if ((x >= 928) && (x <= 1200) && (y >= 1520) && (y <= 1760)) {
				config.speeaker_enabled = !config.speeaker_enabled;
				beep_(BEEP_SPEAKER);
				xSemaphoreGive(screen_refresh);
				osDelay(100);
			}
			// button start
			if ((x >= 800) && (x <= 1360) && (y >= 600) && (y <= 1440)) {
				if ((screen == SCREEN_PAUSE) || (screen == SCREEN_RUN)
						|| (screen == SCREEN_START)) {
					if (proc.state == STATE_PAUSE) {
						proc.temperature = eeprom[0].temperature;
						proc.state = STATE_RUN;
						screen_set(SCREEN_RUN);
						xSemaphoreGive(screen_refresh);
						beep_(BEEP_CLICK);
					} else if (proc.state == STATE_START) {
						proc.cnt--;
						proc.state = STATE_RUN;
						screen_set(SCREEN_RUN);
						xSemaphoreGive(screen_refresh);
						beep_(BEEP_CLICK);
						writeState();
					} else if (proc.state == STATE_RUN) {
						proc.temperature = TEMPERATURE_MIN;
						proc.state = STATE_PAUSE;
						screen_set(SCREEN_PAUSE);
						xSemaphoreGive(screen_refresh);
						beep_(BEEP_CLICK);
					}
					xSemaphoreGive(sPulse);
					osDelay(100);
				}
				click = false;
			}
			if ((x >= 928) && (x <= 1200) && (y >= 100) && (y <= 600)) {
				config.debug_enabled = !config.debug_enabled;
				screen_set(SCREEN_DEBUG);
				beep_(BEEP_SPEAKER);
				xSemaphoreGive(screen_refresh);
				osDelay(100);
			}
		}
		GUI_TOUCH_StoreStateEx(&TS_Pid_State);
		osDelay(10);
	}
	/* USER CODE END StartTask04 */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
 * @brief Function implementing the myTaskTouch thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask05 */
void StartTask05(void const *argument) {
	/* USER CODE BEGIN StartTask05 */
	/* Infinite loop */
	//Screen task
	// http://crypt-online.ru/crypts/text2hex/
#if HEATER_MEASURE_MODE
	/* РЕЖИМ ИЗМЕРЕНИЙ: рисуем ТОЛЬКО экран измерений.
	   Экраны процедуры здесь отключены полностью — значит, логика процедуры
	   (screen_set из задачи секунд) нам больше не мешает, и очистка экрана
	   получается одна, а не две. */
	GUI_SetBkColor(GUI_DARKGREEN);
	GUI_Clear();

	for (;;) {
		xSemaphoreTake(screen_refresh, portMAX_DELAY);
		DrawMeasure();
	}
#else
	char str[20];
	int tr = 0;
	int screenShiftY = 15;
	for (;;) {
		//  GRAPHICS_MainTask
		//xSemaphoreTake(screen_refresh, portMAX_DELAY);
		if (xSemaphoreTake(screen_refresh, pdMS_TO_TICKS(40)) != pdTRUE) {

					continue;
				}
		if (screen_change == 1) {
			GUI_SetBkColor(GUI_DARKGREEN);
			GUI_Clear();
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
			screen_change = 0;
		}

		if (screen == SCREEN_PAUSE) {
			// Статус нагревателя
			DrawStatusHeater();
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
			GUI_SetColor(GUI_WHITE);
			for (uint8_t i = 50; i < 55; i++) {
				GUI_DrawCircle(160, 120, i);
			}
			// рисуем треугольник
			FillTriangle();
			FillSpeeker(config.speeaker_enabled);
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
			GUI_SetColor(GUI_WHITE);
			GUI_SetColor(GUI_WHITE);
			// Тип процедуры
			prog2str(proc.prog_type);
			GUI_DispStringAt(prog_str, 30, 10);
			// Температура
			DrawTemp(1);
			// Количество процедур
			sprintf(str, "%03d", proc.cnt);
			GUI_DispStringAt(str, 240, 10);
			if (tr == 0) {
				DrawTimeProc();
				tr = 1;
			}
			else {
				ClearTimeProc();
				tr = 0;
			}
		}
		else if (screen == SCREEN_MEASURE) {
			/* Экран обновляется каждый раз — очищаем: иначе останутся
			   "призраки" прежних цифр и прежней нормировки гистограммы */
			GUI_SetBkColor(GUI_DARKGREEN);
			GUI_Clear();
			DrawMeasure();
		}
		else if (screen == SCREEN_START) {
			// Статус нагревателя
			DrawStatusHeater();
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
			GUI_SetColor(GUI_WHITE);
			FillSpeeker(config.speeaker_enabled);
			for (uint8_t i = 50; i < 55; i++) {
				GUI_DrawCircle(160, 120, i);
			}
			// Рисуем треугольник
			FillTriangle();
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
    		GUI_SetColor(GUI_WHITE);
    		// Температура
			DrawTemp(1);
			// Тип процедуры
			prog2str(proc.prog_type);
			GUI_DispStringAt(prog_str, 30, 10);
			// Количество процедур
			sprintf(str, "%03d", proc.cnt);
			GUI_DispStringAt(str, 240, 10);
			DrawTimeProc();
		}
		else if (screen == SCREEN_COURSE) {
			// Номер курса
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_WHITE);
			sprintf(str, "\xca\xf3\xf0\xf1\x20\x4e\x20%d", proc.course);
			GUI_DispStringAt(str, 60, 90);
		}
		else if (screen == SCREEN_PAUSE) {
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_WHITE);
			sprintf(str, "\xca\xf3\xf0\xf1\x20\x4e\x20%d", proc.course);
			GUI_DispStringAt(str, 60, 90);
		}
		else if (screen == SCREEN_RUN) {
			// Статус нагревателя
			DrawStatusHeater();
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
			GUI_SetColor(GUI_WHITE);
			for (uint8_t i = 50; i < 55; i++) {
				GUI_DrawCircle(160, 120, i);
			}
			// рисуем паузу
			GUI_FillRect(145, 110, 155, 130);
			GUI_FillRect(165, 110, 175, 130);
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
    		GUI_SetColor(GUI_WHITE);
    		// Температура
			DrawTemp(1);
			// Тип процедуры
			prog2str(proc.prog_type);
			GUI_DispStringAt(prog_str, 30, 10);
			// Количество процедур
			sprintf(str, "%03d", proc.cnt);
			GUI_DispStringAt(str, 240, 10);
			DrawTimeProc();
		}
		else if (screen == SCREEN_PROC_END) {
			// Процедура завершена
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_LIGHTRED);

			GUI_DispStringAt("\xcf\xf0\xee\xf6\xe5\xe4\xf3\xf0\xe0", 55, 70);
			GUI_DispStringAt("\xe7\xe0\xe2\xe5\xf0\xf8\xe5\xed\xe0", 55, 120);
		}
		else if (screen == SCREEN_END) {
			// Курс завершен
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_LIGHTRED);
			GUI_DispStringAt("\xca\xf3\xf0\xf1", 105, 70);
			GUI_DispStringAt("\xe7\xe0\xe2\xe5\xf0\xf8\xe5\xed", 65, 120);
		}
		else if (screen == SCREEN_FULL_END) {
			// Курсы завершены
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_LIGHTRED);
			GUI_DispStringAt("\xca\xf3\xf0\xf1\xfb", 100, 70);
			GUI_DispStringAt("\xe7\xe0\xe2\xe5\xf0\xf8\xe5\xed\xfb", 50, 120);
		}
		else if (screen == SCREEN_DIAG) {
			GUI_SetFont(&GUI_FontCourierNew36_Bold_Cirillic);
			GUI_SetColor(GUI_WHITE);
			// Программа
			sprintf(str, "\xcf\x3a%02d", proc.prog_type);
			GUI_DispStringAt(str, 20, screenShiftY);
			// Температура заданная
			sprintf(str, "\xd2\xc7\x3a%02d", proc.temperature);
			GUI_DispStringAt(str, 105, screenShiftY);
			// Температура электрода
			sprintf(str, "\xd2\xdd\x3a%02d",
					(int) electrod1.heater.dallas.temperature);
			GUI_DispStringAt(str, 210, screenShiftY);
			// Сигнал 1
			sprintf(str, "\xd1\xe8\xe3\xed\xe0\xeb\x20\x31");
			GUI_DispStringAt(str, 20, 30 + screenShiftY);
			// Амплитуда
			sprintf(str, "\xc0\xec\xef\xeb\xe8\xf2\xf3\xe4\xe0\x20%02d",
					proc.u1);
			GUI_DispStringAt(str, 20, 60 + screenShiftY);
			// Частота
			sprintf(str, "\xd7\xe0\xf1\xf2\xee\xf2\xe0\x20%02d", proc.f1);
			GUI_DispStringAt(str, 20, 90 + screenShiftY);
			// Сигнал 2
			sprintf(str, "\xd1\xe8\xe3\xed\xe0\xeb\x20\x32");
			GUI_DispStringAt(str, 20, 120 + screenShiftY);
			// Амплитуда
			sprintf(str, "\xc0\xec\xef\xeb\xe8\xf2\xf3\xe4\xe0\x20%02d",
					proc.u2);
			GUI_DispStringAt(str, 20, 150 + screenShiftY);
			// Частота
			sprintf(str, "\xd7\xe0\xf1\xf2\xee\xf2\xe0\x20%02d", proc.f2);
			GUI_DispStringAt(str, 20, 180 + screenShiftY);
		}
		else if (screen == SCREEN_DEBUG) {
			display_log();
		}

		/* Токи и состояния электродов — на всех рабочих экранах */
		DrawWarning();

		osDelay(1);
	}
#endif

	/* USER CODE END StartTask05 */
}

/* USER CODE BEGIN Header_StartTask06 */
/**
 * @brief Function implementing the myTaskSecund thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask06 */
void StartTask06(void const *argument) {
	/* USER CODE BEGIN StartTask06 */
	/* Infinite loop */
	osDelay(6000);
	for (;;) {
		// if ( (electrod1.heater.status == STATUS_ERR) || (electrod2.heater.status == STATUS_ERR) ) {
		// 	// screen_set(SCREEN_ERR);
		// 	// if (proc.state == STATE_RUN) proc.state = STATE_PAUSE;
		// 	xSemaphoreGive(screen_refresh);
		// 	xSemaphoreGive(sPulse);
		// 	// beep_(BEEP_ERR);
		// 	continue;
		// } else {
		// 	xSemaphoreGive(screen_refresh);
		// }
		if (proc.state == STATE_INIT) {
			if (proc.cnt == 0) {
				uint8_t course_current = proc.course;
				proc.course = COURSE_COUNT;
				for (uint8_t i = course_current + 1; i < COURSE_COUNT; i++) {
					if (eeprom[i].cnt > 0) {
						proc.course = i;
						break;
					}
				}
				proc.cnt = eeprom[proc.course].cnt;
				if ((proc.course <= COURSE_COUNT) && (proc.cnt > 0)) {
					InitNewProc();
					proc.state = STATE_SHOW_COURSE;
					screen_set(SCREEN_COURSE);
					xSemaphoreGive(screen_refresh);
				} else {
					proc.state = STATE_FULL_END;
					screen_set(SCREEN_FULL_END);
					xSemaphoreGive(screen_refresh);
				}
			} else {
				proc.state = STATE_SHOW_COURSE;
				screen_set(SCREEN_COURSE);
				xSemaphoreGive(screen_refresh);
			}
			beep_(BEEP_CLICK);
			osDelay(500);
		} else if (proc.state == STATE_SHOW_COURSE) {
			InitNewProc();
			proc.temperature = TEMPERATURE_MIN;
			proc.state = STATE_START;
			screen_set(SCREEN_START);
			xSemaphoreGive(screen_refresh);
		} else if (proc.state == STATE_START) {
			screen_set(SCREEN_START);
			xSemaphoreGive(screen_refresh);
		} else if ((proc.state == STATE_RUN) && (proc.time > 0)) {
			proc.temperature = eeprom[0].temperature;
			proc.time--;
			screen_set(SCREEN_RUN);
			xSemaphoreGive(sPulse);
			xSemaphoreGive(screen_refresh);
		} else if ((proc.state == STATE_RUN) && (proc.time == 0)
				&& (proc.cnt > 0)) {
			proc.temperature = eeprom[0].temperature;
			proc.state = STATE_PROC_END;
			screen_set(SCREEN_PROC_END);
			xSemaphoreGive(screen_refresh);
			xSemaphoreGive(sPulse);
			beep_(BEEP_START);
			osDelay(500);
		} else if ((proc.state == STATE_RUN) && (proc.course < 6)
				&& (proc.time == 0) && (proc.cnt == 0)) {
			proc.temperature = eeprom[0].temperature;
			proc.state = STATE_END;
			screen_set(SCREEN_END);
			xSemaphoreGive(screen_refresh);
			xSemaphoreGive(sPulse);
			beep_(BEEP_START);
			osDelay(500);
		} else if ((proc.state == STATE_RUN) && (proc.course == 6)
				&& (proc.time == 0) && (proc.cnt == 0)) {
			proc.temperature = eeprom[0].temperature;
			proc.state = STATE_FULL_END;
			screen_set(SCREEN_FULL_END);
			xSemaphoreGive(screen_refresh);
			xSemaphoreGive(sPulse);
			beep_(BEEP_START);
			osDelay(500);
		} else if (proc.state == STATE_PROC_END) {
			screen_set(SCREEN_PROC_END);
			xSemaphoreGive(screen_refresh);
		} else if (proc.state == STATE_END) {
			screen_set(SCREEN_END);
			xSemaphoreGive(screen_refresh);
		} else if (proc.state == STATE_FULL_END) {
			screen_set(SCREEN_FULL_END);
			xSemaphoreGive(screen_refresh);
		} else if (proc.state == STATE_PAUSE) {
			screen_set(SCREEN_PAUSE);
			xSemaphoreGive(sPulse);
			xSemaphoreGive(screen_refresh);
		} else if (proc.state == STATE_ERR) {
			xSemaphoreGive(sPulse);
			xSemaphoreGive(screen_refresh);
		} else if (proc.state == STATE_DIAG) {
			screen_set(SCREEN_DIAG);
			xSemaphoreGive(sPulse);
			xSemaphoreGive(screen_refresh);
		}
		if (config.debug_enabled) {
			screen_set(SCREEN_DEBUG);
			xSemaphoreGive(sPulse);
			xSemaphoreGive(screen_refresh);
		}
		xSemaphoreGive(sTemperatureUpdate);
		osDelay(1000);
	}
	/* USER CODE END StartTask06 */
}

/* USER CODE BEGIN Header_StartTask08 */
/**
 * @brief Function implementing the myHeater thread.
 * @param argument: Not used
 * @retval None
 */
#define HEATER_SLOT_MS   1000    /* такт: процедура замеров раз в секунду */
/* Мощность нагревателя, % от полной (0..255). Тип один — новый электрод,
   он регулирует себя сам, поэтому 255 = постоянное питание. */
#define HEATER_POWER_100   255

/* Обычный режим: оба электрода работают
   - no-DS-heater (новый): питание постоянно, 100 % — регулирует сам электрод.
   - DS-heater (старый): ШИМ по мощности ПИДа, оба электрода синхронно. */
static void heater_work_until(uint32_t t_end) {
	/* Нагрев не включаем, если нагреватель в ошибке (КЗ, обрыв) */
	if (heater_blocked
			|| (electrod1.heater.status == STATUS_ERR)
			|| (electrod2.heater.status == STATUS_ERR)) {
		heater_all_off();
		while (HAL_GetTick() < t_end) {
			osDelay(10);
		}
		return;
	}

	/* Тип один — новый электрод (no-DS-heater).
	   Питание постоянное (100 %), температуру регулирует сам электрод
	   (LM358 + NTC): как только электрод достиг температуры, он сам
	   разрывает цепь и ток пропадает. ШИМ по мощности ПИДа не нужен.
	   HEATER_POWER_100 = 255 — греть постоянно, 0 — не греть. */
	uint32_t t_now = HAL_GetTick();
	uint32_t on_ms = ((uint32_t) (t_end - t_now) * HEATER_POWER_100)
			/ MaxPowerHeater;
	uint32_t t_off = t_now + on_ms;

	heater_switch(1, 1);
	heater_switch(2, 1);
	while (HAL_GetTick() < t_off) {
		osDelay(1);
	}
	heater_switch(1, 0);
	heater_switch(2, 0);
	while (HAL_GetTick() < t_end) {
		osDelay(1);
	}
}
/* USER CODE END Header_StartTask08 */
void StartTask08(void const *argument) {
	/* USER CODE BEGIN StartTask08 */

#if HEATER_MEASURE_MODE
	/* ---- РЕЖИМ ИЗМЕРЕНИЙ ----
	   Работает как рабочий режим. Раз в секунду добавляется процедура
	   замера (остаточный ток -> ток E1 -> ток E2), а значения выводятся
	   на экран и в лог. */

	for (;;) {
		if (heater_blocked) {
			/* После КЗ работа электродов прекращается НАВСЕГДА,
			   до перезагрузки прибора. */
			heater_all_off();
			vTaskSuspend(NULL);
		}
		uint32_t t0 = HAL_GetTick();
		xSemaphoreGive(screen_refresh);
		heater_leak_check();// какие действия при утечке? Пока просто статистику собираем
		meas_bg = current_leak;
		check_heater(1);
		check_heater(2);

		heater_work_until(t0 + HEATER_SLOT_MS); /* --- Обычный режим до конца такта --- */

		add_debug_log("BG:%u D1:%u[%u..%u]m%u D2:%u[%u..%u]m%u T:%d",
				meas_bg,
				meas1.val, meas1.min, meas1.max, meas1.med,
				meas2.val, meas2.min, meas2.max, meas2.med,
				(int) electrod1.heater.dallas.temperature);

		if (meas1.trans) {
			add_debug_log("** E1 %s -> %s at I=%u T:%d",
					current_class_str(meas1.prev_cls),
					current_class_str(meas1.cls), meas1.val,
					(int) electrod1.heater.dallas.temperature);
		}
		if (meas2.trans) {
			add_debug_log("** E2 %s -> %s at I=%u T:%d",
					current_class_str(meas2.prev_cls),
					current_class_str(meas2.cls), meas2.val,
					(int) electrod1.heater.dallas.temperature);
		}

		xSemaphoreGive(screen_refresh);
	}
#else
	// electrod1.heater.power = electrod2.heater.power = 50;
	int Pulse = 4;
	float MinTime = SensorUpdateTime / 255;
	float duration = 0;
	int state = 0;
	heater_test_and_detect();
	// pid_init();

	for (;;) {
		uint32_t t0 = HAL_GetTick();

		if (heater_blocked) {
			/* После КЗ: ничего не включаем — ни измерения, ни работу */
			heater_all_off();
			vTaskSuspend(NULL);
		}
		/* --- Процедура замера: раз в секунду --- */
		heater_leak_check();
		check_heater(1);
		check_heater(2);

		heater_work_until(t0 + HEATER_SLOT_MS);
	}

#endif
	/* USER CODE END StartTask08 */
}

/* USER CODE BEGIN Header_StartTask09 */
/**
 * @brief Function implementing the myTaskUsart1 thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTask09 */
void StartTask09(void const *argument) {
	/* USER CODE BEGIN StartTask09 */
	/* Infinite loop */
	array_init_uart();
	HAL_UART_Receive_DMA(&huart1, (uint8_t*) &read_buffer_uart,
			sizeof(read_buffer_uart));
	for (;;) {
		read_uart();
		osDelay(1);
	}
	/* USER CODE END StartTask09 */
}

/* Callback01 function */
void Callback01(void const *argument) {
	/* USER CODE BEGIN Callback01 */
	// HAL_TIM_Base_Stop_IT(&htim4);
	P1_Pack_flg = false;
	/* USER CODE END Callback01 */
}

/* Callback02 function */
void Callback02(void const *argument) {
	/* USER CODE BEGIN Callback02 */
	P1meander_flg ^= true;
	P1_Pack_flg = true;
	P1_flg = true;
	osTimerStart(P1PackTimer01Handle, 10);
	/* USER CODE END Callback02 */
}

/* Callback03 function */
void Callback03(void const *argument) {
	/* USER CODE BEGIN Callback03 */
	P2_Pack_flg = false;
	P2_flg = false;
	HAL_TIM_Base_Stop_IT(&htim7);

	/* USER CODE END Callback03 */
}

/* Callback04 function */
void Callback04(void const *argument) {
	/* USER CODE BEGIN Callback04 */
	P2meander_flg ^= true;
	P2_Pack_flg = true;
	P2_flg = true;
	osTimerStart(P2PackTimer03Handle, 6);
	HAL_TIM_Base_Init(&htim7);
	HAL_TIM_Base_Start_IT(&htim7);
	/* USER CODE END Callback04 */
}

/* Callback05 function */
void Callback05(void const *argument) {
	/* USER CODE BEGIN Callback05 */

	/* USER CODE END Callback05 */
}

/* Callback06 function */
void Callback06(void const *argument) {
	/* USER CODE BEGIN Callback06 */
	// Таймер на включение электродов
	xSemaphoreGive(sHeater);
	/* USER CODE END Callback06 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
