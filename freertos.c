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

// char fw[] =    "stm062025120401"; // stm062025102202.bin

// MODE
enum {
	MODE_PROCEDURE,
};

// STATE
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

// ERR
enum {
	ERR_NO, ERR_ON_MAX, ERR_ON_MIN, ERR_OFF_MIN, ERR_ON_TEST, ERR_OFF_TEST,
};

enum {
	STATUS_OK, STATUS_ERR,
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
	BEEP_CLICK, BEEP_SPEAKER, BEEP_START, BEEP_ERR,
};

enum heater_type {
	HEATER_WITH_DS, HEATER_WITHOUT_DS,
};

#define heater_without_ds_current_min 390
#define heater_without_ds_current_max 490

#define P1T_1 1249
#define P1T_2 624
#define P1T_3 416
#define P1T_4 207
#define P1T_5 138
#define P1T_6 103
#define temp_min 38
#define temp_max 44
#define course_count 6
#define prog_count 6
#define HeaterKoef 1

#define LOG_BUFFER_SIZE 20
#define LOG_LINE_HEIGHT 20
#define VISIBLE_LINES 18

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
char prog_str[6];

// dallas
typedef struct {
	// char[6] temperature_str; // "nn °C"
	float temperature;
	uint8_t status;
	uint8_t state;
} dallas_t;

// adc
typedef struct {
	uint16_t val;
	uint8_t status;
	uint8_t state;
} adc_t;

// pid
typedef struct {
	uint8_t status;
	uint8_t state;
} pidt_t;

// err
typedef struct {
	uint16_t val;
	uint8_t state;
} err_t;

// current
typedef struct {
	uint16_t val;
	uint16_t min;
	uint16_t max;
} current_t;

// heater
typedef struct {
	uint8_t status;
	uint8_t state;
	err_t err;
	uint8_t power;
	current_t current;
	dallas_t dallas;
	adc_t adc;
	pidt_t pid;
} heater_t;

//pulse
typedef struct {
	uint8_t status;
	uint8_t state;
} pulse_t;

// electrod
typedef struct {
	pulse_t pulse;
	heater_t heater;
} electrod_t;

// procedure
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

// config
typedef struct {
	uint8_t device_name[20];
	uint8_t device_uuid[36];
	uint8_t beep_type;
	uint8_t wifi_enable;
	uint8_t mqtt_psw[10];
	bool speeaker_enabled;
	bool debug_enabled;
	uint8_t heater_type;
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

electrod_t electrod1; // with ds
electrod_t electrod2;
uint16_t adc_res[4];

procedure_t eeprom[7];
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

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
	proc.temperature = temp_min;
	proc.prog_type = 1;
	proc.u1 = 0;
	proc.f1 = 0;
	proc.u2 = 0;
	proc.f2 = 0;
}

void init_readBuffer(void) {
	memset((uint8_t*) &readBuffer, (uint8_t) 0x00, sizeof(readBuffer));
}

void init_writeBuffer(void) {
	memset((uint8_t*) &writeBuffer, (uint8_t) 0x00, sizeof(writeBuffer));
}

void init_read_buffer_uart(void) {
	memset((uint8_t*) &read_buffer_uart, (uint8_t) 0xff,
			sizeof(read_buffer_uart));
}

void init_buffer(void) {
	memset((uint8_t*) &buffer, (uint8_t) 0x00, sizeof(buffer));
}

void array_init(void) {
	init_readBuffer();
	init_writeBuffer();
	init_buffer();
}

void array_init_uart(void) {
	init_read_buffer_uart();
	init_writeBuffer();
	init_buffer();
}

void eeprom_init(void) {
	for (uint8_t i = 0; i < sizeof(eeprom) / sizeof(eeprom[0]); i++) {
		eeprom[i].temperature = temp_min;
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
	char str[10];
	if ( show_temp_blynk == 1 ) {
		if (show_temp_state == 1) {
			if (config.heater_type == HEATER_WITH_DS)
				sprintf(str, "%d%s", (int) floor(electrod1.heater.dallas.temperature), "C   ");
			else
				sprintf(str, "\xcd\xc0\xc3\xd0\xc5\xc2");  // нагрев
			show_temp_state = 0;
		} else {
			sprintf(str, "      ");
			show_temp_state = 1;
		}
		GUI_DispStringAt(str, 20, 200);
	} else {
		show_temp_state = 1;
		if (config.heater_type == HEATER_WITH_DS)
			sprintf(str, "%d%s", (int) floor(electrod1.heater.dallas.temperature), "C   ");
		else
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

void ClearTimeProc(void) {
	char str[18];
	sprintf(str, "               ");
	GUI_DispStringAt(str, 220, 200);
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
//	 HAL_Delay(100);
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
	// Стереть секторы
	// Стираем память
	HAL_FLASH_Unlock();
	__HAL_FLASH_CLEAR_FLAG(
			FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
	FLASH_Erase_Sector(FLASH_SECTOR_11, VOLTAGE_RANGE_3);
//	 HAL_Delay(100);
	osDelay(100);
	// запись текущего курса
	HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, proc.course);
	// запись текущего сеанса
	HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, proc.cnt);
	// запись текущего времени
//	 HAL_FLASH_Program(TYPEPROGRAM_BYTE, address++, proc.time);
	HAL_FLASH_Lock();
//	 HAL_Delay(100);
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
	if (eeprom[0].temperature > temp_max) {
		eeprom[0].temperature = temp_min;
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
	if (proc.course > course_count)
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
	config.speeaker_enabled = false;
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
	if (proc.temperature > temp_max) {
		proc.temperature = temp_min;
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
	init_writeBuffer();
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
	init_writeBuffer();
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
	init_writeBuffer();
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
	init_writeBuffer();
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
	init_writeBuffer();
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

uint8_t set_temp(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	proc.temperature = buffer[0];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	xSemaphoreGive(screen_refresh);
	return idx;
}

uint8_t set_u1(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	proc.u1 = buffer[0];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	xSemaphoreGive(screen_refresh);
	xSemaphoreGive(sPulse);
	return idx;
}

uint8_t set_f1(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	proc.f1 = buffer[0];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	xSemaphoreGive(screen_refresh);
	xSemaphoreGive(sPulse);
	return idx;
}

uint8_t set_u2(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	proc.u2 = buffer[0];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	xSemaphoreGive(screen_refresh);
	xSemaphoreGive(sPulse);
	return idx;
}

uint8_t set_f2(uint8_t command) {
	uint8_t idx = 0, crc = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	proc.f2 = buffer[0];
	for (uint8_t i = 1; i < idx; i++)
		crc += writeBuffer[i];
	writeBuffer[idx++] = crc & 0x7f;
	writeBuffer[idx++] = 0xfe;
	xSemaphoreGive(screen_refresh);
	xSemaphoreGive(sPulse);
	return idx;
}

uint8_t set_prog(uint8_t command) {
	uint8_t idx = 0;
	writeBuffer[idx++] = 0xfb;
	writeBuffer[idx++] = command;
	proc.prog_type = buffer[0];
	writeBuffer[idx++] = command;
	writeBuffer[idx++] = 0xfe;
	xSemaphoreGive(screen_refresh);
	xSemaphoreGive(sPulse);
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
	init_writeBuffer();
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
		init_readBuffer();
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

bool read_uart(void) {
	// read cmd
	uint8_t command, buffer_size, size = 0, crc = 0, crc_calc = 0,
			cancel = 0xfc;
	init_buffer();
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
	if (command == CMD_PING) {
		size = ping(command);
	} else if (command == CMD_GET_PROC) {
		size = get_proc(command);
	} else if (command == CMD_SET_PROC) {
		size = set_proc(command);
	} else if (command == CMD_IN_DIAG) {
		size = in_diag(command);
	} else if (command == CMD_OUT_DIAG) {
		size = out_diag(command);
	} else if (command == CMD_SET_TEMP) {
		size = set_temp(command);
	} else if (command == CMD_SET_U1) {
		size = set_u1(command);
	} else if (command == CMD_SET_F1) {
		size = set_f1(command);
	} else if (command == CMD_SET_U2) {
		size = set_u2(command);
	} else if (command == CMD_SET_F2) {
		size = set_f2(command);
	} else if (command == CMD_SET_PROG) {
		size = set_prog(command);
	} else if (command == CMD_GET_DEVICE_ID) {
		size = get_device_id(command);
	} else if (command == CMD_GET_TEMP) {
		size = get_temp(command);
	} else if (command == CMD_GET_CONFIG) {
		size = get_config(command);
	} else if (command == CMD_SET_CONFIG) {
		size = set_config(command);
	} else if (command == CMD_CLICK) {
		size = set_click(command);
	} else if (command == CMD_GET_STATUS) {
		size = get_status(command);
	} else if (command == CMD_GET_FW) {
		size = get_fw(command);
	} else {
		return false;
	}
	sendBuffer(size);
	return true;

}

bool read_usb(void) {
	// read cmd
	uint8_t command, buffer_size, size = 0, crc = 0, crc_calc = 0,
			cancel = 0xfc, idx;
	init_buffer();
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
	if (command == CMD_PING) {
		size = ping(command);
	} else if (command == CMD_GET_PROC) {
		size = get_proc(command);
	} else if (command == CMD_SET_PROC) {
		size = set_proc(command);
	} else if (command == CMD_IN_DIAG) {
		size = in_diag(command);
	} else if (command == CMD_OUT_DIAG) {
		size = out_diag(command);
	} else if (command == CMD_SET_TEMP) {
		size = set_temp(command);
	} else if (command == CMD_SET_U1) {
		size = set_u1(command);
	} else if (command == CMD_SET_F1) {
		size = set_f1(command);
	} else if (command == CMD_SET_U2) {
		size = set_u2(command);
	} else if (command == CMD_SET_F2) {
		size = set_f2(command);
	} else if (command == CMD_SET_PROG) {
		size = set_prog(command);
	} else if (command == CMD_GET_DEVICE_ID) {
		size = get_device_id(command);
	} else if (command == CMD_GET_TEMP) {
		size = get_temp(command);
	} else if (command == CMD_GET_CONFIG) {
		size = get_config(command);
	} else if (command == CMD_SET_CONFIG) {
		size = set_config(command);
	} else if (command == CMD_CLICK) {
		size = set_click(command);
	} else if (command == CMD_GET_STATUS) {
		size = get_status(command);
	} else {
		return false;
	}
	sendBuffer(size);
	return true;
}

void pid_init(void) {
	proc.temperature = temp_min;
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

//	char str[100];
//	sprintf(str, "power%02d", (int)CalcPowerHeater);
//	GUI_DispStringAt(str, 210, 20);
//	sprintf(str, "e1%02d", electrod1.heater.state);
//	GUI_DispStringAt(str, 210, 40);
//	sprintf(str, "e2%02d", electrod2.heater.state);
//	GUI_DispStringAt(str, 210, 60);

	electrod1.heater.power = CalcPowerHeater;
	electrod2.heater.power = CalcPowerHeater;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	HAL_ADC_Stop_DMA(&hadc1);
	electrod1.heater.adc.state = STATE_END;
	electrod2.heater.adc.state = STATE_END;
}

uint16_t current_measurement(void) {
	uint32_t timeout_ms;
	HAL_ADC_MspInit(&hadc1);
	electrod1.heater.adc.state = STATE_START;
	electrod2.heater.adc.state = STATE_START;
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*) adc_res, 4);
	timeout_ms = HAL_GetTick() + 50;
	while ((electrod1.heater.adc.state != STATE_END)
			&& (electrod2.heater.adc.state != STATE_END)) {
		if (HAL_GetTick() > timeout_ms) {
			electrod1.heater.adc.status = STATUS_ERR;
			electrod2.heater.adc.status = STATUS_ERR;
			break;
		}
		osDelay(1);
	}
	electrod1.heater.adc.status = STATUS_OK;
	electrod2.heater.adc.status = STATUS_OK;
	return (uint16_t) adc_res[0];
}

void heater1_on(void) {
	HAL_GPIO_WritePin(Heater2_GPIO_Port, Heater2_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Heater1_GPIO_Port, Heater1_Pin, GPIO_PIN_SET);
	electrod1.heater.state = STATE_ON;
	HAL_Delay(5);
	electrod1.heater.current.val = current_measurement();
	electrod2.heater.current.val = electrod1.heater.current.val;
	if ((electrod1.heater.current.val > heater_without_ds_current_min)
			&& (electrod1.heater.current.val < heater_without_ds_current_max)) {
		config.heater_type = HEATER_WITHOUT_DS;
		electrod1.heater.power = electrod2.heater.power = 255;
	} else {
		config.heater_type = HEATER_WITH_DS;
	}
}

void heater_off(void) {
	HAL_GPIO_WritePin(Heater1_GPIO_Port, Heater1_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Heater2_GPIO_Port, Heater2_Pin, GPIO_PIN_RESET);
	electrod1.heater.state = STATE_OFF;
	HAL_Delay(5);
	electrod1.heater.current.val = current_measurement();
	electrod2.heater.current.val = electrod1.heater.current.val;
}

void heater2_on(void) {
	HAL_GPIO_WritePin(Heater1_GPIO_Port, Heater1_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Heater2_GPIO_Port, Heater2_Pin, GPIO_PIN_SET);
	electrod2.heater.state = STATE_ON;
	HAL_Delay(5);
	electrod1.heater.current.val = current_measurement();
	electrod2.heater.current.val = electrod1.heater.current.val;
	if ((electrod1.heater.current.val > heater_without_ds_current_min)
			&& (electrod1.heater.current.val < heater_without_ds_current_max)) {
		config.heater_type = HEATER_WITHOUT_DS;
		electrod1.heater.power = electrod2.heater.power = 255;
	} else {
		config.heater_type = HEATER_WITH_DS;
	}
}

void heater1_power(uint8_t on) {
	if (electrod1.heater.power == 0) {
		heater_off();
		return;
	}
	// if config.hea HEATER_WITH_DS
	if (config.heater_type == HEATER_WITH_DS)
		if (on == 1) {
			heater1_on();
			if (electrod1.heater.current.val < electrod1.heater.current.min) {
				heater_off();
				electrod1.heater.status = STATUS_ERR;
				electrod1.heater.err.state = ERR_ON_MIN;
				electrod1.heater.err.val = electrod1.heater.current.val;
				return;
			}
			if (electrod1.heater.current.val > electrod1.heater.current.max) {
				heater_off();
				electrod1.heater.status = STATUS_ERR;
				electrod1.heater.err.state = ERR_ON_MAX;
				electrod1.heater.err.val = electrod1.heater.current.val;
				return;
			}
			electrod1.heater.status = STATUS_OK;
			electrod1.heater.err.state = ERR_NO;
			add_debug_log("HEATER1_DS");
		} else {
			heater_off();
			add_debug_log("HEATER1_DS");
			if ((electrod2.heater.state == STATE_OFF)
					&& (electrod1.heater.current.val
							> electrod1.heater.current.min)) {
				electrod1.heater.status = STATUS_ERR;
				electrod1.heater.err.val = electrod1.heater.current.val;
				electrod1.heater.err.state = ERR_OFF_MIN;
			}
		}
	if (config.heater_type == HEATER_WITHOUT_DS) {
		if (on == 1) {
			heater1_on();
			add_debug_log("HEATER1");
			if (electrod1.heater.current.val > heater_without_ds_current_max) {
				heater_off();
				electrod1.heater.status = STATUS_ERR;
				electrod1.heater.err.state = ERR_ON_MIN;
				electrod1.heater.err.val = electrod1.heater.current.val;
				return;
			}
			electrod1.heater.status = STATUS_OK;
			electrod1.heater.err.state = ERR_NO;
		} else {
			heater_off();
		}
	}
}

void heater2_power(uint8_t on) {
	if (electrod2.heater.power == 0) {
		heater_off();
		return;
	}
	if (config.heater_type == HEATER_WITH_DS)
		if (on == 1) {
			heater2_on();
			if (electrod2.heater.current.val < electrod2.heater.current.min) {
				heater_off();
				electrod2.heater.err.val = electrod2.heater.current.val;
				electrod2.heater.status = STATUS_ERR;
				electrod2.heater.err.state = ERR_ON_MIN;
				return;
			}
			if (electrod2.heater.current.val > electrod2.heater.current.max) {
				heater_off();
				electrod2.heater.status = STATUS_ERR;
				electrod2.heater.err.state = ERR_ON_MAX;
				electrod2.heater.err.val = electrod2.heater.current.val;
				return;
			}
			electrod2.heater.status = STATUS_OK;
			electrod2.heater.err.state = ERR_NO;
			add_debug_log("HEATER2_DS");
		} else {
			heater_off();
			add_debug_log("HEATER2_DS");
			if ((electrod1.heater.state == STATE_OFF)
					&& (electrod2.heater.current.val
							> electrod2.heater.current.min)) {
				electrod2.heater.err.val = electrod2.heater.current.val;
				electrod2.heater.status = STATUS_ERR;
				electrod2.heater.err.state = ERR_OFF_MIN;
			}
		}
	if (config.heater_type == HEATER_WITHOUT_DS) {
		if (on == 1) {
			heater2_on();
			add_debug_log("HEATER2");
			if (electrod2.heater.current.val > heater_without_ds_current_max) {
				heater_off();
				electrod2.heater.status = STATUS_ERR;
				electrod2.heater.err.state = ERR_ON_MIN;
				electrod2.heater.err.val = electrod2.heater.current.val;
				return;
			}
			electrod2.heater.status = STATUS_OK;
			electrod2.heater.err.state = ERR_NO;
		} else {
			add_debug_log("HEATER2");
			heater_off();
		}
	}
}

void electrod_init(void) {
	electrod1.pulse.state = STATE_OFF;
	electrod1.heater.dallas.temperature = temp_min;
	// sprintf(electrod1.heater.dallas.temperature_str, "%d °C" ,temp_min);
	electrod1.heater.status = STATUS_OK;
	electrod1.heater.err.state = ERR_NO;
	electrod1.heater.err.val = 0;
	electrod1.heater.dallas.status = STATUS_OK;
	electrod1.heater.pid.state = STATE_OFF;
	electrod1.heater.current.min = 30;
	electrod1.heater.current.max = 600;

	electrod2.pulse.state = STATE_OFF;
	electrod2.heater.dallas.temperature = temp_min;
	electrod2.heater.status = STATUS_OK;
	electrod2.heater.err.state = ERR_NO;
	electrod2.heater.err.val = 0;
	electrod2.heater.current.val = 0;
	electrod2.heater.dallas.status = STATUS_OK;
	electrod2.heater.pid.state = STATE_OFF;
	electrod2.heater.current.min = 30;
	electrod2.heater.current.max = 600;

	heater_off();
}

//void heater_definition() {
//	/*
//	 heater_type тип нагревателя электрода:
//	 1 - нагреватель с внутренней термостабилизацией. 12 вольт включено постоянно
//	 2 - управление нагревателем по DS. При ошибке DS нагрев переходит на 50%.
//	 */
//
//	// Отключаем pid
//	electrod1.heater.pid.state = STATE_OFF;
//	electrod2.heater.pid.state = STATE_OFF;
//
//	// определяем тип нагревателя
//	heater1_on();
//	// выключаем нагреватель
//	heater_off();
//	electrod1.heater.pid.state = STATE_ON;
//	electrod2.heater.pid.state = STATE_ON;
//}

void heater_test(void) {
	// Отключаем pid
	electrod1.heater.pid.state = STATE_OFF;
	electrod2.heater.pid.state = STATE_OFF;

	// Сбрасываем статус
	electrod1.heater.status = STATUS_OK;
	electrod2.heater.status = STATUS_OK;
	electrod1.heater.err.state = ERR_NO;
	electrod2.heater.err.state = ERR_NO;
	electrod1.heater.err.val = 0;
	electrod2.heater.err.val = 0;
	// выключаем нагреватель
	heater_off();
	// проверяем на КЗ

	// тока не должно быть
	if (electrod1.heater.current.val > electrod1.heater.current.min) {
		electrod1.heater.err.val = electrod1.heater.current.val;
		electrod1.heater.err.state = ERR_OFF_TEST;
		electrod1.heater.status = STATUS_ERR;
		return;
	}

	if (electrod2.heater.current.val > electrod2.heater.current.min) {
		electrod2.heater.err.val = electrod2.heater.current.val;
		electrod2.heater.err.state = ERR_OFF_TEST;
		electrod2.heater.status = STATUS_ERR;
		return;
	}

	if (config.heater_type == HEATER_WITH_DS) {
		// проверяем нагреватель1
		heater1_on();
		if ((electrod1.heater.current.val < electrod1.heater.current.min)
				|| (electrod1.heater.current.val > electrod1.heater.current.max)) {
			heater_off();
			electrod1.heater.status = STATUS_ERR;
			electrod1.heater.err.val = electrod1.heater.current.val;
			electrod1.heater.err.state = ERR_ON_TEST;
			xSemaphoreGive(screen_refresh);
			return;
		}
		// проверяем нагреватель2
		heater2_on();
		if ((electrod2.heater.current.val < electrod2.heater.current.min)
				|| (electrod2.heater.current.val > electrod2.heater.current.max)) {
			heater_off();
			electrod2.heater.status = STATUS_ERR;
			electrod2.heater.err.val = electrod2.heater.current.val;
			electrod2.heater.err.state = ERR_ON_TEST;
			xSemaphoreGive(screen_refresh);
			return;
		}
	}

	heater_off();

	electrod1.heater.pid.state = STATE_ON;
	electrod2.heater.pid.state = STATE_ON;

	return;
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
	osThreadDef(myTaskDallas, StartTask01, osPriorityIdle, 0, 256);
	myTaskDallasHandle = osThreadCreate(osThread(myTaskDallas), NULL);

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
			electrod1.heater.dallas.temperature = temp_min;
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
				init_readBuffer();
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
						proc.temperature = temp_min;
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
	char str[20];
	int tr = 0;
	int screenShiftY = 15;
	for (;;) {
		//  GRAPHICS_MainTask
		xSemaphoreTake(screen_refresh, portMAX_DELAY);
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
			} else {
				ClearTimeProc();
				tr = 0;
			}
		} else if (screen == SCREEN_START) {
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
		} else if (screen == SCREEN_COURSE) {
			// Номер курса
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_WHITE);
			sprintf(str, "\xca\xf3\xf0\xf1\x20\x4e\x20%d", proc.course);
			GUI_DispStringAt(str, 60, 90);
		} else if (screen == SCREEN_PAUSE) {
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_WHITE);
			sprintf(str, "\xca\xf3\xf0\xf1\x20\x4e\x20%d", proc.course);
			GUI_DispStringAt(str, 60, 90);
		} else if (screen == SCREEN_RUN) {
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
		} else if (screen == SCREEN_PROC_END) {
			// Процедура завершена
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_LIGHTRED);

			GUI_DispStringAt("\xcf\xf0\xee\xf6\xe5\xe4\xf3\xf0\xe0", 55, 70);
			GUI_DispStringAt("\xe7\xe0\xe2\xe5\xf0\xf8\xe5\xed\xe0", 55, 120);
		} else if (screen == SCREEN_END) {
			// Курс завершен
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_LIGHTRED);
			GUI_DispStringAt("\xca\xf3\xf0\xf1", 105, 70);
			GUI_DispStringAt("\xe7\xe0\xe2\xe5\xf0\xf8\xe5\xed", 65, 120);
		} else if (screen == SCREEN_FULL_END) {
			// Курсы завершены
			GUI_SetFont(&GUI_FontCourierNew47);
			GUI_SetColor(GUI_LIGHTRED);
			GUI_DispStringAt("\xca\xf3\xf0\xf1\xfb", 100, 70);
			GUI_DispStringAt("\xe7\xe0\xe2\xe5\xf0\xf8\xe5\xed\xfb", 50, 120);
		} else if (screen == SCREEN_DIAG) {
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
		} else if (screen == SCREEN_DEBUG) {
			display_log();
		}
		osDelay(1);
	}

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
				proc.course = course_count;
				for (uint8_t i = course_current + 1; i < course_count; i++) {
					if (eeprom[i].cnt > 0) {
						proc.course = i;
						break;
					}
				}
				proc.cnt = eeprom[proc.course].cnt;
				if ((proc.course <= course_count) && (proc.cnt > 0)) {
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
			proc.temperature = temp_min;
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

/* USER CODE END Header_StartTask08 */
void StartTask08(void const *argument) {
	/* USER CODE BEGIN StartTask08 */
	/* Infinite loop */
	// heater
	electrod1.heater.power = electrod2.heater.power = 50;
	int Pulse = 4;
	float MinTime = SensorUpdateTime / 255;
	float duration = 0;
	int state = 0;
	heater_test();
	pid_init();

	for (;;) {
		// to 0
		if ( xSemaphoreTake(sHeater, 1000 ) != pdPASS) {
			if (state == 0) {
				state = 1;
				heater1_power(0);
				heater2_power(0);
				add_debug_log("I1: %u I2: %u off", electrod1.heater.current.val, electrod2.heater.current.val);
				duration = (MaxPowerHeater - electrod2.heater.power * MinTime)
						/ Pulse;
				osTimerStart(HeaterTimerHandle, duration);
			} else if (state == 1) {
				// начинаем цикл
				// включаем 1 элекрод
				state = 2;
				heater1_power(1);
				add_debug_log("I1: %u on", electrod1.heater.current.val);
				duration = (electrod1.heater.power * MinTime) / Pulse;
				osTimerStart(HeaterTimerHandle, duration);
			} else if (state == 2) {
				// начинаем цикл
				// включаем 2 элекрод
				state = 0;
				heater2_power(1);
				add_debug_log("I2: %u on", electrod2.heater.current.val);
				duration = (electrod2.heater.power * MinTime) / Pulse;
				osTimerStart(HeaterTimerHandle, duration);
			} else {
				state = 0;
				heater1_power(0);
				heater2_power(0);
			}
		}
		osDelay(1);
	}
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
