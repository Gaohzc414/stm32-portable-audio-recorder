/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "fatfs.h"
#include "sdio.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_driver_sd.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  AUDIO_MODE_VOICE = 0,
  AUDIO_MODE_MUSIC
} AudioMode_t;

typedef struct
{
  AudioMode_t mode;
  uint32_t sample_rate_hz;
  uint32_t record_seconds;
  char file_prefix[6];
} AudioConfig_t;

typedef struct
{
  uint8_t enabled;
  uint16_t voice_gate_adc;
  uint16_t music_gate_adc;
} AudioDspConfig_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_DMA_BUFFER_SIZE 4096U
#define AUDIO_TIMER_CLOCK_HZ 72000000U
#define AUDIO_VOICE_SAMPLE_RATE_HZ 8000U
#define AUDIO_MUSIC_SAMPLE_RATE_HZ 48000U
#define AUDIO_RAW_RECORD_SECONDS 5U
#define AUDIO_DEFAULT_RECORD_SECONDS 5U
#define AUDIO_WAV_HEADER_SIZE    44U
#define AUDIO_PREFIX_MAX_LEN     5U
#define AUDIO_VOICE_NOISE_GATE_ADC_COUNTS 18U
#define AUDIO_MUSIC_NOISE_GATE_ADC_COUNTS 4U
#define AUDIO_MAX_NOISE_GATE_ADC_COUNTS   255U
#define AUDIO_PCM_GAIN_SHIFT              5U
#define UI_CMD_LINE_SIZE         48U
#define UI_UART_RX_RING_SIZE     256U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint16_t g_adc_dma_buf[ADC_DMA_BUFFER_SIZE];
static int16_t g_pcm_write_buf[ADC_DMA_BUFFER_SIZE / 2U];
static volatile uint32_t g_adc_half_count = 0;
static volatile uint32_t g_adc_full_count = 0;
static volatile uint8_t g_adc_half_ready = 0;
static volatile uint8_t g_adc_full_ready = 0;
static volatile uint32_t g_adc_overrun_count = 0;
static AudioConfig_t g_audio_config = {
  AUDIO_MODE_VOICE,
  AUDIO_VOICE_SAMPLE_RATE_HZ,
  AUDIO_DEFAULT_RECORD_SECONDS,
  "VOICE"
};
static AudioDspConfig_t g_audio_dsp_config = {
  1U,
  AUDIO_VOICE_NOISE_GATE_ADC_COUNTS,
  AUDIO_MUSIC_NOISE_GATE_ADC_COUNTS
};
static char g_cmd_line[UI_CMD_LINE_SIZE];
static uint32_t g_cmd_line_len = 0;
static uint8_t g_uart_rx_byte = 0;
static volatile uint16_t g_uart_rx_head = 0;
static volatile uint16_t g_uart_rx_tail = 0;
static volatile uint32_t g_uart_rx_overflow = 0;
static uint8_t g_uart_rx_ring[UI_UART_RX_RING_SIZE];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Audio_PrintBlockStats(const uint16_t *buf, uint32_t len, const char *tag);
static FRESULT Audio_OpenNextRawFile(char *path, uint32_t path_len);
static FRESULT Audio_WriteRawBlock(const uint16_t *buf,
                                   uint32_t block_bytes,
                                   uint32_t target_bytes,
                                   uint32_t *written_total);
static void Audio_RecordRawToSd(uint32_t seconds);
static void Audio_BuildWavHeader(uint8_t *header, uint32_t data_bytes);
static FRESULT Audio_OpenNextWavFile(char *path, uint32_t path_len);
static FRESULT Audio_WriteWavBlock(const uint16_t *buf,
                                   uint32_t sample_count,
                                   uint32_t target_data_bytes,
                                   uint32_t *data_written);
static uint16_t Audio_CurrentNoiseGate(void);
static void Audio_ProcessPcmBlock(const uint16_t *adc_buf,
                                  int16_t *pcm_buf,
                                  uint32_t sample_count);
static void Audio_RecordWavToSd(uint32_t seconds);
static void Audio_MonitorAdcStats(uint32_t report_count);
static const char *Audio_ModeName(AudioMode_t mode);
static HAL_StatusTypeDef Audio_ConfigureTimer(uint32_t sample_rate_hz);
static void Audio_SetMode(AudioMode_t mode);
static void Audio_SetDuration(uint32_t seconds);
static void Audio_SetPrefix(const char *prefix);
static void Audio_SetDspEnabled(uint8_t enabled);
static void Audio_SetNoiseGate(uint32_t gate_adc_counts);
static void Audio_PrintConfig(void);
static void SD_TestWriteFile(void);
static void SD_PrintLowLevelStatus(const char *tag);
static int UI_StrEqualIgnoreCase(const char *a, const char *b);
static int UI_StrStartsWithIgnoreCase(const char *text, const char *prefix);
static void UI_PrintMenu(void);
static void UI_ProcessInputByte(uint8_t ch);
static void UI_ProcessCommandLine(const char *line);
static void UI_StartUartReceive(void);
static int UI_ReadUartByte(uint8_t *ch);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int fputc(int ch, FILE *f)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

static void Audio_PrintBlockStats(const uint16_t *buf, uint32_t len, const char *tag)
{
  uint32_t i;
  uint32_t sum = 0;
  uint16_t min = 4095;
  uint16_t max = 0;

  for (i = 0; i < len; i++)
  {
    uint16_t sample = buf[i];
    sum += sample;
    if (sample < min)
    {
      min = sample;
    }
    if (sample > max)
    {
      max = sample;
    }
  }

  printf("%s block: min=%u, max=%u, avg=%lu\r\n",
         tag,
         min,
         max,
         (unsigned long)(sum / len));
}

static FRESULT Audio_OpenNextRawFile(char *path, uint32_t path_len)
{
  FRESULT res;
  FILINFO file_info;
  uint32_t index;

  for (index = 0; index < 1000U; index++)
  {
    if (snprintf(path, path_len, "0:/REC%03lu.RAW", (unsigned long)index) >= (int)path_len)
    {
      return FR_INVALID_NAME;
    }
    res = f_stat(path, &file_info);
    if (res == FR_NO_FILE)
    {
      return f_open(&SDFile, path, FA_CREATE_NEW | FA_WRITE);
    }
    if (res != FR_OK)
    {
      return res;
    }
  }

  return FR_EXIST;
}

static FRESULT Audio_WriteRawBlock(const uint16_t *buf,
                                   uint32_t block_bytes,
                                   uint32_t target_bytes,
                                   uint32_t *written_total)
{
  FRESULT res;
  UINT bytes_written = 0;
  uint32_t bytes_to_write;

  if (*written_total >= target_bytes)
  {
    return FR_OK;
  }

  bytes_to_write = target_bytes - *written_total;
  if (bytes_to_write > block_bytes)
  {
    bytes_to_write = block_bytes;
  }

  res = f_write(&SDFile, buf, bytes_to_write, &bytes_written);
  if ((res != FR_OK) || (bytes_written != bytes_to_write))
  {
    printf("raw f_write failed, res=%u, written=%u, expected=%lu\r\n",
           res,
           bytes_written,
           (unsigned long)bytes_to_write);
    return (res != FR_OK) ? res : FR_DISK_ERR;
  }

  *written_total += bytes_written;
  return FR_OK;
}

static void Audio_RecordRawToSd(uint32_t seconds)
{
  FRESULT res;
  char raw_path[32];
  uint32_t target_bytes = seconds * g_audio_config.sample_rate_hz * sizeof(uint16_t);
  uint32_t written_total = 0;
  uint32_t next_report_bytes = 0;
  const uint32_t half_block_bytes = (ADC_DMA_BUFFER_SIZE / 2U) * sizeof(uint16_t);

  printf("\r\nRAW record start: %lu seconds, target=%lu bytes\r\n",
         (unsigned long)seconds,
         (unsigned long)target_bytes);

  res = f_mount(&SDFatFS, (TCHAR const *)SDPath, 1);
  if (res != FR_OK)
  {
    printf("record f_mount failed, res=%u\r\n", res);
    return;
  }

  res = Audio_OpenNextRawFile(raw_path, sizeof(raw_path));
  if (res != FR_OK)
  {
    printf("record f_open failed, res=%u\r\n", res);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }
  printf("record file: %s\r\n", raw_path);

  g_adc_half_count = 0;
  g_adc_full_count = 0;
  g_adc_half_ready = 0;
  g_adc_full_ready = 0;
  g_adc_overrun_count = 0;

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma_buf, ADC_DMA_BUFFER_SIZE) != HAL_OK)
  {
    printf("HAL_ADC_Start_DMA failed\r\n");
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    printf("HAL_TIM_Base_Start failed\r\n");
    (void)HAL_ADC_Stop_DMA(&hadc1);
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  while (written_total < target_bytes)
  {
    if (g_adc_half_ready != 0)
    {
      g_adc_half_ready = 0;
      res = Audio_WriteRawBlock(&g_adc_dma_buf[0],
                                half_block_bytes,
                                target_bytes,
                                &written_total);
      if (res != FR_OK)
      {
        break;
      }
    }

    if (g_adc_full_ready != 0)
    {
      g_adc_full_ready = 0;
      res = Audio_WriteRawBlock(&g_adc_dma_buf[ADC_DMA_BUFFER_SIZE / 2U],
                                half_block_bytes,
                                target_bytes,
                                &written_total);
      if (res != FR_OK)
      {
        break;
      }
    }

    if (written_total >= next_report_bytes)
    {
      next_report_bytes += g_audio_config.sample_rate_hz * sizeof(uint16_t);
      printf("record progress: %lu/%lu bytes\r\n",
             (unsigned long)written_total,
             (unsigned long)target_bytes);
    }
  }

  (void)HAL_TIM_Base_Stop(&htim3);
  (void)HAL_ADC_Stop_DMA(&hadc1);

  if (res == FR_OK)
  {
    res = f_sync(&SDFile);
    if (res != FR_OK)
    {
      printf("record f_sync failed, res=%u\r\n", res);
    }
  }

  (void)f_close(&SDFile);
  (void)f_mount(NULL, (TCHAR const *)SDPath, 0);

  printf("RAW record done: file=%s, bytes=%lu, half=%lu, full=%lu, overrun=%lu, res=%u\r\n",
         raw_path,
         (unsigned long)written_total,
         (unsigned long)g_adc_half_count,
         (unsigned long)g_adc_full_count,
         (unsigned long)g_adc_overrun_count,
         res);
}

static void Audio_BuildWavHeader(uint8_t *header, uint32_t data_bytes)
{
  uint32_t file_size = data_bytes + AUDIO_WAV_HEADER_SIZE - 8U;
  uint32_t byte_rate = g_audio_config.sample_rate_hz * sizeof(int16_t);
  uint16_t block_align = sizeof(int16_t);
  uint16_t bits_per_sample = 16U;

  memcpy(&header[0], "RIFF", 4);
  header[4] = (uint8_t)(file_size);
  header[5] = (uint8_t)(file_size >> 8);
  header[6] = (uint8_t)(file_size >> 16);
  header[7] = (uint8_t)(file_size >> 24);
  memcpy(&header[8], "WAVE", 4);
  memcpy(&header[12], "fmt ", 4);
  header[16] = 16U;
  header[17] = 0U;
  header[18] = 0U;
  header[19] = 0U;
  header[20] = 1U;
  header[21] = 0U;
  header[22] = 1U;
  header[23] = 0U;
  header[24] = (uint8_t)(g_audio_config.sample_rate_hz);
  header[25] = (uint8_t)(g_audio_config.sample_rate_hz >> 8);
  header[26] = (uint8_t)(g_audio_config.sample_rate_hz >> 16);
  header[27] = (uint8_t)(g_audio_config.sample_rate_hz >> 24);
  header[28] = (uint8_t)(byte_rate);
  header[29] = (uint8_t)(byte_rate >> 8);
  header[30] = (uint8_t)(byte_rate >> 16);
  header[31] = (uint8_t)(byte_rate >> 24);
  header[32] = (uint8_t)(block_align);
  header[33] = (uint8_t)(block_align >> 8);
  header[34] = (uint8_t)(bits_per_sample);
  header[35] = (uint8_t)(bits_per_sample >> 8);
  memcpy(&header[36], "data", 4);
  header[40] = (uint8_t)(data_bytes);
  header[41] = (uint8_t)(data_bytes >> 8);
  header[42] = (uint8_t)(data_bytes >> 16);
  header[43] = (uint8_t)(data_bytes >> 24);
}

static FRESULT Audio_OpenNextWavFile(char *path, uint32_t path_len)
{
  FRESULT res;
  FILINFO file_info;
  uint32_t index;

  for (index = 0; index < 1000U; index++)
  {
    if (snprintf(path,
                 path_len,
                 "0:/%s%03lu.WAV",
                 g_audio_config.file_prefix,
                 (unsigned long)index) >= (int)path_len)
    {
      return FR_INVALID_NAME;
    }
    res = f_stat(path, &file_info);
    if (res == FR_NO_FILE)
    {
      return f_open(&SDFile, path, FA_CREATE_NEW | FA_WRITE);
    }
    if (res != FR_OK)
    {
      return res;
    }
  }

  (void)path_len;
  return FR_EXIST;
}

static FRESULT Audio_WriteWavBlock(const uint16_t *buf,
                                   uint32_t sample_count,
                                   uint32_t target_data_bytes,
                                   uint32_t *data_written)
{
  FRESULT res;
  UINT bytes_written = 0;
  uint32_t samples_to_write = sample_count;
  uint32_t bytes_left;
  uint32_t bytes_to_write;

  if (*data_written >= target_data_bytes)
  {
    return FR_OK;
  }

  bytes_left = target_data_bytes - *data_written;
  if ((samples_to_write * sizeof(int16_t)) > bytes_left)
  {
    samples_to_write = bytes_left / sizeof(int16_t);
  }

  if (samples_to_write == 0U)
  {
    return FR_OK;
  }

  Audio_ProcessPcmBlock(buf, g_pcm_write_buf, samples_to_write);

  bytes_to_write = samples_to_write * sizeof(int16_t);
  res = f_write(&SDFile, g_pcm_write_buf, bytes_to_write, &bytes_written);
  if ((res != FR_OK) || (bytes_written != bytes_to_write))
  {
    printf("wav f_write failed, res=%u, written=%u, expected=%lu\r\n",
           res,
           bytes_written,
           (unsigned long)bytes_to_write);
    return (res != FR_OK) ? res : FR_DISK_ERR;
  }

  *data_written += bytes_written;
  return FR_OK;
}

static uint16_t Audio_CurrentNoiseGate(void)
{
  return (g_audio_config.mode == AUDIO_MODE_MUSIC) ?
         g_audio_dsp_config.music_gate_adc :
         g_audio_dsp_config.voice_gate_adc;
}

static void Audio_ProcessPcmBlock(const uint16_t *adc_buf,
                                  int16_t *pcm_buf,
                                  uint32_t sample_count)
{
  uint32_t i;
  int32_t dc_sum = 0;
  int32_t dc_center;
  uint16_t noise_gate = Audio_CurrentNoiseGate();

  for (i = 0; i < sample_count; i++)
  {
    dc_sum += adc_buf[i];
  }
  dc_center = dc_sum / (int32_t)sample_count;

  for (i = 0; i < sample_count; i++)
  {
    int32_t centered = (int32_t)adc_buf[i] - dc_center;
    int32_t pcm;

    if ((g_audio_dsp_config.enabled != 0U) && (noise_gate > 0U))
    {
      if (centered > (int32_t)noise_gate)
      {
        centered -= (int32_t)noise_gate;
      }
      else if (centered < -(int32_t)noise_gate)
      {
        centered += (int32_t)noise_gate;
      }
      else
      {
        centered = 0;
      }
    }

    pcm = centered << AUDIO_PCM_GAIN_SHIFT;
    if (pcm > 32767)
    {
      pcm = 32767;
    }
    else if (pcm < -32768)
    {
      pcm = -32768;
    }
    pcm_buf[i] = (int16_t)pcm;
  }
}

static void Audio_RecordWavToSd(uint32_t seconds)
{
  FRESULT res;
  uint8_t bsp_status;
  uint8_t card_detected;
  UINT bytes_written = 0;
  char wav_path[32];
  uint8_t wav_header[AUDIO_WAV_HEADER_SIZE];
  uint32_t target_data_bytes = seconds * g_audio_config.sample_rate_hz * sizeof(int16_t);
  uint32_t data_written = 0;
  uint32_t report_step_bytes = g_audio_config.sample_rate_hz * sizeof(int16_t);
  uint32_t next_report_bytes = report_step_bytes;
  const uint32_t half_block_samples = ADC_DMA_BUFFER_SIZE / 2U;

  printf("\r\nRecording started.\r\n");
  printf("mode=%s, rate=%lu Hz, seconds=%lu, target data=%lu bytes\r\n",
         Audio_ModeName(g_audio_config.mode),
         (unsigned long)g_audio_config.sample_rate_hz,
         (unsigned long)seconds,
         (unsigned long)target_data_bytes);

  card_detected = BSP_SD_IsDetected();
  printf("SD card detected=%u\r\n", card_detected);

  bsp_status = BSP_SD_Init();
  printf("SD init=%u, HAL_SD_Error=0x%08lX\r\n",
         bsp_status,
         (unsigned long)HAL_SD_GetError(&hsd));
  SD_PrintLowLevelStatus("before wav mount");
  if (bsp_status != MSD_OK)
  {
    printf("SD not ready, recording canceled.\r\n");
    return;
  }

  res = f_mount(&SDFatFS, (TCHAR const *)SDPath, 1);
  if (res != FR_OK)
  {
    printf("wav f_mount failed, res=%u\r\n", res);
    SD_PrintLowLevelStatus("after wav mount failed");
    return;
  }

  res = Audio_OpenNextWavFile(wav_path, sizeof(wav_path));
  if (res != FR_OK)
  {
    printf("wav f_open failed, res=%u\r\n", res);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }
  printf("wav file: %s\r\n", wav_path);
  printf("Please wait until \"Recording finished\" before removing the SD card.\r\n");

  Audio_BuildWavHeader(wav_header, 0);
  res = f_write(&SDFile, wav_header, AUDIO_WAV_HEADER_SIZE, &bytes_written);
  if ((res != FR_OK) || (bytes_written != AUDIO_WAV_HEADER_SIZE))
  {
    printf("wav header write failed, res=%u, written=%u\r\n", res, bytes_written);
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  g_adc_half_count = 0;
  g_adc_full_count = 0;
  g_adc_half_ready = 0;
  g_adc_full_ready = 0;
  g_adc_overrun_count = 0;

  if (Audio_ConfigureTimer(g_audio_config.sample_rate_hz) != HAL_OK)
  {
    printf("Audio_ConfigureTimer failed\r\n");
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma_buf, ADC_DMA_BUFFER_SIZE) != HAL_OK)
  {
    printf("HAL_ADC_Start_DMA failed\r\n");
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    printf("HAL_TIM_Base_Start failed\r\n");
    (void)HAL_ADC_Stop_DMA(&hadc1);
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  while (data_written < target_data_bytes)
  {
    if (g_adc_half_ready != 0)
    {
      g_adc_half_ready = 0;
      res = Audio_WriteWavBlock(&g_adc_dma_buf[0],
                                half_block_samples,
                                target_data_bytes,
                                &data_written);
      if (res != FR_OK)
      {
        break;
      }
    }

    if (g_adc_full_ready != 0)
    {
      g_adc_full_ready = 0;
      res = Audio_WriteWavBlock(&g_adc_dma_buf[ADC_DMA_BUFFER_SIZE / 2U],
                                half_block_samples,
                                target_data_bytes,
                                &data_written);
      if (res != FR_OK)
      {
        break;
      }
    }

    if (data_written >= next_report_bytes)
    {
      uint32_t elapsed_seconds = data_written / report_step_bytes;
      uint32_t progress_percent = (data_written * 100U) / target_data_bytes;
      next_report_bytes += report_step_bytes;
      printf("recording... %lu/%lu s, %lu%%\r\n",
             (unsigned long)elapsed_seconds,
             (unsigned long)seconds,
             (unsigned long)progress_percent);
    }
  }

  (void)HAL_TIM_Base_Stop(&htim3);
  (void)HAL_ADC_Stop_DMA(&hadc1);

  if (res == FR_OK)
  {
    Audio_BuildWavHeader(wav_header, data_written);
    res = f_lseek(&SDFile, 0);
    if (res == FR_OK)
    {
      res = f_write(&SDFile, wav_header, AUDIO_WAV_HEADER_SIZE, &bytes_written);
    }
    if ((res != FR_OK) || (bytes_written != AUDIO_WAV_HEADER_SIZE))
    {
      printf("wav header update failed, res=%u, written=%u\r\n", res, bytes_written);
    }
  }

  if (res == FR_OK)
  {
    res = f_sync(&SDFile);
    if (res != FR_OK)
    {
      printf("wav f_sync failed, res=%u\r\n", res);
    }
  }

  (void)f_close(&SDFile);
  (void)f_mount(NULL, (TCHAR const *)SDPath, 0);

  if (res == FR_OK)
  {
    printf("Recording finished.\r\n");
  }
  else
  {
    printf("Recording stopped with error.\r\n");
  }

  printf("file=%s, data=%lu, total=%lu, half=%lu, full=%lu, overrun=%lu, res=%u\r\n",
         wav_path,
         (unsigned long)data_written,
         (unsigned long)(data_written + AUDIO_WAV_HEADER_SIZE),
         (unsigned long)g_adc_half_count,
         (unsigned long)g_adc_full_count,
         (unsigned long)g_adc_overrun_count,
         res);
}

static void Audio_MonitorAdcStats(uint32_t report_count)
{
  uint32_t report_done = 0;
  uint32_t last_report_full_count = 0;

  printf("\r\nADC monitor start: %lu reports\r\n", (unsigned long)report_count);

  g_adc_half_count = 0;
  g_adc_full_count = 0;
  g_adc_half_ready = 0;
  g_adc_full_ready = 0;
  g_adc_overrun_count = 0;

  if (Audio_ConfigureTimer(g_audio_config.sample_rate_hz) != HAL_OK)
  {
    printf("monitor Audio_ConfigureTimer failed\r\n");
    return;
  }

  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma_buf, ADC_DMA_BUFFER_SIZE) != HAL_OK)
  {
    printf("monitor HAL_ADC_Start_DMA failed\r\n");
    return;
  }

  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    printf("monitor HAL_TIM_Base_Start failed\r\n");
    (void)HAL_ADC_Stop_DMA(&hadc1);
    return;
  }

  while (report_done < report_count)
  {
    if (g_adc_half_ready != 0)
    {
      g_adc_half_ready = 0;
    }

    if (g_adc_full_ready != 0)
    {
      g_adc_full_ready = 0;
      if ((g_adc_full_count - last_report_full_count) >= 16U)
      {
        last_report_full_count = g_adc_full_count;
        Audio_PrintBlockStats(&g_adc_dma_buf[ADC_DMA_BUFFER_SIZE / 2U],
                              ADC_DMA_BUFFER_SIZE / 2U,
                              "FULL");
        printf("DMA counts: half=%lu, full=%lu, overrun=%lu\r\n",
               (unsigned long)g_adc_half_count,
               (unsigned long)g_adc_full_count,
               (unsigned long)g_adc_overrun_count);
        report_done++;
      }
    }
  }

  (void)HAL_TIM_Base_Stop(&htim3);
  (void)HAL_ADC_Stop_DMA(&hadc1);
  printf("ADC monitor done.\r\n");
}

static const char *Audio_ModeName(AudioMode_t mode)
{
  return (mode == AUDIO_MODE_MUSIC) ? "music" : "voice";
}

static HAL_StatusTypeDef Audio_ConfigureTimer(uint32_t sample_rate_hz)
{
  uint32_t reload;

  if ((sample_rate_hz == 0U) || ((AUDIO_TIMER_CLOCK_HZ % sample_rate_hz) != 0U))
  {
    return HAL_ERROR;
  }

  reload = (AUDIO_TIMER_CLOCK_HZ / sample_rate_hz) - 1U;
  if (reload > 0xFFFFU)
  {
    return HAL_ERROR;
  }

  (void)HAL_TIM_Base_Stop(&htim3);
  __HAL_TIM_SET_PRESCALER(&htim3, 0U);
  __HAL_TIM_SET_AUTORELOAD(&htim3, reload);
  __HAL_TIM_SET_COUNTER(&htim3, 0U);
  htim3.Init.Prescaler = 0U;
  htim3.Init.Period = reload;

  return HAL_OK;
}

static void Audio_SetMode(AudioMode_t mode)
{
  g_audio_config.mode = mode;
  if (mode == AUDIO_MODE_MUSIC)
  {
    g_audio_config.sample_rate_hz = AUDIO_MUSIC_SAMPLE_RATE_HZ;
    strcpy(g_audio_config.file_prefix, "MUSIC");
  }
  else
  {
    g_audio_config.sample_rate_hz = AUDIO_VOICE_SAMPLE_RATE_HZ;
    strcpy(g_audio_config.file_prefix, "VOICE");
  }

  Audio_PrintConfig();
}

static void Audio_SetDuration(uint32_t seconds)
{
  if ((seconds == 0U) || (seconds > 60U))
  {
    printf("duration out of range, use 1..60 seconds\r\n");
    return;
  }

  g_audio_config.record_seconds = seconds;
  Audio_PrintConfig();
}

static void Audio_SetPrefix(const char *prefix)
{
  uint32_t i;
  uint32_t out = 0;

  if ((prefix == NULL) || (prefix[0] == '\0'))
  {
    printf("empty prefix ignored\r\n");
    return;
  }

  for (i = 0; (prefix[i] != '\0') && (out < AUDIO_PREFIX_MAX_LEN); i++)
  {
    char c = prefix[i];
    if ((c >= 'a') && (c <= 'z'))
    {
      c = (char)(c - 'a' + 'A');
    }

    if (((c >= 'A') && (c <= 'Z')) || ((c >= '0') && (c <= '9')))
    {
      g_audio_config.file_prefix[out++] = c;
    }
  }

  if (out == 0U)
  {
    printf("prefix must contain A-Z or 0-9\r\n");
    return;
  }

  g_audio_config.file_prefix[out] = '\0';
  Audio_PrintConfig();
}

static void Audio_SetDspEnabled(uint8_t enabled)
{
  g_audio_dsp_config.enabled = (enabled != 0U) ? 1U : 0U;
  Audio_PrintConfig();
}

static void Audio_SetNoiseGate(uint32_t gate_adc_counts)
{
  if (gate_adc_counts > AUDIO_MAX_NOISE_GATE_ADC_COUNTS)
  {
    printf("gate out of range, use 0..%lu ADC counts\r\n",
           (unsigned long)AUDIO_MAX_NOISE_GATE_ADC_COUNTS);
    return;
  }

  if (g_audio_config.mode == AUDIO_MODE_MUSIC)
  {
    g_audio_dsp_config.music_gate_adc = (uint16_t)gate_adc_counts;
  }
  else
  {
    g_audio_dsp_config.voice_gate_adc = (uint16_t)gate_adc_counts;
  }

  Audio_PrintConfig();
}

static void Audio_PrintConfig(void)
{
  uint32_t target_bytes = g_audio_config.record_seconds *
                          g_audio_config.sample_rate_hz *
                          sizeof(int16_t);

  printf("\r\nCurrent config:\r\n");
  printf("mode       : %s\r\n", Audio_ModeName(g_audio_config.mode));
  printf("sample rate: %lu Hz\r\n", (unsigned long)g_audio_config.sample_rate_hz);
  printf("bit depth  : 16-bit PCM mono\r\n");
  printf("duration   : %lu seconds\r\n", (unsigned long)g_audio_config.record_seconds);
  printf("prefix     : %sxxx.WAV\r\n", g_audio_config.file_prefix);
  printf("data size  : %lu bytes\r\n", (unsigned long)target_bytes);
  printf("dsp        : %s\r\n", (g_audio_dsp_config.enabled != 0U) ? "on" : "off");
  printf("noise gate : %u ADC counts\r\n", Audio_CurrentNoiseGate());
}

static void SD_TestWriteFile(void)
{
  FRESULT res;
  uint8_t bsp_status;
  uint8_t card_detected;
  UINT bytes_written = 0;
  const char test_line[] = "SDIO FATFS append write test OK\r\n";

  printf("\r\nSD card file test start.\r\n");
  SD_PrintLowLevelStatus("before init");

  if (retSD != 0)
  {
    printf("FATFS_LinkDriver failed, retSD=%u\r\n", retSD);
    return;
  }

  card_detected = BSP_SD_IsDetected();
  printf("BSP_SD_IsDetected=%u\r\n", card_detected);

  bsp_status = BSP_SD_Init();
  printf("BSP_SD_Init=%u, HAL_SD_Error=0x%08lX\r\n",
         bsp_status,
         (unsigned long)HAL_SD_GetError(&hsd));
  SD_PrintLowLevelStatus("after BSP_SD_Init");

  if (bsp_status != MSD_OK)
  {
    printf("SD low-level init failed, skip FatFs mount.\r\n");
    return;
  }

  res = f_mount(&SDFatFS, (TCHAR const *)SDPath, 1);
  if (res != FR_OK)
  {
    printf("f_mount failed, res=%u\r\n", res);
    SD_PrintLowLevelStatus("after f_mount failed");
    return;
  }
  printf("f_mount OK, path=%s\r\n", SDPath);

  res = f_open(&SDFile, "0:/SDTEST.TXT", FA_OPEN_ALWAYS | FA_WRITE);
  if (res != FR_OK)
  {
    printf("f_open failed, res=%u\r\n", res);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  res = f_lseek(&SDFile, f_size(&SDFile));
  if (res != FR_OK)
  {
    printf("f_lseek failed, res=%u\r\n", res);
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  res = f_write(&SDFile, test_line, strlen(test_line), &bytes_written);
  if ((res != FR_OK) || (bytes_written != strlen(test_line)))
  {
    printf("f_write failed, res=%u, written=%u\r\n", res, bytes_written);
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  res = f_sync(&SDFile);
  if (res != FR_OK)
  {
    printf("f_sync failed, res=%u\r\n", res);
    (void)f_close(&SDFile);
    (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
    return;
  }

  (void)f_close(&SDFile);
  (void)f_mount(NULL, (TCHAR const *)SDPath, 0);
  printf("SD write OK: 0:/SDTEST.TXT, bytes=%u\r\n", bytes_written);
}

static void SD_PrintLowLevelStatus(const char *tag)
{
  uint32_t card_state = 0xFFFFFFFFU;

  if (hsd.State == HAL_SD_STATE_READY)
  {
    card_state = HAL_SD_GetCardState(&hsd);
  }

  printf("SD status [%s]: HAL_State=%u, CardState=%u, Error=0x%08lX\r\n",
         tag,
         (unsigned int)hsd.State,
         (unsigned int)card_state,
         (unsigned long)HAL_SD_GetError(&hsd));
}

static void UI_PrintMenu(void)
{
  printf("\r\n=== Portable Audio Recorder Menu ===\r\n");
  printf("r          : record WAV using current config\r\n");
  printf("raw        : record RAW debug sample, 5 seconds\r\n");
  printf("voice      : voice mode, 8 kHz, 16-bit mono\r\n");
  printf("music      : music mode, 48 kHz, 16-bit mono\r\n");
  printf("dur N      : set duration, 1..60 seconds\r\n");
  printf("name ABC   : set filename prefix, max 5 chars\r\n");
  printf("dsp on/off : enable or bypass soft noise gate\r\n");
  printf("gate N     : set current mode noise gate, 0..255 ADC counts\r\n");
  printf("cfg        : show current config\r\n");
  printf("adc        : monitor ADC DMA statistics\r\n");
  printf("test       : test SD card append write\r\n");
  printf("help       : show this menu\r\n");
  printf("Enable newline when sending commands.\r\n");
}

static int UI_StrEqualIgnoreCase(const char *a, const char *b)
{
  while ((*a != '\0') && (*b != '\0'))
  {
    char ca = *a++;
    char cb = *b++;
    if ((ca >= 'A') && (ca <= 'Z'))
    {
      ca = (char)(ca - 'A' + 'a');
    }
    if ((cb >= 'A') && (cb <= 'Z'))
    {
      cb = (char)(cb - 'A' + 'a');
    }
    if (ca != cb)
    {
      return 0;
    }
  }

  return (*a == '\0') && (*b == '\0');
}

static int UI_StrStartsWithIgnoreCase(const char *text, const char *prefix)
{
  while (*prefix != '\0')
  {
    char ct = *text++;
    char cp = *prefix++;
    if ((ct >= 'A') && (ct <= 'Z'))
    {
      ct = (char)(ct - 'A' + 'a');
    }
    if ((cp >= 'A') && (cp <= 'Z'))
    {
      cp = (char)(cp - 'A' + 'a');
    }
    if (ct != cp)
    {
      return 0;
    }
  }

  return 1;
}

static void UI_ProcessInputByte(uint8_t ch)
{
  if ((ch == '\r') || (ch == '\n'))
  {
    if (g_cmd_line_len > 0U)
    {
      g_cmd_line[g_cmd_line_len] = '\0';
      UI_ProcessCommandLine(g_cmd_line);
      g_cmd_line_len = 0U;
    }
    return;
  }

  if ((ch == 0x08U) || (ch == 0x7FU))
  {
    if (g_cmd_line_len > 0U)
    {
      g_cmd_line_len--;
    }
    return;
  }

  if (g_cmd_line_len < (UI_CMD_LINE_SIZE - 1U))
  {
    g_cmd_line[g_cmd_line_len++] = (char)ch;
  }
  else
  {
    g_cmd_line_len = 0U;
    printf("\r\ncommand too long, cleared\r\n");
    UI_PrintMenu();
  }
}

static void UI_ProcessCommandLine(const char *line)
{
  while (*line == ' ')
  {
    line++;
  }

  printf("\r\ncommand: %s\r\n", line);

  if ((UI_StrEqualIgnoreCase(line, "r")) ||
      (UI_StrEqualIgnoreCase(line, "record")))
  {
    Audio_RecordWavToSd(g_audio_config.record_seconds);
    UI_PrintMenu();
  }
  else if (UI_StrEqualIgnoreCase(line, "raw"))
  {
    Audio_RecordRawToSd(AUDIO_RAW_RECORD_SECONDS);
    UI_PrintMenu();
  }
  else if ((UI_StrEqualIgnoreCase(line, "voice")) ||
           (UI_StrEqualIgnoreCase(line, "mode voice")))
  {
    Audio_SetMode(AUDIO_MODE_VOICE);
  }
  else if ((UI_StrEqualIgnoreCase(line, "music")) ||
           (UI_StrEqualIgnoreCase(line, "mode music")))
  {
    Audio_SetMode(AUDIO_MODE_MUSIC);
  }
  else if (UI_StrStartsWithIgnoreCase(line, "dur "))
  {
    Audio_SetDuration((uint32_t)atoi(line + 4));
  }
  else if (UI_StrStartsWithIgnoreCase(line, "name "))
  {
    Audio_SetPrefix(line + 5);
  }
  else if (UI_StrEqualIgnoreCase(line, "dsp on"))
  {
    Audio_SetDspEnabled(1U);
  }
  else if (UI_StrEqualIgnoreCase(line, "dsp off"))
  {
    Audio_SetDspEnabled(0U);
  }
  else if (UI_StrStartsWithIgnoreCase(line, "gate "))
  {
    Audio_SetNoiseGate((uint32_t)atoi(line + 5));
  }
  else if ((UI_StrEqualIgnoreCase(line, "cfg")) ||
           (UI_StrEqualIgnoreCase(line, "config")))
  {
    Audio_PrintConfig();
  }
  else if ((UI_StrEqualIgnoreCase(line, "adc")) ||
           (UI_StrEqualIgnoreCase(line, "monitor")))
  {
    Audio_MonitorAdcStats(5U);
    UI_PrintMenu();
  }
  else if ((UI_StrEqualIgnoreCase(line, "test")) ||
           (UI_StrEqualIgnoreCase(line, "t")))
  {
    SD_TestWriteFile();
    UI_PrintMenu();
  }
  else if ((UI_StrEqualIgnoreCase(line, "help")) ||
           (UI_StrEqualIgnoreCase(line, "h")) ||
           (UI_StrEqualIgnoreCase(line, "?")))
  {
    UI_PrintMenu();
  }
  else
  {
    printf("unknown command: %s\r\n", line);
    UI_PrintMenu();
  }
}

static void UI_StartUartReceive(void)
{
  (void)HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1);
}

static int UI_ReadUartByte(uint8_t *ch)
{
  uint16_t tail;

  if (g_uart_rx_head == g_uart_rx_tail)
  {
    return 0;
  }

  tail = g_uart_rx_tail;
  *ch = g_uart_rx_ring[tail];
  tail++;
  if (tail >= UI_UART_RX_RING_SIZE)
  {
    tail = 0;
  }
  g_uart_rx_tail = tail;
  return 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint16_t next = g_uart_rx_head + 1U;
    if (next >= UI_UART_RX_RING_SIZE)
    {
      next = 0U;
    }

    if (next != g_uart_rx_tail)
    {
      g_uart_rx_ring[g_uart_rx_head] = g_uart_rx_byte;
      g_uart_rx_head = next;
    }
    else
    {
      g_uart_rx_overflow++;
    }

    UI_StartUartReceive();
  }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    g_adc_half_count++;
    if (g_adc_half_ready != 0)
    {
      g_adc_overrun_count++;
    }
    g_adc_half_ready = 1;
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    g_adc_full_count++;
    if (g_adc_full_ready != 0)
    {
      g_adc_overrun_count++;
    }
    g_adc_full_ready = 1;
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_SDIO_SD_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */
  HAL_ADCEx_Calibration_Start(&hadc1);
  printf("\r\nPortable Audio Recorder ADC DMA test start\r\n");
  printf("ADC input: PA2 / ADC1_IN2\r\n");
  SD_TestWriteFile();
  Audio_PrintConfig();
  UI_PrintMenu();
  UI_StartUartReceive();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t cmd;
    while (UI_ReadUartByte(&cmd) != 0)
    {
      UI_ProcessInputByte(cmd);
    }
    HAL_Delay(1);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
