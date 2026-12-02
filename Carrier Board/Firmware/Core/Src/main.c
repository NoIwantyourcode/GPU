/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Five-slot GPU carrier-board master application (Optimized & CCMRAM).
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include <string.h>

/* Private define ------------------------------------------------------------*/
#define GPU_SLOT_COUNT             5U
#define GPU_FRAME_WIDTH_MAX        160U
#define GPU_FRAME_HEIGHT_MAX       120U
#define GPU_PIXEL_BYTES            2U
#define GPU_FRAME_BYTES_MAX        (GPU_FRAME_WIDTH_MAX * GPU_FRAME_HEIGHT_MAX * GPU_PIXEL_BYTES)
#define GPU_USB_HEADER_BYTES       20U
#define GPU_USB_RX_PACKET_BYTES    64U
#define GPU_USB_TX_PACKET_BYTES    64U
#define GPU_TEXT_BYTES_PER_SLOT    4096U
#define GPU_COMPOSITE_BYTES        ((GPU_SLOT_COUNT * GPU_TEXT_BYTES_PER_SLOT) + ((GPU_SLOT_COUNT - 1U) * 2U))
#define GPU_SPI_DATA_CHUNK_BYTES   128U
#define GPU_SPI_REQUEST_HEADER     8U
#define GPU_SPI_RESPONSE_HEADER    9U
#define GPU_SPI_CRC_BYTES          2U
#define GPU_SPI_REQUEST_MAX        (GPU_SPI_REQUEST_HEADER + 4U + GPU_SPI_DATA_CHUNK_BYTES + GPU_SPI_CRC_BYTES)
#define GPU_SPI_RESPONSE_MAX       (GPU_SPI_RESPONSE_HEADER + GPU_TEXT_BYTES_PER_SLOT + GPU_SPI_CRC_BYTES)
#define GPU_SPI_TIMEOUT_MS         1000U
#define GPU_RENDER_TIMEOUT_MS      5000U
#define GPU_USB_TX_TIMEOUT_MS      2000U
#define GPU_SPI_MAX_RETRIES        3U

#define GPU_USB_VERSION            1U
#define GPU_USB_FORMAT_RGB565LE    1U
#define GPU_SPI_VERSION            1U
#define GPU_SPI_REQUEST_SYNC_0     0xC3U
#define GPU_SPI_REQUEST_SYNC_1     0x3CU
#define GPU_SPI_RESPONSE_SYNC_0    0xACU
#define GPU_SPI_RESPONSE_SYNC_1    0x5AU

/* CH572D Command Codes */
enum
{
  GPU_CMD_BEGIN_REGION = 0x10,
  GPU_CMD_WRITE_PIXELS = 0x11,
  GPU_CMD_RENDER       = 0x12,
  GPU_CMD_STATUS       = 0x13,
  GPU_CMD_TEXT_INFO    = 0x14,
  GPU_CMD_READ_TEXT    = 0x15
};

/* Software SPI Channel Configuration Structure */
typedef struct {
    GPIO_TypeDef *sck_port;
    uint16_t      sck_pin;
    GPIO_TypeDef *mosi_port;
    uint16_t      mosi_pin;
    GPIO_TypeDef *miso_port;
    uint16_t      miso_pin;
} Software_SPI_Channel_t;

/* 10 Discrete SPI Channels Mapped to Ports A, B, and C based on Schematic U18 */
static const Software_SPI_Channel_t spi_channels[10] = {
    { GPIOB, GPIO_PIN_0,  GPIOB, GPIO_PIN_10, GPIOA, GPIO_PIN_4  }, // Channel 0 (_1)
    { GPIOB, GPIO_PIN_1,  GPIOB, GPIO_PIN_11, GPIOA, GPIO_PIN_5  }, // Channel 1 (_2)
    { GPIOB, GPIO_PIN_2,  GPIOB, GPIO_PIN_12, GPIOA, GPIO_PIN_6  }, // Channel 2 (_3)
    { GPIOB, GPIO_PIN_3,  GPIOB, GPIO_PIN_13, GPIOA, GPIO_PIN_7  }, // Channel 3 (_4)
    { GPIOB, GPIO_PIN_4,  GPIOB, GPIO_PIN_14, GPIOA, GPIO_PIN_8  }, // Channel 4 (_5)
    { GPIOB, GPIO_PIN_5,  GPIOB, GPIO_PIN_15, GPIOA, GPIO_PIN_9  }, // Channel 5 (_6)
    { GPIOB, GPIO_PIN_6,  GPIOA, GPIO_PIN_0,  GPIOA, GPIO_PIN_10 }, // Channel 6 (_7)
    { GPIOB, GPIO_PIN_7,  GPIOA, GPIO_PIN_1,  GPIOC, GPIO_PIN_14 }, // Channel 7 (_8)
    { GPIOB, GPIO_PIN_8,  GPIOA, GPIO_PIN_2,  GPIOC, GPIO_PIN_13 }, // Channel 8 (_9)
    { GPIOB, GPIO_PIN_9,  GPIOA, GPIO_PIN_3,  GPIOA, GPIO_PIN_15 }  // Channel 9 (_10)
};

/* Private variables placed in Zero-Wait-State CCMRAM (64KB) */
static uint8_t frame_buffer[GPU_FRAME_BYTES_MAX] __attribute__((section(".ccmram")));
static uint8_t composite_buffer[GPU_COMPOSITE_BYTES] __attribute__((section(".ccmram")));
static uint8_t spi_request[GPU_SPI_REQUEST_MAX] __attribute__((section(".ccmram")));
static uint8_t spi_reply[GPU_SPI_RESPONSE_MAX] __attribute__((section(".ccmram")));
static uint8_t usb_tx_packet[GPU_USB_TX_PACKET_BYTES];

static volatile uint8_t usb_rx_pending;
static volatile uint8_t usb_rx_fault;
static volatile uint8_t usb_rx_needs_arm;
static volatile uint16_t usb_rx_length;
static volatile uint8_t usb_tx_complete = 1U;
static uint8_t usb_rx_packet[GPU_USB_RX_PACKET_BYTES];

static uint8_t (*usb_transmit)(uint8_t *buf, uint16_t len);
static uint8_t (*usb_arm_rx)(void);

static uint8_t frame_header[GPU_USB_HEADER_BYTES];
static uint8_t frame_header_used;
static uint32_t frame_payload_expected;
static uint32_t frame_payload_received;
static uint32_t frame_payload_crc;
static uint32_t frame_expected_crc;
static uint16_t frame_width;
static uint16_t frame_height;
static uint16_t frame_sequence;
static uint8_t frame_format;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void DWT_Init(void);
static void Delay_us(uint32_t delay_us);
static void M2_DeselectAll(void);
void Select_M2_Slot(uint8_t slot_index);

__attribute__((always_inline)) static inline uint8_t SPI_BitBang_TransferByte_Fast(const Software_SPI_Channel_t *ch, uint8_t tx_data);
static HAL_StatusTypeDef SPI_BitBang_Transmit(uint8_t channel_idx, const uint8_t *data, uint16_t length);
static HAL_StatusTypeDef SPI_BitBang_TransmitReceive(uint8_t channel_idx, const uint8_t *tx_data, uint8_t *rx_data, uint16_t length);

static HAL_StatusTypeDef GPU_ProcessUsbPacket(const uint8_t *data, uint16_t length);
static HAL_StatusTypeDef GPU_ConsumeUsbByte(uint8_t byte);
static HAL_StatusTypeDef GPU_ProcessFrame(void);
static HAL_StatusTypeDef GPU_DispatchSlot(uint8_t slot, uint16_t sequence);
static HAL_StatusTypeDef GPU_RenderAndFetch(uint8_t slot, uint16_t sequence, uint32_t *composite_length);
static HAL_StatusTypeDef GPU_SendComposite(uint32_t length);
static HAL_StatusTypeDef GPU_WriteUsb(const uint8_t *data, uint32_t length);
static HAL_StatusTypeDef GPU_ReportError(uint8_t error_code);
static HAL_StatusTypeDef M2_Command(uint8_t slot, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length);
static HAL_StatusTypeDef M2_Command_With_Retry(uint8_t slot, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length);
static HAL_StatusTypeDef M2_ValidateReply(uint8_t command, uint16_t sequence, uint16_t expected_payload_length);
static uint16_t CRC16_CCITT(const uint8_t *data, uint32_t length);
static uint32_t CRC32_Update(uint32_t crc, uint8_t byte);
static uint16_t ReadU16LE(const uint8_t *data);
static uint32_t ReadU32LE(const uint8_t *data);
static void WriteU16LE(uint8_t *data, uint16_t value);
static void WriteU32LE(uint8_t *data, uint32_t value);
static void GPU_ResetFrameParser(void);

/* Application entry point ---------------------------------------------------*/
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  DWT_Init();
  M2_DeselectAll();

  while (1)
  {
    if (usb_rx_fault != 0U)
    {
      usb_rx_fault = 0U;
      if (GPU_ReportError(1U) != HAL_OK)
      {
        Error_Handler();
      }
    }

    if ((usb_rx_pending != 0U) && (usb_rx_length <= GPU_USB_RX_PACKET_BYTES))
    {
      if (GPU_ProcessUsbPacket(usb_rx_packet, usb_rx_length) != HAL_OK)
      {
        if (GPU_ReportError(2U) != HAL_OK)
        {
          Error_Handler();
        }
        Error_Handler();
      }

      usb_rx_pending = 0U;
      usb_rx_needs_arm = 1U;
    }

    if ((usb_rx_needs_arm != 0U) && (usb_arm_rx != NULL))
    {
      if (usb_arm_rx() != 0U)
      {
        if (GPU_ReportError(3U) != HAL_OK)
        {
          Error_Handler();
        }
        Error_Handler();
      }
      usb_rx_needs_arm = 0U;
    }
  }
}

/* USB Middleware Integration Handlers */
void GPU_CDC_BindTransport(uint8_t (*transmit)(uint8_t*, uint16_t), uint8_t (*arm_rx)(void))
{
  usb_transmit = transmit;
  usb_arm_rx = arm_rx;
  usb_tx_complete = 1U;
  usb_rx_needs_arm = 1U;
}

int8_t CDC_Receive_FS(uint8_t *buffer, uint32_t *length)
{
  if ((buffer == NULL) || (length == NULL) || (*length > GPU_USB_RX_PACKET_BYTES) || (usb_rx_pending != 0U))
  {
    usb_rx_fault = 1U;
    if (usb_rx_pending == 0U)
    {
      usb_rx_needs_arm = 1U;
    }
    return -1;
  }

  memcpy(usb_rx_packet, buffer, (size_t)*length);
  usb_rx_length = (uint16_t)*length;
  usb_rx_pending = 1U;
  usb_rx_needs_arm = 0U;
  return 0;
}

int8_t CDC_TransmitCplt_FS(uint8_t *buffer, uint32_t *length, uint8_t endpoint)
{
  (void)buffer;
  (void)length;
  (void)endpoint;
  usb_tx_complete = 1U;
  return 0;
}

/* 74HC138 Decoder Multiplexing */
void Select_M2_Slot(uint8_t slot_index)
{
  uint32_t address;
  if (slot_index >= GPU_SLOT_COUNT)
  {
    M2_DeselectAll();
    Error_Handler();
    return;
  }

  M2_DeselectAll();
  address = (uint32_t)slot_index;
  GPIOC->BSRR = ((GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2) << 16U) |
                (((address & 0x01U) != 0U) ? GPIO_PIN_0 : 0U) |
                (((address & 0x02U) != 0U) ? GPIO_PIN_1 : 0U) |
                (((address & 0x04U) != 0U) ? GPIO_PIN_2 : 0U);
  Delay_us(1U);
}

static void M2_DeselectAll(void)
{
  GPIOC->BSRR = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  Delay_us(1U);
}

/* High-Speed Inlined Bit-Bang SPI Engine */
__attribute__((always_inline)) static inline uint8_t SPI_BitBang_TransferByte_Fast(const Software_SPI_Channel_t *ch, uint8_t tx_data)
{
    uint8_t rx_data = 0;
    GPIO_TypeDef *sck_port = ch->sck_port;
    uint32_t sck_pin = ch->sck_pin;
    GPIO_TypeDef *mosi_port = ch->mosi_port;
    uint32_t mosi_pin = ch->mosi_pin;
    GPIO_TypeDef *miso_port = ch->miso_port;
    uint32_t miso_pin = ch->miso_pin;

    uint32_t mosi_high_bsrr = mosi_pin;
    uint32_t mosi_low_bsrr  = (uint32_t)mosi_pin << 16U;
    uint32_t sck_high_bsrr  = sck_pin;
    uint32_t sck_low_bsrr   = (uint32_t)sck_pin << 16U;

    for (int i = 7; i >= 0; i--) {
        if ((tx_data & (1U << i)) != 0U) {
            mosi_port->BSRR = mosi_high_bsrr;
        } else {
            mosi_port->BSRR = mosi_low_bsrr;
        }

        sck_port->BSRR = sck_high_bsrr;

        if ((miso_port->IDR & miso_pin) != 0U) {
            rx_data |= (1U << i);
        }

        sck_port->BSRR = sck_low_bsrr;
    }

    return rx_data;
}

static HAL_StatusTypeDef SPI_BitBang_Transmit(uint8_t channel_idx, const uint8_t *data, uint16_t length)
{
    if (channel_idx >= 10) return HAL_ERROR;
    const Software_SPI_Channel_t *ch = &spi_channels[channel_idx];
    for (uint16_t i = 0; i < length; i++) {
        (void)SPI_BitBang_TransferByte_Fast(ch, data[i]);
    }
    return HAL_OK;
}

static HAL_StatusTypeDef SPI_BitBang_TransmitReceive(uint8_t channel_idx, const uint8_t *tx_data, uint8_t *rx_data, uint16_t length)
{
    if (channel_idx >= 10) return HAL_ERROR;
    const Software_SPI_Channel_t *ch = &spi_channels[channel_idx];
    for (uint16_t i = 0; i < length; i++) {
        uint8_t out_byte = (tx_data != NULL) ? tx_data[i] : 0xFF;
        uint8_t in_byte = SPI_BitBang_TransferByte_Fast(ch, out_byte);
        if (rx_data != NULL) {
            rx_data[i] = in_byte;
        }
    }
    return HAL_OK;
}

/* System Clock & GPIO Configuration */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef oscillator = {0};
  RCC_ClkInitTypeDef clocks = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  oscillator.HSEState = RCC_HSE_ON;
  oscillator.PLL.PLLState = RCC_PLL_ON;
  oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  oscillator.PLL.PLLM = 25U;
  oscillator.PLL.PLLN = 336U;
  oscillator.PLL.PLLP = RCC_PLLP_DIV4;
  oscillator.PLL.PLLQ = 7U;
  if (HAL_RCC_OscConfig(&oscillator) != HAL_OK)
  {
    Error_Handler();
  }

  clocks.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                     RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clocks.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clocks.APB1CLKDivider = RCC_HCLK_DIV2;
  clocks.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* Initialize 74HC138 Decoder Address Pins (PC0, PC1, PC2) */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2, GPIO_PIN_SET);
  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOC, &gpio);
}

static void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void Delay_us(uint32_t delay_us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t cycles = (SystemCoreClock / 1000000U) * delay_us;

  while ((uint32_t)(DWT->CYCCNT - start) < cycles)
  {
  }
}

/* GPU Pipeline Logic */
static HAL_StatusTypeDef GPU_ProcessUsbPacket(const uint8_t *data, uint16_t length)
{
  for (uint16_t i = 0U; i < length; i++)
  {
    HAL_StatusTypeDef status = GPU_ConsumeUsbByte(data[i]);
    if (status != HAL_OK) return status;
  }
  return HAL_OK;
}

static HAL_StatusTypeDef GPU_ConsumeUsbByte(uint8_t byte)
{
  if (frame_payload_expected != 0U)
  {
    frame_buffer[frame_payload_received] = byte;
    frame_payload_crc = CRC32_Update(frame_payload_crc, byte);
    frame_payload_received++;

    if (frame_payload_received == frame_payload_expected)
    {
      if ((frame_payload_crc ^ 0xFFFFFFFFUL) != frame_expected_crc)
      {
        GPU_ResetFrameParser();
        return GPU_ReportError(4U);
      }
      HAL_StatusTypeDef status = GPU_ProcessFrame();
      GPU_ResetFrameParser();
      return status;
    }
    return HAL_OK;
  }

  frame_header[frame_header_used++] = byte;
  while ((frame_header_used >= 4U) &&
         ((frame_header[0] != (uint8_t)'G') || (frame_header[1] != (uint8_t)'P') ||
          (frame_header[2] != (uint8_t)'U') || (frame_header[3] != (uint8_t)'1')))
  {
    memmove(frame_header, &frame_header[1], (size_t)(frame_header_used - 1U));
    frame_header_used--;
  }

  if (frame_header_used < GPU_USB_HEADER_BYTES) return HAL_OK;

  frame_format = frame_header[5];
  frame_width = ReadU16LE(&frame_header[6]);
  frame_height = ReadU16LE(&frame_header[8]);
  frame_sequence = ReadU16LE(&frame_header[10]);
  frame_payload_expected = ReadU32LE(&frame_header[12]);
  frame_expected_crc = ReadU32LE(&frame_header[16]);

  uint32_t expected_bytes = (uint32_t)frame_width * (uint32_t)frame_height * GPU_PIXEL_BYTES;
  if ((frame_header[4] != GPU_USB_VERSION) || (frame_format != GPU_USB_FORMAT_RGB565LE) ||
      (frame_width == 0U) || (frame_width > GPU_FRAME_WIDTH_MAX) ||
      (frame_height < GPU_SLOT_COUNT) || (frame_height > GPU_FRAME_HEIGHT_MAX) ||
      (frame_payload_expected != expected_bytes) || (frame_payload_expected > GPU_FRAME_BYTES_MAX))
  {
    GPU_ResetFrameParser();
    return GPU_ReportError(5U);
  }

  frame_payload_received = 0U;
  frame_payload_crc = 0xFFFFFFFFUL;
  frame_header_used = 0U;
  return HAL_OK;
}

static HAL_StatusTypeDef GPU_ProcessFrame(void)
{
  uint32_t composite_length = 0U;

  for (uint8_t slot = 0U; slot < GPU_SLOT_COUNT; slot++)
  {
    if (GPU_DispatchSlot(slot, frame_sequence) != HAL_OK) return HAL_ERROR;
  }

  for (uint8_t slot = 0U; slot < GPU_SLOT_COUNT; slot++)
  {
    if (GPU_RenderAndFetch(slot, frame_sequence, &composite_length) != HAL_OK) return HAL_ERROR;
  }

  return GPU_SendComposite(composite_length);
}

static HAL_StatusTypeDef GPU_DispatchSlot(uint8_t slot, uint16_t sequence)
{
  uint8_t begin_payload[13];
  uint8_t chunk_payload[4U + GPU_SPI_DATA_CHUNK_BYTES];
  uint16_t first_row = (uint16_t)(((uint32_t)frame_height * slot) / GPU_SLOT_COUNT);
  uint16_t end_row = (uint16_t)(((uint32_t)frame_height * (slot + 1U)) / GPU_SLOT_COUNT);
  uint32_t region_bytes = (uint32_t)frame_width * (uint32_t)(end_row - first_row) * GPU_PIXEL_BYTES;

  WriteU16LE(&begin_payload[0], frame_width);
  WriteU16LE(&begin_payload[2], frame_height);
  WriteU16LE(&begin_payload[4], first_row);
  WriteU16LE(&begin_payload[6], (uint16_t)(end_row - first_row));
  begin_payload[8] = frame_format;
  WriteU32LE(&begin_payload[9], region_bytes);

  if (M2_Command_With_Retry(slot, sequence, GPU_CMD_BEGIN_REGION, begin_payload, sizeof(begin_payload), 0U) != HAL_OK)
    return HAL_ERROR;

  uint32_t row_offset = (uint32_t)first_row * frame_width * GPU_PIXEL_BYTES;
  uint32_t region_offset = 0U;
  while (region_offset < region_bytes)
  {
    uint16_t chunk_length = (uint16_t)(region_bytes - region_offset);
    if (chunk_length > GPU_SPI_DATA_CHUNK_BYTES) chunk_length = GPU_SPI_DATA_CHUNK_BYTES;

    WriteU32LE(&chunk_payload[0], region_offset);
    memcpy(&chunk_payload[4], &frame_buffer[row_offset + region_offset], chunk_length);
    if (M2_Command_With_Retry(slot, sequence, GPU_CMD_WRITE_PIXELS, chunk_payload, (uint16_t)(chunk_length + 4U), 0U) != HAL_OK)
      return HAL_ERROR;

    region_offset += chunk_length;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef GPU_RenderAndFetch(uint8_t slot, uint16_t sequence, uint32_t *composite_length)
{
  uint8_t status_payload[1];
  uint8_t read_payload[4];
  uint32_t started = HAL_GetTick();

  if (M2_Command_With_Retry(slot, sequence, GPU_CMD_RENDER, NULL, 0U, 0U) != HAL_OK) return HAL_ERROR;

  do {
    if (M2_Command_With_Retry(slot, sequence, GPU_CMD_STATUS, NULL, 0U, 1U) != HAL_OK) return HAL_ERROR;
    status_payload[0] = spi_reply[GPU_SPI_RESPONSE_HEADER];
    if (status_payload[0] == 1U) break;
    if (status_payload[0] != 0U) return HAL_ERROR;
    HAL_Delay(1U);
  } while ((uint32_t)(HAL_GetTick() - started) < GPU_RENDER_TIMEOUT_MS);

  if (status_payload[0] != 1U) return HAL_TIMEOUT;

  if (M2_Command_With_Retry(slot, sequence, GPU_CMD_TEXT_INFO, NULL, 0U, 2U) != HAL_OK) return HAL_ERROR;
  uint16_t text_length = ReadU16LE(&spi_reply[GPU_SPI_RESPONSE_HEADER]);
  if (text_length > GPU_TEXT_BYTES_PER_SLOT) return HAL_ERROR;

  if ((slot != 0U) && (*composite_length + 2U > GPU_COMPOSITE_BYTES)) return HAL_ERROR;
  if (slot != 0U)
  {
    composite_buffer[(*composite_length)++] = (uint8_t)'\r';
    composite_buffer[(*composite_length)++] = (uint8_t)'\n';
  }

  if (*composite_length + text_length > GPU_COMPOSITE_BYTES) return HAL_ERROR;
  if (text_length != 0U)
  {
    WriteU16LE(&read_payload[0], 0U);
    WriteU16LE(&read_payload[2], text_length);
    if (M2_Command_With_Retry(slot, sequence, GPU_CMD_READ_TEXT, read_payload, sizeof(read_payload), text_length) != HAL_OK)
      return HAL_ERROR;

    memcpy(&composite_buffer[*composite_length], &spi_reply[GPU_SPI_RESPONSE_HEADER], text_length);
    *composite_length += text_length;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef GPU_SendComposite(uint32_t length)
{
  static const uint8_t frame_prefix[] = "\r\n";
  if (GPU_WriteUsb(frame_prefix, sizeof(frame_prefix) - 1U) != HAL_OK) return HAL_ERROR;
  return GPU_WriteUsb(composite_buffer, length);
}

static HAL_StatusTypeDef GPU_WriteUsb(const uint8_t *data, uint32_t length)
{
  uint32_t offset = 0U;
  if (usb_transmit == NULL) return HAL_ERROR;

  while (offset < length)
  {
    uint32_t started = HAL_GetTick();
    while (usb_tx_complete == 0U)
    {
      if ((uint32_t)(HAL_GetTick() - started) >= GPU_USB_TX_TIMEOUT_MS) return HAL_TIMEOUT;
      HAL_Delay(1U);
    }

    uint16_t packet_length = (uint16_t)(length - offset);
    if (packet_length > GPU_USB_TX_PACKET_BYTES) packet_length = GPU_USB_TX_PACKET_BYTES;
    memcpy(usb_tx_packet, &data[offset], packet_length);

    started = HAL_GetTick();
    uint8_t result;
    do {
      usb_tx_complete = 0U;
      result = usb_transmit(usb_tx_packet, packet_length);
      if (result == 0U) break;
      usb_tx_complete = 1U;
      if (result != 1U) return HAL_ERROR;
      HAL_Delay(1U);
    } while ((uint32_t)(HAL_GetTick() - started) < GPU_USB_TX_TIMEOUT_MS);

    if (result != 0U) return HAL_TIMEOUT;
    offset += packet_length;
  }
  return HAL_OK;
}

static HAL_StatusTypeDef GPU_ReportError(uint8_t error_code)
{
  uint8_t message[20] = "\r\n[GPU ERROR 00]\r\n";
  message[13] = (uint8_t)('0' + ((error_code / 10U) % 10U));
  message[14] = (uint8_t)('0' + (error_code % 10U));
  return GPU_WriteUsb(message, 18U);
}

static HAL_StatusTypeDef M2_Command_With_Retry(uint8_t slot, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length)
{
    uint8_t retry;
    for (retry = 0U; retry < GPU_SPI_MAX_RETRIES; retry++)
    {
        if (M2_Command(slot, sequence, command, payload, payload_length, expected_reply_length) == HAL_OK)
        {
            return HAL_OK;
        }
        Delay_us(50U);
    }
    return HAL_ERROR;
}

static HAL_StatusTypeDef M2_Command(uint8_t slot, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length)
{
  if ((slot >= GPU_SLOT_COUNT) || (payload_length > (GPU_SPI_REQUEST_MAX - GPU_SPI_REQUEST_HEADER - GPU_SPI_CRC_BYTES)) ||
      (expected_reply_length > GPU_TEXT_BYTES_PER_SLOT))
    return HAL_ERROR;

  spi_request[0] = GPU_SPI_REQUEST_SYNC_0;
  spi_request[1] = GPU_SPI_REQUEST_SYNC_1;
  spi_request[2] = GPU_SPI_VERSION;
  spi_request[3] = command;
  WriteU16LE(&spi_request[4], sequence);
  WriteU16LE(&spi_request[6], payload_length);
  if (payload_length != 0U && payload != NULL)
  {
    memcpy(&spi_request[GPU_SPI_REQUEST_HEADER], payload, payload_length);
  }

  uint16_t request_length = (uint16_t)(GPU_SPI_REQUEST_HEADER + payload_length);
  uint16_t crc = CRC16_CCITT(spi_request, request_length);
  WriteU16LE(&spi_request[request_length], crc);
  request_length += GPU_SPI_CRC_BYTES;

  Select_M2_Slot(slot);
  HAL_StatusTypeDef status = SPI_BitBang_Transmit(slot, spi_request, request_length);
  M2_DeselectAll();
  if (status != HAL_OK) return status;

  uint16_t reply_length = (uint16_t)(GPU_SPI_RESPONSE_HEADER + expected_reply_length + GPU_SPI_CRC_BYTES);
  memset(spi_reply, 0xFF, reply_length);
  Select_M2_Slot(slot);
  status = SPI_BitBang_TransmitReceive(slot, NULL, spi_reply, reply_length);
  M2_DeselectAll();
  if (status != HAL_OK) return status;

  return M2_ValidateReply(command, sequence, expected_reply_length);
}

static HAL_StatusTypeDef M2_ValidateReply(uint8_t command, uint16_t sequence, uint16_t expected_payload_length)
{
  if ((spi_reply[0] != GPU_SPI_RESPONSE_SYNC_0) || (spi_reply[1] != GPU_SPI_RESPONSE_SYNC_1) ||
      (spi_reply[2] != GPU_SPI_VERSION) || (spi_reply[3] != command) ||
      (ReadU16LE(&spi_reply[4]) != sequence) || (spi_reply[6] != 0U))
    return HAL_ERROR;

  uint16_t received_length = ReadU16LE(&spi_reply[7]);
  if (received_length != expected_payload_length) return HAL_ERROR;

  uint16_t response_bytes = (uint16_t)(GPU_SPI_RESPONSE_HEADER + received_length);
  uint16_t received_crc = ReadU16LE(&spi_reply[response_bytes]);
  uint16_t calculated_crc = CRC16_CCITT(spi_reply, response_bytes);
  if (received_crc != calculated_crc) return HAL_ERROR;

  return HAL_OK;
}

static uint16_t CRC16_CCITT(const uint8_t *data, uint32_t length)
{
  uint16_t crc = 0xFFFFU;
  for (uint32_t i = 0U; i < length; i++)
  {
    crc ^= (uint16_t)data[i] << 8U;
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 0x8000U) != 0U) crc = (uint16_t)((crc << 1U) ^ 0x1021U);
      else crc <<= 1U;
    }
  }
  return crc;
}

static uint32_t CRC32_Update(uint32_t crc, uint8_t byte)
{
  crc ^= byte;
  for (uint8_t bit = 0U; bit < 8U; bit++)
  {
    if ((crc & 1U) != 0U) crc = (crc >> 1U) ^ 0xEDB88320UL;
    else crc >>= 1U;
  }
  return crc;
}

static uint16_t ReadU16LE(const uint8_t *data)
{
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static uint32_t ReadU32LE(const uint8_t *data)
{
  return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
         ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
}

static void WriteU16LE(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8U);
}

static void WriteU32LE(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8U);
  data[2] = (uint8_t)(value >> 16U);
  data[3] = (uint8_t)(value >> 24U);
}

static void GPU_ResetFrameParser(void)
{
  frame_header_used = 0U;
  frame_payload_expected = 0U;
  frame_payload_received = 0U;
  frame_payload_crc = 0U;
  frame_expected_crc = 0U;
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif