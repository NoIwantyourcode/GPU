/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Five-slot GPU carrier-board master application (Optimized & CCMRAM).
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  GPIO_TypeDef *sck_port;
  uint16_t      sck_pin;
  GPIO_TypeDef *mosi_port;
  uint16_t      mosi_pin;
  GPIO_TypeDef *miso_port;
  uint16_t      miso_pin;
} Software_SPI_Channel_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define GPU_SLOT_COUNT             5U
#define GPU_CORES_PER_SLOT         16U
#define GPU_TOTAL_CORES            (GPU_SLOT_COUNT * GPU_CORES_PER_SLOT)
#define GPU_SPI_CHANNEL_COUNT      10U
#define GPU_FRAME_WIDTH_MAX        160U
#define GPU_FRAME_HEIGHT_MAX       120U
#define GPU_PIXEL_BYTES            2U
#define GPU_FRAME_BYTES_MAX        (GPU_FRAME_WIDTH_MAX * GPU_FRAME_HEIGHT_MAX * GPU_PIXEL_BYTES)
#define GPU_USB_HEADER_BYTES       20U
#define GPU_USB_RX_PACKET_BYTES    64U
#define GPU_USB_TX_PACKET_BYTES    64U
#define GPU_USB_RX_RING_SIZE       2048U
#define GPU_USB_RX_RING_MASK       (GPU_USB_RX_RING_SIZE - 1U)
#define GPU_TEXT_BYTES_PER_SLOT    4096U
#define GPU_COMPOSITE_BYTES        ((GPU_SLOT_COUNT * GPU_TEXT_BYTES_PER_SLOT) + ((GPU_SLOT_COUNT - 1U) * 2U))
#define GPU_SPI_DATA_CHUNK_BYTES   128U
#define GPU_SPI_READ_CHUNK_BYTES   512U
#define GPU_SPI_REQUEST_HEADER     8U
#define GPU_SPI_RESPONSE_HEADER    9U
#define GPU_SPI_CRC_BYTES          2U
#define GPU_SPI_REQUEST_MAX        (GPU_SPI_REQUEST_HEADER + 4U + GPU_SPI_DATA_CHUNK_BYTES + GPU_SPI_CRC_BYTES)
#define GPU_SPI_RESPONSE_MAX       (GPU_SPI_RESPONSE_HEADER + GPU_TEXT_BYTES_PER_SLOT + GPU_SPI_CRC_BYTES)
#define GPU_SPI_BANK_RX_MAX        (GPU_SPI_RESPONSE_HEADER + GPU_SPI_READ_CHUNK_BYTES + GPU_SPI_CRC_BYTES)
#define GPU_USB_TX_CHUNK_BYTES     4096U
#define GPU_RENDER_TIMEOUT_MS      5000U
#define GPU_USB_TX_TIMEOUT_MS      2000U
#define GPU_SPI_MAX_RETRIES        4U

#define GPU_USB_VERSION            1U
#define GPU_USB_FORMAT_RGB565LE    1U
#define GPU_SPI_VERSION            1U
#define GPU_SPI_REQUEST_SYNC_0     0xC3U
#define GPU_SPI_REQUEST_SYNC_1     0x3CU
#define GPU_SPI_RESPONSE_SYNC_0    0xACU
#define GPU_SPI_RESPONSE_SYNC_1    0x5AU

enum {
  GPU_CMD_BEGIN_REGION = 0x10,
  GPU_CMD_WRITE_PIXELS = 0x11,
  GPU_CMD_RENDER       = 0x12,
  GPU_CMD_STATUS       = 0x13,
  GPU_CMD_TEXT_INFO    = 0x14,
  GPU_CMD_READ_TEXT    = 0x15
};

enum {
  GPU_ERR_USB_CRC      = 1U,
  GPU_ERR_USB_HEADER   = 2U,
  GPU_ERR_NO_CORES     = 3U,
  GPU_ERR_SPI_ARQ      = 4U,
  GPU_ERR_USB_TX       = 5U
};
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static const Software_SPI_Channel_t spi_channels[GPU_SPI_CHANNEL_COUNT] = {
  { GPIOB, GPIO_PIN_0,  GPIOB, GPIO_PIN_10, GPIOA, GPIO_PIN_4  }, /* Channel 0 (_1) */
  { GPIOB, GPIO_PIN_1,  GPIOB, GPIO_PIN_11, GPIOA, GPIO_PIN_5  }, /* Channel 1 (_2) */
  { GPIOB, GPIO_PIN_2,  GPIOB, GPIO_PIN_12, GPIOA, GPIO_PIN_6  }, /* Channel 2 (_3) */
  { GPIOB, GPIO_PIN_3,  GPIOB, GPIO_PIN_13, GPIOA, GPIO_PIN_7  }, /* Channel 3 (_4) */
  { GPIOB, GPIO_PIN_4,  GPIOB, GPIO_PIN_14, GPIOA, GPIO_PIN_8  }, /* Channel 4 (_5) */
  { GPIOB, GPIO_PIN_5,  GPIOB, GPIO_PIN_15, GPIOA, GPIO_PIN_9  }, /* Channel 5 (_6) */
  { GPIOB, GPIO_PIN_6,  GPIOA, GPIO_PIN_0,  GPIOA, GPIO_PIN_10 }, /* Channel 6 (_7) */
  { GPIOB, GPIO_PIN_7,  GPIOA, GPIO_PIN_1,  GPIOC, GPIO_PIN_14 }, /* Channel 7 (_8) */
  { GPIOB, GPIO_PIN_8,  GPIOA, GPIO_PIN_2,  GPIOC, GPIO_PIN_13 }, /* Channel 8 (_9) */
  { GPIOB, GPIO_PIN_9,  GPIOA, GPIO_PIN_3,  GPIOA, GPIO_PIN_15 }  /* Channel 9 (_10) */
};

/* Zero-wait-state 64KB CCMRAM buffers (~61.7 KB total) */
static uint8_t frame_buffer[GPU_FRAME_BYTES_MAX] __attribute__((section(".ccmram")));
static uint8_t composite_buffer[GPU_COMPOSITE_BYTES] __attribute__((section(".ccmram")));
static uint8_t spi_request[GPU_SPI_REQUEST_MAX] __attribute__((section(".ccmram")));
static uint8_t spi_reply[GPU_SPI_RESPONSE_MAX] __attribute__((section(".ccmram")));

static volatile uint16_t usb_rx_head = 0U;
static volatile uint16_t usb_rx_tail = 0U;
static volatile uint8_t  usb_rx_backpressure = 0U;
static volatile uint8_t  usb_tx_complete = 1U;
static uint8_t usb_rx_ring[GPU_USB_RX_RING_SIZE];

static GPU_UsbTransmitFn usb_transmit = NULL;
static GPU_UsbArmRxFn    usb_arm_rx = NULL;

static uint8_t  frame_header[GPU_USB_HEADER_BYTES];
static uint8_t  frame_header_used = 0U;
static uint32_t frame_payload_expected = 0U;
static uint32_t frame_payload_received = 0U;
static uint32_t frame_payload_crc = 0U;
static uint32_t frame_expected_crc = 0U;
static uint16_t frame_width = 0U;
static uint16_t frame_height = 0U;
static uint16_t frame_sequence = 0U;
static uint8_t  frame_format = 0U;

static uint8_t  active_slot[GPU_TOTAL_CORES];
static uint8_t  active_chip[GPU_TOTAL_CORES];
static uint8_t  core_topology_valid = 0U;
static uint8_t  cached_core_count = 0U;
static uint16_t bank_active_mask[8];
static uint8_t  bank_tx_buf[GPU_SPI_CHANNEL_COUNT][GPU_SPI_REQUEST_MAX];
static uint8_t  bank_rx_buf[GPU_SPI_CHANNEL_COUNT][GPU_SPI_BANK_RX_MAX];

/* 256-entry CRC16-CCITT (0x1021) lookup table */
static const uint16_t crc16_table[256] = {
  0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
  0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU,
  0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
  0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU,
  0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64E6U, 0x74C7U, 0x44A4U, 0x5485U,
  0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
  0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U,
  0xB75BU, 0xA77AU, 0x9719U, 0x8738U, 0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU,
  0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
  0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU,
  0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U, 0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U,
  0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
  0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U,
  0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU, 0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U,
  0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
  0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U,
  0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU, 0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU,
  0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
  0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU,
  0x02B1U, 0x1290U, 0x22F3U, 0x32D2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
  0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
  0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
  0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U, 0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU,
  0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
  0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU,
  0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18C0U, 0x08E1U, 0x3882U, 0x28A3U,
  0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
  0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U,
  0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU, 0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U,
  0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
  0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U,
  0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U, 0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U
};

/* 256-entry IEEE 802.3 CRC32 (0xEDB88320) lookup table */
static const uint32_t crc32_table[256] = {
  0x00000000UL, 0x77073096UL, 0xEE0E612CUL, 0x990951BAUL, 0x076DC419UL, 0x706AF48FUL, 0xE963A535UL, 0x9E6495A3UL,
  0x0EDB8832UL, 0x79DCB8A4UL, 0xE0D5E91EUL, 0x97D2D988UL, 0x09B64C2BUL, 0x7EB17CBDUL, 0xE7B82D07UL, 0x90BF1D91UL,
  0x1DB71064UL, 0x6AB020F2UL, 0xF3B97148UL, 0x84BE41DEUL, 0x1ADAD47DUL, 0x6DDDE4EBUL, 0xF4D4B551UL, 0x83D385C7UL,
  0x136C9856UL, 0x646BA8C0UL, 0xFD62F97AUL, 0x8A65C9ECUL, 0x14015C4FUL, 0x63066CD9UL, 0xFA0F3D63UL, 0x8D080DF5UL,
  0x3B6E20C8UL, 0x4C69105EUL, 0xD56041E4UL, 0xA2677172UL, 0x3C03E4D1UL, 0x4B04D447UL, 0xD20D85FDUL, 0xA50AB56BUL,
  0x35B5A8FAUL, 0x42B2986CUL, 0xDBBBC9D6UL, 0xACBCF940UL, 0x32D86CE3UL, 0x45DF5C75UL, 0xDCD60DCFUL, 0xABD13D59UL,
  0x26D930ACUL, 0x51DE003AUL, 0xC8D75180UL, 0xBFD06116UL, 0x21B4F4B5UL, 0x56B3C423UL, 0xCFBA9599UL, 0xB8BDA50FUL,
  0x2802B89EUL, 0x5F058808UL, 0xC60CD9B2UL, 0xB10BE924UL, 0x2F6F7C87UL, 0x58684C11UL, 0xC1611DABUL, 0xB6662D3DUL,
  0x76DC4190UL, 0x01DB7106UL, 0x98D220BCUL, 0xEFD5102AUL, 0x71B18589UL, 0x06B6B51FUL, 0x9FBFE4A5UL, 0xE8B8D433UL,
  0x7807C9A2UL, 0x0F00F934UL, 0x9609A88EUL, 0xE10E9818UL, 0x7F6A0DBBUL, 0x086D3D2DUL, 0x91646C97UL, 0xE6635C01UL,
  0x6B6B51F4UL, 0x1C6C6162UL, 0x856530D8UL, 0xF262004EUL, 0x6C0695EDUL, 0x1B01A57BUL, 0x8208F4C1UL, 0xF50FC457UL,
  0x65B0D9C6UL, 0x12B7E950UL, 0x8BBEB8EAUL, 0xFCB9887CUL, 0x62DD1DDFUL, 0x15DA2D49UL, 0x8CD37CF3UL, 0xFBD44C65UL,
  0x4DB26158UL, 0x3AB551CEUL, 0xA3BC0074UL, 0xD4BB30E2UL, 0x4ADFA541UL, 0x3DD895D7UL, 0xA4D1C46DUL, 0xD3D6F4FBUL,
  0x4369E96AUL, 0x346ED9FCUL, 0xAD678846UL, 0xDA60B8D0UL, 0x44042D73UL, 0x33031DE5UL, 0xAA0A4C5FUL, 0xDD0D7CC9UL,
  0x5005713CUL, 0x270241AAUL, 0xBE0B1010UL, 0xC90C2086UL, 0x5768B525UL, 0x206F85B3UL, 0xB966D409UL, 0xCE61E49FUL,
  0x5EDEF90EUL, 0x29D9C998UL, 0xB0D09822UL, 0xC7D7A8B4UL, 0x59B33D17UL, 0x2EB40D81UL, 0xB7BD5C3BUL, 0xC0BA6CADUL,
  0xEDB88320UL, 0x9ABFB3B6UL, 0x03B6E20CUL, 0x74B1D29AUL, 0xEAD54739UL, 0x9DD277AFUL, 0x04DB2615UL, 0x73DC1683UL,
  0xE3630B12UL, 0x94643B84UL, 0x0D6D6A3EUL, 0x7A6A5AA8UL, 0xE40ECF0BUL, 0x9309FF9DUL, 0x0A00AE27UL, 0x7D079EB1UL,
  0xF00F9344UL, 0x8708A3D2UL, 0x1E01F268UL, 0x6906C2FEUL, 0xF762575DUL, 0x806567CBUL, 0x196C3671UL, 0x6E6B06E7UL,
  0xFED41B76UL, 0x89D32BE0UL, 0x10DA7A5AUL, 0x67DD4ACCUL, 0xF9B9DF6FUL, 0x8EBEEFF9UL, 0x17B7BE43UL, 0x60B08ED5UL,
  0xD6D6A3E8UL, 0xA1D1937EUL, 0x38D8C2C4UL, 0x4FDFF252UL, 0xD1BB67F1UL, 0xA6BC5767UL, 0x3FB506DDUL, 0x48B2364BUL,
  0xD80D2BDAUL, 0xAF0A1B4CUL, 0x36034AF6UL, 0x41047A60UL, 0xDF60EFC3UL, 0xA867DF55UL, 0x316E8EEFUL, 0x4669BE79UL,
  0xCB61B38CUL, 0xBC66831AUL, 0x256FD2A0UL, 0x5268E236UL, 0xCC0C7795UL, 0xBB0B4703UL, 0x220216B9UL, 0x5505262FUL,
  0xC5BA3BBEUL, 0xB2BD0B28UL, 0x2BB45A92UL, 0x5CB36A04UL, 0xC2D7FFA7UL, 0xB5D0CF31UL, 0x2CD99E8BUL, 0x5BDEAE1DUL,
  0x9B64C2B0UL, 0xEC63F226UL, 0x756AA39CUL, 0x026D930AUL, 0x9C0906A9UL, 0xEB0E363FUL, 0x72076785UL, 0x05005713UL,
  0x95BF4A82UL, 0xE2B87A14UL, 0x7BB12BAEUL, 0x0CB61B38UL, 0x92D28E9BUL, 0xE5D5BE0DUL, 0x7CDCEFB7UL, 0x0BDBDF21UL,
  0x86D3D2D4UL, 0xF1D4E242UL, 0x68DDB3F8UL, 0x1FDA836EUL, 0x81BE16CDUL, 0xF6B9265BUL, 0x6FB077E1UL, 0x18B74777UL,
  0x88085AE6UL, 0xFF0F6A70UL, 0x66063BCAUL, 0x11010B5CUL, 0x8F659EFFUL, 0xF862AE69UL, 0x616BFFD3UL, 0x166CCF45UL,
  0xA00AE278UL, 0xD70DD2EEUL, 0x4E048354UL, 0x3903B3C2UL, 0xA7672661UL, 0xD06016F7UL, 0x4969474DUL, 0x3E6E77DBUL,
  0xAED16A4AUL, 0xD9D65ADCUL, 0x40DF0B66UL, 0x37D83BF0UL, 0xA9BCAE53UL, 0xDEBB9EC5UL, 0x47B2CF7FUL, 0x30B5FFE9UL,
  0xBDBDF21CUL, 0xCABAC28AUL, 0x53B39330UL, 0x24B4A3A6UL, 0xBAD03605UL, 0xCDD70693UL, 0x54DE5729UL, 0x23D967BFUL,
  0xB3667A2EUL, 0xC4614AB8UL, 0x5D681B02UL, 0x2A6F2B94UL, 0xB40BBE37UL, 0xC30C8EA1UL, 0x5A05DF1BUL, 0x2D02EF8DUL
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */
static void DWT_Init(void);
static void Delay_us(uint32_t delay_us);
static void Delay_Cycles(uint32_t cycles);
static void M2_DeselectAll(void);
static void M2_FlushChannel(uint8_t channel_idx);

__attribute__((always_inline)) static inline uint8_t SPI_BitBang_TransferByte_Fast(const Software_SPI_Channel_t *ch, uint8_t tx_data);
static HAL_StatusTypeDef SPI_BitBang_Transmit(uint8_t channel_idx, const uint8_t *data, uint16_t length);
static HAL_StatusTypeDef SPI_BitBang_TransmitReceive(uint8_t channel_idx, const uint8_t *tx_data, uint8_t *rx_data, uint16_t length);

static void Select_M2_Bank(uint8_t chip_in_bank, uint16_t channel_mask);
static void SPI_BitBang_Parallel_Transfer(uint16_t channel_mask, uint16_t length, uint8_t is_tx_phase);
static HAL_StatusTypeDef M2_Bank_Command(uint8_t chip_in_bank, uint16_t channel_mask, uint16_t sequence, uint8_t command, uint16_t payload_length, uint16_t expected_reply_length, uint16_t *ok_mask);
static uint32_t CRC32_UpdateBlock(uint32_t crc, const uint8_t *data, uint32_t length);
static void GPU_ConsumeUsbRing(void);
static uint8_t GPU_ProbeActiveCores(uint16_t sequence);
static HAL_StatusTypeDef GPU_ProcessFrame(void);
static HAL_StatusTypeDef GPU_DispatchCore(uint8_t slot, uint8_t chip, uint16_t first_row, uint16_t row_count, uint16_t sequence);
static HAL_StatusTypeDef GPU_RenderAndFetchCore(uint8_t slot, uint8_t chip, uint16_t sequence, uint32_t *composite_length, uint8_t *first_output);
static HAL_StatusTypeDef GPU_SendComposite(uint32_t length);
static HAL_StatusTypeDef GPU_WriteUsb(const uint8_t *data, uint32_t length);
static HAL_StatusTypeDef GPU_ReportNack(uint16_t sequence, uint8_t error_code);
static HAL_StatusTypeDef M2_Command(uint8_t slot, uint8_t chip, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length);
static HAL_StatusTypeDef M2_Command_With_Retry(uint8_t slot, uint8_t chip, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length);
static HAL_StatusTypeDef M2_ValidateReply(uint8_t command, uint16_t sequence, uint16_t expected_payload_length);
static uint16_t CRC16_CCITT(const uint8_t *data, uint32_t length);
static uint16_t ReadU16LE(const uint8_t *data);
static uint32_t ReadU32LE(const uint8_t *data);
static void WriteU16LE(uint8_t *data, uint16_t value);
static void WriteU32LE(uint8_t *data, uint32_t value);
static void GPU_ResetFrameParser(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  DWT_Init();
  M2_DeselectAll();
  GPU_CDC_BindTransport(CDC_Transmit_FS, GPU_CDC_ArmRx_FS);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    GPU_ConsumeUsbRing();

    if ((usb_rx_backpressure != 0U) && (usb_arm_rx != NULL))
    {
      uint16_t used = (uint16_t)((usb_rx_head - usb_rx_tail) & GPU_USB_RX_RING_MASK);
      if ((GPU_USB_RX_RING_SIZE - 1U - used) >= GPU_USB_RX_PACKET_BYTES)
      {
        usb_rx_backpressure = 0U;
        (void)usb_arm_rx();
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks (168 MHz SYSCLK, 42 MHz APB1, 84 MHz APB2)
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7
                          |GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5
                          |GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC14 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 PC2 PC3
                           PC4 PC5 PC6 PC7
                           PC8 PC9 PC10 PC11
                           PC12 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7
                          |GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 PA2 PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 PA6 PA7
                           PA8 PA9 PA10 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7
                          |GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 PB10
                           PB11 PB12 PB13 PB14
                           PB15 PB3 PB4 PB5
                           PB6 PB7 PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5
                          |GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PD2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Ensure all 10 74HC138 decoders (/Dec1..10 = PC3..PC12) start HIGH (deselected) */
  HAL_GPIO_WritePin(GPU_DEC_GPIO_Port, GPU_DEC_ALL_Pins, GPIO_PIN_SET);

  /* Re-configure SPI outputs for VERY_HIGH speed and MISO inputs with PULLUP */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 |
                        GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                        GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 |
                        GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 |
                        GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPU_ADDR0_Pin | GPU_ADDR1_Pin | GPU_ADDR2_Pin | GPU_DEC_ALL_Pins;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_13 | GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void GPU_CDC_BindTransport(GPU_UsbTransmitFn transmit, GPU_UsbArmRxFn arm_rx)
{
  usb_transmit = transmit;
  usb_arm_rx = arm_rx;
  usb_tx_complete = 1U;
  usb_rx_head = 0U;
  usb_rx_tail = 0U;
  usb_rx_backpressure = 0U;
}

int8_t GPU_USB_OnRx(const uint8_t *buffer, uint32_t length)
{
  if ((buffer == NULL) || (length > GPU_USB_RX_PACKET_BYTES))
  {
    return -1;
  }

  uint16_t head = usb_rx_head;
  uint16_t tail = usb_rx_tail;
  uint16_t used = (uint16_t)((head - tail) & GPU_USB_RX_RING_MASK);
  uint16_t free_space = (uint16_t)(GPU_USB_RX_RING_SIZE - 1U - used);

  if (length > free_space)
  {
    usb_rx_backpressure = 1U;
    return -1;
  }

  for (uint32_t i = 0U; i < length; i++)
  {
    usb_rx_ring[head] = buffer[i];
    head = (uint16_t)((head + 1U) & GPU_USB_RX_RING_MASK);
  }
  usb_rx_head = head;
  return 0;
}

void GPU_USB_OnTxComplete(void)
{
  usb_tx_complete = 1U;
}

/* 74HC138 Decoder Multiplexing (PC0..PC2 = ADDR_0..2, PC3..PC12 = /Dec1../Dec10) */
void Select_M2_Chip(uint8_t slot_index, uint8_t chip_index)
{
  if ((slot_index >= GPU_SLOT_COUNT) || (chip_index >= GPU_CORES_PER_SLOT))
  {
    M2_DeselectAll();
    return;
  }

  uint8_t decoder_idx = (uint8_t)((slot_index * 2U) + (chip_index >> 3U));
  uint32_t address = (uint32_t)(chip_index & 0x07U);
  uint16_t dec_pin = (uint16_t)(GPIO_PIN_3 << decoder_idx);

  M2_DeselectAll();
  GPIOC->BSRR = ((GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2) << 16U) |
                (((address & 0x01U) != 0U) ? GPIO_PIN_0 : 0U) |
                (((address & 0x02U) != 0U) ? GPIO_PIN_1 : 0U) |
                (((address & 0x04U) != 0U) ? GPIO_PIN_2 : 0U);
  GPIOC->BSRR = ((uint32_t)dec_pin << 16U);
  Delay_us(1U);
}

static void M2_DeselectAll(void)
{
  GPIOC->BSRR = GPU_DEC_ALL_Pins;
  Delay_us(1U);
}

static void Select_M2_Bank(uint8_t chip_in_bank, uint16_t channel_mask)
{
  if ((chip_in_bank >= 8U) || (channel_mask == 0U))
  {
    M2_DeselectAll();
    return;
  }

  uint32_t dec_low = ((uint32_t)(channel_mask & 0x03FFU)) << 3U;
  uint32_t dec_high = GPU_DEC_ALL_Pins & ~dec_low;

  GPIOC->BSRR = GPU_DEC_ALL_Pins;
  GPIOC->BSRR = ((GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2) << 16U) | (uint32_t)chip_in_bank;
  GPIOC->BSRR = dec_high | (dec_low << 16U);
  Delay_Cycles(40U);
}

/* 10-channel parallel bit-bang SPI transfer (~5-8 MHz per channel = ~50-80 Mbps aggregate) */
static void SPI_BitBang_Parallel_Transfer(uint16_t channel_mask, uint16_t length, uint8_t is_tx_phase)
{
  const uint32_t sck_mask = (uint32_t)(channel_mask & 0x03FFU);
  const uint32_t sck_clr  = sck_mask << 16U;

  for (uint16_t idx = 0U; idx < length; idx++)
  {
    uint8_t tx[GPU_SPI_CHANNEL_COUNT];
    uint8_t rx[GPU_SPI_CHANNEL_COUNT] = {0};

    if (is_tx_phase != 0U)
    {
      for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
      {
        tx[c] = ((channel_mask & (1U << c)) != 0U) ? bank_tx_buf[c][idx] : 0xFFU;
      }
    }
    else
    {
      for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
      {
        tx[c] = 0xFFU;
      }
    }

    for (int bit = 7; bit >= 0; bit--)
    {
      uint32_t pb_mosi = ((uint32_t)0xFC00U << 16U);
      uint32_t pa_mosi = ((uint32_t)0x000FU << 16U);

      if (is_tx_phase != 0U)
      {
        uint32_t b_set = 0U;
        uint32_t a_set = 0U;
        for (uint8_t c = 0U; c < 6U; c++)
        {
          b_set |= (uint32_t)((tx[c] >> bit) & 1U) << (10U + c);
        }
        for (uint8_t c = 6U; c < 10U; c++)
        {
          a_set |= (uint32_t)((tx[c] >> bit) & 1U) << (c - 6U);
        }
        pb_mosi = (0xFC000000U & ~(b_set << 16U)) | b_set;
        pa_mosi = (0x000F0000U & ~(a_set << 16U)) | a_set;
      }

      GPIOB->BSRR = pb_mosi;
      GPIOA->BSRR = pa_mosi;
      Delay_Cycles(10U);

      GPIOB->BSRR = sck_mask;
      Delay_Cycles(12U);

      if (is_tx_phase == 0U)
      {
        uint32_t idr_a = GPIOA->IDR;
        uint32_t idr_c = GPIOC->IDR;
        uint8_t b = (uint8_t)bit;
        if ((idr_a & GPIO_PIN_4)  != 0U) rx[0] |= (uint8_t)(1U << b);
        if ((idr_a & GPIO_PIN_5)  != 0U) rx[1] |= (uint8_t)(1U << b);
        if ((idr_a & GPIO_PIN_6)  != 0U) rx[2] |= (uint8_t)(1U << b);
        if ((idr_a & GPIO_PIN_7)  != 0U) rx[3] |= (uint8_t)(1U << b);
        if ((idr_a & GPIO_PIN_8)  != 0U) rx[4] |= (uint8_t)(1U << b);
        if ((idr_a & GPIO_PIN_9)  != 0U) rx[5] |= (uint8_t)(1U << b);
        if ((idr_a & GPIO_PIN_10) != 0U) rx[6] |= (uint8_t)(1U << b);
        if ((idr_c & GPIO_PIN_14) != 0U) rx[7] |= (uint8_t)(1U << b);
        if ((idr_c & GPIO_PIN_13) != 0U) rx[8] |= (uint8_t)(1U << b);
        if ((idr_a & GPIO_PIN_15) != 0U) rx[9] |= (uint8_t)(1U << b);
      }

      GPIOB->BSRR = sck_clr;
    }

    if (is_tx_phase == 0U)
    {
      for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
      {
        if ((channel_mask & (1U << c)) != 0U)
        {
          bank_rx_buf[c][idx] = rx[c];
        }
      }
    }
  }
}

static HAL_StatusTypeDef M2_Bank_Command(uint8_t chip_in_bank, uint16_t channel_mask, uint16_t sequence, uint8_t command, uint16_t payload_length, uint16_t expected_reply_length, uint16_t *ok_mask)
{
  if ((chip_in_bank >= 8U) || (channel_mask == 0U) ||
      (payload_length > (GPU_SPI_REQUEST_MAX - GPU_SPI_REQUEST_HEADER - GPU_SPI_CRC_BYTES)) ||
      (expected_reply_length > GPU_SPI_READ_CHUNK_BYTES))
  {
    return HAL_ERROR;
  }

  uint16_t request_length = (uint16_t)(GPU_SPI_REQUEST_HEADER + payload_length);
  for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
  {
    if ((channel_mask & (1U << c)) == 0U) continue;
    bank_tx_buf[c][0] = GPU_SPI_REQUEST_SYNC_0;
    bank_tx_buf[c][1] = GPU_SPI_REQUEST_SYNC_1;
    bank_tx_buf[c][2] = GPU_SPI_VERSION;
    bank_tx_buf[c][3] = command;
    WriteU16LE(&bank_tx_buf[c][4], sequence);
    WriteU16LE(&bank_tx_buf[c][6], payload_length);
    uint16_t crc = CRC16_CCITT(bank_tx_buf[c], request_length);
    WriteU16LE(&bank_tx_buf[c][request_length], crc);
  }
  request_length += GPU_SPI_CRC_BYTES;

  Select_M2_Bank(chip_in_bank, channel_mask);
  SPI_BitBang_Parallel_Transfer(channel_mask, request_length, 1U);
  M2_DeselectAll();

  uint16_t reply_length = (uint16_t)(GPU_SPI_RESPONSE_HEADER + expected_reply_length + GPU_SPI_CRC_BYTES);
  Select_M2_Bank(chip_in_bank, channel_mask);
  SPI_BitBang_Parallel_Transfer(channel_mask, reply_length, 0U);
  M2_DeselectAll();

  uint16_t passed = 0U;
  for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
  {
    if ((channel_mask & (1U << c)) == 0U) continue;
    const uint8_t *r = bank_rx_buf[c];
    if ((r[0] != GPU_SPI_RESPONSE_SYNC_0) || (r[1] != GPU_SPI_RESPONSE_SYNC_1) ||
        (r[2] != GPU_SPI_VERSION) || (r[3] != command) ||
        (ReadU16LE(&r[4]) != sequence) || (r[6] != 0U))
      continue;

    uint16_t rec_len = ReadU16LE(&r[7]);
    if (rec_len != expected_reply_length) continue;

    uint16_t resp_bytes = (uint16_t)(GPU_SPI_RESPONSE_HEADER + rec_len);
    if (ReadU16LE(&r[resp_bytes]) != CRC16_CCITT(r, resp_bytes)) continue;

    passed |= (uint16_t)(1U << c);
  }

  if (ok_mask != NULL) *ok_mask = passed;
  return (passed == channel_mask) ? HAL_OK : HAL_ERROR;
}

static void M2_FlushChannel(uint8_t channel_idx)
{
  if (channel_idx >= GPU_SPI_CHANNEL_COUNT) return;
  const Software_SPI_Channel_t *ch = &spi_channels[channel_idx];
  for (uint8_t i = 0U; i < 8U; i++)
  {
    (void)SPI_BitBang_TransferByte_Fast(ch, 0xFFU);
  }
}

/* High-Speed Inlined Bit-Bang SPI Engine (~2 MHz at 84 MHz SYSCLK) */
__attribute__((always_inline)) static inline uint8_t SPI_BitBang_TransferByte_Fast(const Software_SPI_Channel_t *ch, uint8_t tx_data)
{
  uint8_t rx_data = 0U;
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

  for (int i = 7; i >= 0; i--)
  {
    if ((tx_data & (1U << i)) != 0U)
    {
      mosi_port->BSRR = mosi_high_bsrr;
    }
    else
    {
      mosi_port->BSRR = mosi_low_bsrr;
    }

    Delay_Cycles(20U);
    sck_port->BSRR = sck_high_bsrr;
    Delay_Cycles(20U);

    if ((miso_port->IDR & miso_pin) != 0U)
    {
      rx_data |= (uint8_t)(1U << i);
    }

    sck_port->BSRR = sck_low_bsrr;
  }

  return rx_data;
}

static HAL_StatusTypeDef SPI_BitBang_Transmit(uint8_t channel_idx, const uint8_t *data, uint16_t length)
{
  if (channel_idx >= GPU_SPI_CHANNEL_COUNT) return HAL_ERROR;
  const Software_SPI_Channel_t *ch = &spi_channels[channel_idx];
  for (uint16_t i = 0U; i < length; i++)
  {
    (void)SPI_BitBang_TransferByte_Fast(ch, data[i]);
  }
  return HAL_OK;
}

static HAL_StatusTypeDef SPI_BitBang_TransmitReceive(uint8_t channel_idx, const uint8_t *tx_data, uint8_t *rx_data, uint16_t length)
{
  if (channel_idx >= GPU_SPI_CHANNEL_COUNT) return HAL_ERROR;
  const Software_SPI_Channel_t *ch = &spi_channels[channel_idx];
  for (uint16_t i = 0U; i < length; i++)
  {
    uint8_t out_byte = (tx_data != NULL) ? tx_data[i] : 0xFFU;
    uint8_t in_byte = SPI_BitBang_TransferByte_Fast(ch, out_byte);
    if (rx_data != NULL)
    {
      rx_data[i] = in_byte;
    }
  }
  return HAL_OK;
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

static void Delay_Cycles(uint32_t cycles)
{
  uint32_t start = DWT->CYCCNT;

  while ((uint32_t)(DWT->CYCCNT - start) < cycles)
  {
  }
}

static void GPU_ConsumeUsbRing(void)
{
  while (usb_rx_tail != usb_rx_head)
  {
    if (frame_payload_expected != 0U)
    {
      uint16_t head = usb_rx_head;
      uint16_t tail = usb_rx_tail;
      uint16_t avail = (head >= tail) ? (uint16_t)(head - tail) : (uint16_t)(GPU_USB_RX_RING_SIZE - tail);
      uint32_t rem = frame_payload_expected - frame_payload_received;
      uint32_t chunk = (avail < rem) ? avail : rem;

      memcpy(&frame_buffer[frame_payload_received], &usb_rx_ring[tail], chunk);
      frame_payload_crc = CRC32_UpdateBlock(frame_payload_crc, &usb_rx_ring[tail], chunk);
      frame_payload_received += chunk;
      usb_rx_tail = (uint16_t)((tail + chunk) & GPU_USB_RX_RING_MASK);

      if (frame_payload_received == frame_payload_expected)
      {
        if ((frame_payload_crc ^ 0xFFFFFFFFUL) != frame_expected_crc)
        {
          uint16_t seq = frame_sequence;
          GPU_ResetFrameParser();
          (void)GPU_ReportNack(seq, GPU_ERR_USB_CRC);
        }
        else
        {
          HAL_StatusTypeDef status = GPU_ProcessFrame();
          GPU_ResetFrameParser();
          (void)status;
        }
      }
      continue;
    }

    uint8_t byte = usb_rx_ring[usb_rx_tail];
    usb_rx_tail = (uint16_t)((usb_rx_tail + 1U) & GPU_USB_RX_RING_MASK);

    frame_header[frame_header_used++] = byte;
    while ((frame_header_used >= 4U) &&
           ((frame_header[0] != (uint8_t)'G') || (frame_header[1] != (uint8_t)'P') ||
            (frame_header[2] != (uint8_t)'U') || (frame_header[3] != (uint8_t)'1')))
    {
      memmove(frame_header, &frame_header[1], (size_t)(frame_header_used - 1U));
      frame_header_used--;
    }

    if (frame_header_used < GPU_USB_HEADER_BYTES) continue;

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
      uint16_t seq = frame_sequence;
      GPU_ResetFrameParser();
      (void)GPU_ReportNack(seq, GPU_ERR_USB_HEADER);
      continue;
    }

    frame_payload_received = 0U;
    frame_payload_crc = 0xFFFFFFFFUL;
    frame_header_used = 0U;
  }
}

static uint8_t GPU_ProbeActiveCores(uint16_t sequence)
{
  uint8_t count = 0U;
  uint16_t ch_ok[8] = {0};

  for (uint8_t b = 0U; b < 8U; b++)
  {
    (void)M2_Bank_Command(b, 0x03FFU, sequence, GPU_CMD_STATUS, 0U, 1U, &ch_ok[b]);
    bank_active_mask[b] = ch_ok[b];
  }

  for (uint8_t slot = 0U; slot < GPU_SLOT_COUNT; slot++)
  {
    for (uint8_t chip = 0U; chip < GPU_CORES_PER_SLOT; chip++)
    {
      uint8_t c = (uint8_t)((slot * 2U) + (chip >> 3U));
      uint8_t b = (uint8_t)(chip & 0x07U);
      if ((bank_active_mask[b] & (1U << c)) != 0U)
      {
        active_slot[count] = slot;
        active_chip[count] = chip;
        count++;
      }
    }
  }
  cached_core_count = count;
  core_topology_valid = (count > 0U) ? 1U : 0U;
  return count;
}

static HAL_StatusTypeDef GPU_ProcessFrame(void)
{
  uint32_t composite_length = 0U;
  uint8_t first_output = 1U;
  uint16_t core_first_row[GPU_TOTAL_CORES];
  uint16_t core_row_count[GPU_TOTAL_CORES];
  int8_t core_idx_map[GPU_SLOT_COUNT][GPU_CORES_PER_SLOT];

  HAL_GPIO_WritePin(GPU_LED_GPIO_Port, GPU_LED_Pin, GPIO_PIN_SET);

  uint8_t core_count = (core_topology_valid != 0U) ? cached_core_count : GPU_ProbeActiveCores(frame_sequence);
  if (core_count == 0U)
  {
    HAL_GPIO_WritePin(GPU_LED_GPIO_Port, GPU_LED_Pin, GPIO_PIN_RESET);
    return GPU_ReportNack(frame_sequence, GPU_ERR_NO_CORES);
  }

  memset(core_idx_map, -1, sizeof(core_idx_map));
  for (uint8_t i = 0U; i < core_count; i++)
  {
    uint16_t first_row = (uint16_t)(((uint32_t)frame_height * i) / core_count);
    uint16_t end_row = (uint16_t)(((uint32_t)frame_height * (i + 1U)) / core_count);
    core_first_row[i] = first_row;
    core_row_count[i] = (end_row > first_row) ? (uint16_t)(end_row - first_row) : 0U;
    core_idx_map[active_slot[i]][active_chip[i]] = (int8_t)i;
  }

  /* Stage 1: Parallel dispatch per bank across all 10 SPI channels */
  for (uint8_t b = 0U; b < 8U; b++)
  {
    uint16_t mask = bank_active_mask[b];
    if (mask == 0U) continue;

    uint32_t max_region_bytes = 0U;
    uint16_t active_mask = 0U;
    for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
    {
      if ((mask & (1U << c)) == 0U) continue;
      uint8_t slot = c >> 1U;
      uint8_t chip = (uint8_t)(((c & 1U) << 3U) | b);
      int8_t idx = core_idx_map[slot][chip];
      if ((idx < 0) || (core_row_count[idx] == 0U)) continue;

      uint32_t reg_bytes = (uint32_t)frame_width * (uint32_t)core_row_count[idx] * GPU_PIXEL_BYTES;
      if (reg_bytes > max_region_bytes) max_region_bytes = reg_bytes;

      uint8_t *p = &bank_tx_buf[c][GPU_SPI_REQUEST_HEADER];
      WriteU16LE(&p[0], frame_width);
      WriteU16LE(&p[2], frame_height);
      WriteU16LE(&p[4], core_first_row[idx]);
      WriteU16LE(&p[6], core_row_count[idx]);
      p[8] = frame_format;
      WriteU32LE(&p[9], reg_bytes);
      active_mask |= (uint16_t)(1U << c);
    }

    if (active_mask == 0U) continue;

    uint16_t ok_mask = 0U;
    if (M2_Bank_Command(b, active_mask, frame_sequence, GPU_CMD_BEGIN_REGION, 13U, 0U, &ok_mask) != HAL_OK)
    {
      for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
      {
        if (((active_mask & (1U << c)) != 0U) && ((ok_mask & (1U << c)) == 0U))
        {
          uint8_t slot = c >> 1U;
          uint8_t chip = (uint8_t)(((c & 1U) << 3U) | b);
          int8_t idx = core_idx_map[slot][chip];
          if (GPU_DispatchCore(slot, chip, core_first_row[idx], core_row_count[idx], frame_sequence) != HAL_OK)
          {
            core_topology_valid = 0U;
            HAL_GPIO_WritePin(GPU_LED_GPIO_Port, GPU_LED_Pin, GPIO_PIN_RESET);
            return GPU_ReportNack(frame_sequence, GPU_ERR_SPI_ARQ);
          }
        }
      }
    }

    uint32_t reg_offset = 0U;
    while (reg_offset < max_region_bytes)
    {
      uint16_t send_mask = 0U;
      uint16_t min_chunk = GPU_SPI_DATA_CHUNK_BYTES;
      for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
      {
        if ((active_mask & (1U << c)) == 0U) continue;
        uint8_t slot = c >> 1U;
        uint8_t chip = (uint8_t)(((c & 1U) << 3U) | b);
        int8_t idx = core_idx_map[slot][chip];
        uint32_t reg_bytes = (uint32_t)frame_width * (uint32_t)core_row_count[idx] * GPU_PIXEL_BYTES;
        if (reg_offset >= reg_bytes) continue;

        uint16_t chunk = (uint16_t)(reg_bytes - reg_offset);
        if (chunk < min_chunk) min_chunk = chunk;
        send_mask |= (uint16_t)(1U << c);
      }

      if (send_mask == 0U) break;

      for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
      {
        if ((send_mask & (1U << c)) == 0U) continue;
        uint8_t slot = c >> 1U;
        uint8_t chip = (uint8_t)(((c & 1U) << 3U) | b);
        int8_t idx = core_idx_map[slot][chip];
        uint32_t row_off = (uint32_t)core_first_row[idx] * frame_width * GPU_PIXEL_BYTES;
        uint8_t *p = &bank_tx_buf[c][GPU_SPI_REQUEST_HEADER];
        WriteU32LE(&p[0], reg_offset);
        memcpy(&p[4], &frame_buffer[row_off + reg_offset], min_chunk);
      }

      if (M2_Bank_Command(b, send_mask, frame_sequence, GPU_CMD_WRITE_PIXELS, (uint16_t)(min_chunk + 4U), 0U, &ok_mask) != HAL_OK)
      {
        for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
        {
          if (((send_mask & (1U << c)) != 0U) && ((ok_mask & (1U << c)) == 0U))
          {
            uint8_t slot = c >> 1U;
            uint8_t chip = (uint8_t)(((c & 1U) << 3U) | b);
            int8_t idx = core_idx_map[slot][chip];
            uint32_t row_off = (uint32_t)core_first_row[idx] * frame_width * GPU_PIXEL_BYTES;
            uint8_t chunk_payload[4U + GPU_SPI_DATA_CHUNK_BYTES];
            WriteU32LE(&chunk_payload[0], reg_offset);
            memcpy(&chunk_payload[4], &frame_buffer[row_off + reg_offset], min_chunk);
            if (M2_Command_With_Retry(slot, chip, frame_sequence, GPU_CMD_WRITE_PIXELS, chunk_payload, (uint16_t)(min_chunk + 4U), 0U) != HAL_OK)
            {
              core_topology_valid = 0U;
              HAL_GPIO_WritePin(GPU_LED_GPIO_Port, GPU_LED_Pin, GPIO_PIN_RESET);
              return GPU_ReportNack(frame_sequence, GPU_ERR_SPI_ARQ);
            }
          }
        }
      }
      reg_offset += min_chunk;
    }
  }

  /* Stage 2: Trigger CMD_RENDER across all banks simultaneously */
  for (uint8_t b = 0U; b < 8U; b++)
  {
    uint16_t mask = bank_active_mask[b];
    if (mask == 0U) continue;
    uint16_t ok_mask = 0U;
    if (M2_Bank_Command(b, mask, frame_sequence, GPU_CMD_RENDER, 0U, 0U, &ok_mask) != HAL_OK)
    {
      for (uint8_t c = 0U; c < GPU_SPI_CHANNEL_COUNT; c++)
      {
        if (((mask & (1U << c)) != 0U) && ((ok_mask & (1U << c)) == 0U))
        {
          if (M2_Command_With_Retry(c >> 1U, (uint8_t)(((c & 1U) << 3U) | b), frame_sequence, GPU_CMD_RENDER, NULL, 0U, 0U) != HAL_OK)
          {
            core_topology_valid = 0U;
            HAL_GPIO_WritePin(GPU_LED_GPIO_Port, GPU_LED_Pin, GPIO_PIN_RESET);
            return GPU_ReportNack(frame_sequence, GPU_ERR_SPI_ARQ);
          }
        }
      }
    }
  }

  /* Stage 3: Poll & fetch rendered ASCII slices */
  for (uint8_t i = 0U; i < core_count; i++)
  {
    if (core_row_count[i] == 0U) continue;
    if (GPU_RenderAndFetchCore(active_slot[i], active_chip[i], frame_sequence, &composite_length, &first_output) != HAL_OK)
    {
      core_topology_valid = 0U;
      HAL_GPIO_WritePin(GPU_LED_GPIO_Port, GPU_LED_Pin, GPIO_PIN_RESET);
      return GPU_ReportNack(frame_sequence, GPU_ERR_SPI_ARQ);
    }
  }

  HAL_GPIO_WritePin(GPU_LED_GPIO_Port, GPU_LED_Pin, GPIO_PIN_RESET);
  return GPU_SendComposite(composite_length);
}

static HAL_StatusTypeDef GPU_DispatchCore(uint8_t slot, uint8_t chip, uint16_t first_row, uint16_t row_count, uint16_t sequence)
{
  uint8_t begin_payload[13];
  uint8_t chunk_payload[4U + GPU_SPI_DATA_CHUNK_BYTES];
  uint32_t region_bytes = (uint32_t)frame_width * (uint32_t)row_count * GPU_PIXEL_BYTES;

  WriteU16LE(&begin_payload[0], frame_width);
  WriteU16LE(&begin_payload[2], frame_height);
  WriteU16LE(&begin_payload[4], first_row);
  WriteU16LE(&begin_payload[6], row_count);
  begin_payload[8] = frame_format;
  WriteU32LE(&begin_payload[9], region_bytes);

  if (M2_Command_With_Retry(slot, chip, sequence, GPU_CMD_BEGIN_REGION, begin_payload, sizeof(begin_payload), 0U) != HAL_OK)
    return HAL_ERROR;

  uint32_t row_offset = (uint32_t)first_row * frame_width * GPU_PIXEL_BYTES;
  uint32_t region_offset = 0U;
  while (region_offset < region_bytes)
  {
    uint16_t chunk_length = (uint16_t)(region_bytes - region_offset);
    if (chunk_length > GPU_SPI_DATA_CHUNK_BYTES) chunk_length = GPU_SPI_DATA_CHUNK_BYTES;

    WriteU32LE(&chunk_payload[0], region_offset);
    memcpy(&chunk_payload[4], &frame_buffer[row_offset + region_offset], chunk_length);
    if (M2_Command_With_Retry(slot, chip, sequence, GPU_CMD_WRITE_PIXELS, chunk_payload, (uint16_t)(chunk_length + 4U), 0U) != HAL_OK)
      return HAL_ERROR;

    region_offset += chunk_length;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef GPU_RenderAndFetchCore(uint8_t slot, uint8_t chip, uint16_t sequence, uint32_t *composite_length, uint8_t *first_output)
{
  uint8_t status_payload[1] = {0U};
  uint8_t read_payload[4];
  uint32_t started = HAL_GetTick();

  do {
    if (M2_Command_With_Retry(slot, chip, sequence, GPU_CMD_STATUS, NULL, 0U, 1U) != HAL_OK) return HAL_ERROR;
    status_payload[0] = spi_reply[GPU_SPI_RESPONSE_HEADER];
    if (status_payload[0] == 1U) break;
    if (status_payload[0] != 0U) return HAL_ERROR;
  } while ((uint32_t)(HAL_GetTick() - started) < GPU_RENDER_TIMEOUT_MS);

  if (status_payload[0] != 1U) return HAL_TIMEOUT;

  if (M2_Command_With_Retry(slot, chip, sequence, GPU_CMD_TEXT_INFO, NULL, 0U, 2U) != HAL_OK) return HAL_ERROR;
  uint16_t text_length = ReadU16LE(&spi_reply[GPU_SPI_RESPONSE_HEADER]);
  if (text_length > GPU_TEXT_BYTES_PER_SLOT) return HAL_ERROR;

  if ((*first_output == 0U) && (*composite_length + 2U > GPU_COMPOSITE_BYTES)) return HAL_ERROR;
  if (*first_output == 0U)
  {
    composite_buffer[(*composite_length)++] = (uint8_t)'\r';
    composite_buffer[(*composite_length)++] = (uint8_t)'\n';
  }
  *first_output = 0U;

  if (*composite_length + text_length > GPU_COMPOSITE_BYTES) return HAL_ERROR;
  if (text_length != 0U)
  {
    WriteU16LE(&read_payload[0], 0U);
    WriteU16LE(&read_payload[2], text_length);
    if (M2_Command_With_Retry(slot, chip, sequence, GPU_CMD_READ_TEXT, read_payload, sizeof(read_payload), text_length) != HAL_OK)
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
    }

    uint16_t packet_length = (uint16_t)((length - offset) > GPU_USB_TX_CHUNK_BYTES ? GPU_USB_TX_CHUNK_BYTES : (length - offset));
    started = HAL_GetTick();
    uint8_t result;
    do {
      usb_tx_complete = 0U;
      result = usb_transmit((uint8_t *)&data[offset], packet_length);
      if (result == 0U) break;
      usb_tx_complete = 1U;
      if (result != 1U) return HAL_ERROR;
    } while ((uint32_t)(HAL_GetTick() - started) < GPU_USB_TX_TIMEOUT_MS);

    if (result != 0U) return HAL_TIMEOUT;
    offset += packet_length;
  }
  return HAL_OK;
}

static HAL_StatusTypeDef GPU_ReportNack(uint16_t sequence, uint8_t error_code)
{
  uint8_t message[28] = "\r\n[GPU NACK 0000 E00]\r\n";
  static const char hex[] = "0123456789ABCDEF";
  message[12] = (uint8_t)hex[(sequence >> 12U) & 0x0FU];
  message[13] = (uint8_t)hex[(sequence >> 8U) & 0x0FU];
  message[14] = (uint8_t)hex[(sequence >> 4U) & 0x0FU];
  message[15] = (uint8_t)hex[sequence & 0x0FU];
  message[18] = (uint8_t)('0' + ((error_code / 10U) % 10U));
  message[19] = (uint8_t)('0' + (error_code % 10U));
  return GPU_WriteUsb(message, 23U);
}

static HAL_StatusTypeDef M2_Command_With_Retry(uint8_t slot, uint8_t chip, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length)
{
  uint8_t channel_idx = (uint8_t)((slot * 2U) + (chip >> 3U));
  for (uint8_t retry = 0U; retry < GPU_SPI_MAX_RETRIES; retry++)
  {
    if (M2_Command(slot, chip, sequence, command, payload, payload_length, expected_reply_length) == HAL_OK)
    {
      return HAL_OK;
    }
    M2_FlushChannel(channel_idx);
    Delay_us(50U);
  }
  return HAL_ERROR;
}

static HAL_StatusTypeDef M2_Command(uint8_t slot, uint8_t chip, uint16_t sequence, uint8_t command, const uint8_t *payload, uint16_t payload_length, uint16_t expected_reply_length)
{
  if ((slot >= GPU_SLOT_COUNT) || (chip >= GPU_CORES_PER_SLOT) ||
      (payload_length > (GPU_SPI_REQUEST_MAX - GPU_SPI_REQUEST_HEADER - GPU_SPI_CRC_BYTES)) ||
      (expected_reply_length > GPU_TEXT_BYTES_PER_SLOT))
    return HAL_ERROR;

  uint8_t channel_idx = (uint8_t)((slot * 2U) + (chip >> 3U));

  spi_request[0] = GPU_SPI_REQUEST_SYNC_0;
  spi_request[1] = GPU_SPI_REQUEST_SYNC_1;
  spi_request[2] = GPU_SPI_VERSION;
  spi_request[3] = command;
  WriteU16LE(&spi_request[4], sequence);
  WriteU16LE(&spi_request[6], payload_length);
  if ((payload_length != 0U) && (payload != NULL))
  {
    memcpy(&spi_request[GPU_SPI_REQUEST_HEADER], payload, payload_length);
  }

  uint16_t request_length = (uint16_t)(GPU_SPI_REQUEST_HEADER + payload_length);
  uint16_t crc = CRC16_CCITT(spi_request, request_length);
  WriteU16LE(&spi_request[request_length], crc);
  request_length += GPU_SPI_CRC_BYTES;

  Select_M2_Chip(slot, chip);
  HAL_StatusTypeDef status = SPI_BitBang_Transmit(channel_idx, spi_request, request_length);
  M2_DeselectAll();
  if (status != HAL_OK) return status;

  uint16_t reply_length = (uint16_t)(GPU_SPI_RESPONSE_HEADER + expected_reply_length + GPU_SPI_CRC_BYTES);
  memset(spi_reply, 0xFF, reply_length);
  Select_M2_Chip(slot, chip);
  status = SPI_BitBang_TransmitReceive(channel_idx, NULL, spi_reply, reply_length);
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
    crc = (uint16_t)((crc << 8U) ^ crc16_table[((crc >> 8U) ^ data[i]) & 0xFFU]);
  }
  return crc;
}

static uint32_t CRC32_UpdateBlock(uint32_t crc, const uint8_t *data, uint32_t length)
{
  for (uint32_t i = 0U; i < length; i++)
  {
    crc = (crc >> 8U) ^ crc32_table[(crc ^ data[i]) & 0xFFU];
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
