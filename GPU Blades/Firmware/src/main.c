#include "CH57x_common.h"
#include <string.h>

#define SPI_REQ_MAX        145U
#define TEXT_BUF_SIZE      2048U
#define SPI_RESP_HEADER    9U
#define SPI_CRC_BYTES      2U
#define SPI_RESP_MAX       (SPI_RESP_HEADER + TEXT_BUF_SIZE + SPI_CRC_BYTES)
#define PIXEL_BUF_SIZE     3840U /* Up to 12 rows of 160 RGB565 pixels (fits 12KB SRAM) */

#define CMD_BEGIN_REGION   0x10
#define CMD_WRITE_PIXELS   0x11
#define CMD_RENDER         0x12
#define CMD_STATUS         0x13
#define CMD_TEXT_INFO      0x14
#define CMD_READ_TEXT      0x15

static const char ASCII_PALETTE[] = " .:-=+*#%@";

static uint8_t  pixel_buffer[PIXEL_BUF_SIZE];
static char     text_buffer[TEXT_BUF_SIZE];
static uint16_t text_length = 0U;
static volatile uint8_t gpu_state = 1U;

static uint16_t img_width = 0U;
static uint16_t slice_height = 0U;

static uint8_t  rx_buf[SPI_REQ_MAX];
static uint8_t  tx_buf[SPI_RESP_MAX];
static uint16_t tx_total_len = 0U;
static uint8_t  has_pending_reply = 0U;

/* 256-entry CRC16-CCITT (0x1021) lookup table in Flash */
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

static inline uint16_t CRC16_CCITT(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0U; i < len; i++) {
        crc = (uint16_t)((crc << 8U) ^ crc16_table[((crc >> 8U) ^ data[i]) & 0xFFU]);
    }
    return crc;
}

__attribute__((always_inline)) static inline char PixelToAsciiFast(uint16_t rgb565) {
    uint32_t r = (rgb565 >> 11U) & 0x1FU;
    uint32_t g = (rgb565 >> 5U)  & 0x3FU;
    uint32_t b = rgb565 & 0x1FU;

    /* Fixed-point BT.601 luminance mapped directly to [0..9] without division */
    uint32_t lum = (r * 2519U) + (g * 2433U) + (b * 960U);
    uint32_t idx = (lum * 10U) >> 18U;
    if (idx > 9U) idx = 9U;
    return ASCII_PALETTE[idx];
}

void Render_Slice_To_Ascii(void) {
    gpu_state = 0U;
    uint32_t out_idx = 0U;
    uint32_t pix_idx = 0U;
    const uint16_t w = img_width;
    const uint16_t h = slice_height;

    for (uint16_t y = 0U; y < h; y++) {
        for (uint16_t x = 0U; x < w; x++) {
            if (out_idx >= (TEXT_BUF_SIZE - 2U)) break;
            if ((pix_idx + 1U) >= PIXEL_BUF_SIZE) break;
            uint16_t pixel = (uint16_t)pixel_buffer[pix_idx] | ((uint16_t)pixel_buffer[pix_idx + 1U] << 8U);
            pix_idx += 2U;
            text_buffer[out_idx++] = PixelToAsciiFast(pixel);
        }
        if (((y + 1U) < h) && (out_idx < (TEXT_BUF_SIZE - 2U))) {
            text_buffer[out_idx++] = '\n';
        }
        if (out_idx >= (TEXT_BUF_SIZE - 2U)) break;
    }

    text_length = (uint16_t)out_idx;
    gpu_state = 1U;
}

void Process_SPI_Command(uint8_t *req, uint16_t req_len) {
    if ((req_len < 10U) || (req[0] != 0xC3U) || (req[1] != 0x3CU) || (req[2] != 0x01U)) {
        has_pending_reply = 0U;
        return;
    }

    uint8_t cmd = req[3];
    uint16_t sequence = (uint16_t)req[4] | ((uint16_t)req[5] << 8U);
    uint16_t payload_len = (uint16_t)req[6] | ((uint16_t)req[7] << 8U);
    uint8_t *payload = &req[8];

    tx_buf[0] = 0xACU; tx_buf[1] = 0x5AU;
    tx_buf[2] = 0x01U; tx_buf[3] = cmd;
    tx_buf[4] = (uint8_t)sequence; tx_buf[5] = (uint8_t)(sequence >> 8U);
    tx_buf[6] = 0x00U;

    uint16_t resp_payload_len = 0U;

    if ((uint32_t)(8U + payload_len + 2U) > req_len) {
        tx_buf[6] = 0x02U;
    } else {
        uint16_t rx_crc = (uint16_t)req[8U + payload_len] | ((uint16_t)req[9U + payload_len] << 8U);
        uint16_t calc_crc = CRC16_CCITT(req, (uint32_t)(8U + payload_len));
        if (rx_crc != calc_crc) {
            tx_buf[6] = 0x02U;
        }
    }

    if (tx_buf[6] == 0x00U) {
        switch (cmd) {
        case CMD_BEGIN_REGION:
            img_width = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8U);
            slice_height = (uint16_t)payload[6] | ((uint16_t)payload[7] << 8U);
            break;

        case CMD_WRITE_PIXELS: {
            uint32_t offset = (uint32_t)payload[0] | ((uint32_t)payload[1] << 8U) |
                              ((uint32_t)payload[2] << 16U) | ((uint32_t)payload[3] << 24U);
            uint16_t bytes_count = payload_len - 4U;
            if (offset + bytes_count <= PIXEL_BUF_SIZE) {
                memcpy(&pixel_buffer[offset], &payload[4], bytes_count);
            } else {
                tx_buf[6] = 0x03U;
            }
            break;
        }

        case CMD_RENDER:
            Render_Slice_To_Ascii();
            break;

        case CMD_STATUS:
            tx_buf[9] = gpu_state;
            resp_payload_len = 1U;
            break;

        case CMD_TEXT_INFO:
            tx_buf[9] = (uint8_t)text_length;
            tx_buf[10] = (uint8_t)(text_length >> 8U);
            resp_payload_len = 2U;
            break;

        case CMD_READ_TEXT: {
            uint16_t read_offset = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8U);
            uint16_t read_bytes = (uint16_t)payload[2] | ((uint16_t)payload[3] << 8U);
            if ((read_offset + read_bytes <= text_length) && (read_bytes <= TEXT_BUF_SIZE)) {
                memcpy(&tx_buf[9], &text_buffer[read_offset], read_bytes);
                resp_payload_len = read_bytes;
            } else {
                tx_buf[6] = 0x03U;
            }
            break;
        }
        default:
            tx_buf[6] = 0x01U;
            break;
        }
    }

    tx_buf[7] = (uint8_t)resp_payload_len;
    tx_buf[8] = (uint8_t)(resp_payload_len >> 8U);

    uint16_t resp_total = SPI_RESP_HEADER + resp_payload_len;
    uint16_t crc = CRC16_CCITT(tx_buf, resp_total);
    tx_buf[resp_total] = (uint8_t)crc;
    tx_buf[resp_total + 1U] = (uint8_t)(crc >> 8U);
    tx_total_len = resp_total + SPI_CRC_BYTES;
    has_pending_reply = 1U;
}

int main(void) {
    SetSysClock(CLK_SOURCE_HSE_PLL_100MHz);

    /* CH572D SPI0 pins: PA4=SCS, PA5=SCK, PA6=MISO, PA7=MOSI */
    GPIOA_ModeCfg(GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_7, GPIO_ModeIN_PU);
    GPIOA_ModeCfg(GPIO_Pin_6, GPIO_ModeIN_Floating);
    SPI_SlaveInit();
    R8_SPI_CTRL_MOD &= ~RB_SPI_MISO_OE;

    while (1) {
        /* Wait for SCS (PA4) to go LOW */
        while (GPIOA_ReadPortPin(GPIO_Pin_4) != 0U) {
        }

        if (has_pending_reply != 0U) {
            /* Reply phase: FIFO_DIR = 0 (output), drive MISO while SCS is LOW */
            uint16_t tx_idx = 0U;
            R8_SPI_CTRL_MOD = RB_SPI_ALL_CLEAR;
            R8_SPI_CTRL_MOD = RB_SPI_MISO_OE | RB_SPI_MODE_SLAVE;
            GPIOA_ModeCfg(GPIO_Pin_6, GPIO_ModeOut_PP_5mA);
            R8_SPI_INT_FLAG = RB_SPI_IF_BYTE_END | RB_SPI_IF_CNT_END;

            if (tx_total_len > 0U) {
                SetFirstData(tx_buf[tx_idx++]);
            }
            while (GPIOA_ReadPortPin(GPIO_Pin_4) == 0U) {
                if ((R8_SPI_FIFO_COUNT < SPI_FIFO_SIZE) && (tx_idx < tx_total_len)) {
                    R8_SPI_FIFO = tx_buf[tx_idx++];
                }
            }

            GPIOA_ModeCfg(GPIO_Pin_6, GPIO_ModeIN_Floating);
            R8_SPI_CTRL_MOD = RB_SPI_MODE_SLAVE;
            has_pending_reply = 0U;
        } else {
            /* Request phase: FIFO_DIR = 1 (input), receive command bytes into rx_buf while SCS is LOW */
            uint16_t rx_len = 0U;
            R8_SPI_CTRL_MOD = RB_SPI_ALL_CLEAR;
            R8_SPI_CTRL_MOD = RB_SPI_MODE_SLAVE | RB_SPI_FIFO_DIR;
            R8_SPI_INT_FLAG = RB_SPI_IF_BYTE_END | RB_SPI_IF_CNT_END;

            while (GPIOA_ReadPortPin(GPIO_Pin_4) == 0U) {
                if (R8_SPI_FIFO_COUNT != 0U) {
                    uint8_t b = R8_SPI_FIFO;
                    if (rx_len < SPI_REQ_MAX) {
                        rx_buf[rx_len++] = b;
                    }
                }
            }
            /* Drain any remaining bytes in FIFO after SCS rises */
            while (R8_SPI_FIFO_COUNT != 0U) {
                uint8_t b = R8_SPI_FIFO;
                if (rx_len < SPI_REQ_MAX) {
                    rx_buf[rx_len++] = b;
                }
            }

            Process_SPI_Command(rx_buf, rx_len);
        }
    }
}
