#include "CH57x_common.h"
#include <string.h>

#define SPI_REQ_MAX        145U
#define SPI_RESP_MAX       4107U
#define TEXT_BUF_SIZE      4096U
#define PIXEL_BUF_SIZE     19200U // Max slice size for 160x120 split across 5 slots (2 bytes/pixel)

#define CMD_BEGIN_REGION   0x10
#define CMD_WRITE_PIXELS   0x11
#define CMD_RENDER         0x12
#define CMD_STATUS         0x13
#define CMD_TEXT_INFO      0x14
#define CMD_READ_TEXT      0x15

static const char ASCII_PALETTE[] = " .:-=+*#%@";
#define PALETTE_SIZE (sizeof(ASCII_PALETTE) - 1U)

static uint8_t  pixel_buffer[PIXEL_BUF_SIZE];
static char     text_buffer[TEXT_BUF_SIZE];
static uint16_t text_length = 0U;
static uint8_t  gpu_state = 1U;

static uint16_t img_width = 0U;
static uint16_t slice_height = 0U;

static uint8_t rx_buf[SPI_REQ_MAX];
static uint8_t tx_buf[SPI_RESP_MAX];

uint16_t CRC16_CCITT(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8U;
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (crc & 0x8000U) ? ((crc << 1U) ^ 0x1021U) : (crc << 1U);
        }
    }
    return crc;
}

char PixelToAscii(uint16_t rgb565) {
    uint8_t r = (rgb565 >> 11) & 0x1FU;
    uint8_t g = (rgb565 >> 5)  & 0x3FU;
    uint8_t b = rgb565 & 0x1FU;

    uint32_t r8 = (r * 527U + 23U) >> 6U;
    uint32_t g8 = (g * 259U + 33U) >> 6U;
    uint32_t b8 = (b * 527U + 23U) >> 6U;

    uint32_t gray = (r8 * 299U + g8 * 587U + b8 * 114U) / 1000U;
    return ASCII_PALETTE[(gray * PALETTE_SIZE) / 256U];
}

void Render_Slice_To_Ascii(void) {
    gpu_state = 0U;
    uint32_t total_pixels = (uint32_t)img_width * slice_height;
    uint32_t out_idx = 0U;

    for (uint32_t i = 0U; i < total_pixels; i++) {
        uint16_t pixel = (uint16_t)pixel_buffer[i * 2U] | ((uint16_t)pixel_buffer[i * 2U + 1U] << 8U);
        text_buffer[out_idx++] = PixelToAscii(pixel);

        if (((i + 1U) % img_width == 0U) && ((i + 1U) < total_pixels)) {
            text_buffer[out_idx++] = '\n';
        }
        if (out_idx >= (TEXT_BUF_SIZE - 2U)) break;
    }

    text_length = (uint16_t)out_idx;
    gpu_state = 1U;
}

void Process_SPI_Command(uint8_t *req, uint16_t req_len) {
    if ((req_len < 10U) || (req[0] != 0xC3U) || (req[1] != 0x3CU) || (req[2] != 0x01U)) return;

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
            if (read_offset + read_bytes <= text_length) {
                memcpy(&tx_buf[9], &text_buffer[read_offset], read_bytes);
                resp_payload_len = read_bytes;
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

    uint16_t resp_total = 9U + resp_payload_len;
    uint16_t crc = CRC16_CCITT(tx_buf, resp_total);
    tx_buf[resp_total] = (uint8_t)crc;
    tx_buf[resp_total + 1U] = (uint8_t)(crc >> 8U);
}

int main(void) {
    SetSysClock(CLK_SOURCE_HSE_PLL_60MHz);
    
    GPIOA_ModeCfg(GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15, GPIO_ModeIN_PU);
    SPI_SlaveInit();

    (void)rx_buf;

    while (1) {
        // Polling / Interrupt handling for incoming SPI bytes from STM32 master
    }
}