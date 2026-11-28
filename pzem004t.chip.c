// PZEM-004T v3.0 simulator for Wokwi - Modbus RTU slave
//
// Protocol (PZEM-004T v3.0 datasheet):
//   9600 8N1, function 0x04 = read input registers, 0x03/0x06 = holding registers,
//   0x42 = reset energy. Default slave address 0xF8 (general address).
//
//   Input registers (0x04)          Holding registers (0x03/0x06)
//     0x0000 voltage      0.1 V       0x0000 alarm threshold  1 W
//     0x0001 current LOW  0.001 A     0x0001 modbus address
//     0x0002 current HIGH
//     0x0003 power LOW    0.1 W
//     0x0004 power HIGH
//     0x0005 energy LOW   1 Wh
//     0x0006 energy HIGH
//     0x0007 frequency    0.1 Hz
//     0x0008 power factor 0.01
//     0x0009 alarm status 0xFFFF = on
//
// ขา OCC เป็นขาเสริมเฉพาะการจำลองใน Wokwi (ของจริงไม่มี!) ต่อจาก PIR เข้ามา
// เพื่อให้โหลดที่จำลองขึ้น-ลงตามการมีคนนั่ง เดโมจะได้เห็นวัตต์ขยับจริงๆ
//
// โหลดที่จำลองปรับได้จาก attrs ของ part ใน diagram.json:
//   "voltage_dv" = แรงดัน หน่วย 0.1V (2200 = 220.0V)
//   "idle_ma"    = กระแสตอนไม่มีคน หน่วย mA (50  = 0.050A)
//   "active_ma"  = กระแสตอนมีคนนั่ง หน่วย mA (450 = 0.450A)

#include "wokwi-api.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#define GENERAL_ADDRESS  0xF8
#define RX_BUF_SIZE      64
#define TX_BUF_SIZE      64
#define FRAME_GAP_US     4000     // 3.5 char times @ 9600 8N1 = 3.65ms -> ใช้ 4ms ตัดเฟรม
#define TICK_US          1000000  // อัปเดตค่าวัดทุก 1 วินาที เหมือนของจริง

#define INPUT_REG_COUNT  10
#define HOLD_REG_COUNT   2

typedef struct {
  uart_dev_t uart;
  timer_t frame_timer;
  timer_t tick_timer;

  uint8_t  rx_buf[RX_BUF_SIZE];
  uint32_t rx_len;
  uint8_t  tx_buf[TX_BUF_SIZE];

  pin_t    occ_pin;
  uint32_t attr_voltage;
  uint32_t attr_idle_ma;
  uint32_t attr_active_ma;

  uint8_t  address;
  uint16_t alarm_threshold_w;

  uint16_t voltage_dv;
  uint32_t load_ma;    // โหลดฐานที่ไต่เข้าหาเป้าหมายอยู่ (ยังไม่ใส่ jitter)
  uint32_t current_ma; // ค่าที่รายงานออกไปจริง = load_ma + jitter
  uint32_t power_dw;
  uint32_t energy_wh;
  double   energy_acc_wh;
  uint16_t freq_dhz;
  uint16_t pf_cc;
  bool     alarm;
} chip_state_t;

// ---------- CRC16 (Modbus, poly 0xA001, init 0xFFFF, ส่ง low byte ก่อน) ----------

static uint16_t modbus_crc(const uint8_t *data, uint32_t len) {
  uint16_t crc = 0xFFFF;
  for (uint32_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

// ---------- การจำลองค่าวัด ----------

static void update_measurements(void *user_data) {
  chip_state_t *chip = (chip_state_t *)user_data;

  int32_t base_v = (int32_t)attr_read(chip->attr_voltage);

  // มีคนนั่ง (PIR = HIGH) โหลดวิ่งเข้าหา active_ma ไม่มีคนก็ไหลกลับไป idle_ma
  bool occupied = pin_read(chip->occ_pin) != 0;
  int32_t target = (int32_t)attr_read(occupied ? chip->attr_active_ma : chip->attr_idle_ma);

  // ไต่เข้าหาเป้าหมาย ไม่กระโดดทันที และขาลงช้ากว่าขาขึ้นตั้งใจให้เหมือนของจริง:
  // คนมานั่งแล้วเปิดเครื่องคือขึ้นเร็ว แต่ตอนลุกไปแล้วจอ/โคมยังเปิดค้าง กว่าจะดับใช้เวลา
  int32_t load = (int32_t)chip->load_ma;
  int32_t diff = target - load;
  if (diff > -5 && diff < 5) {
    load = target;
  } else {
    load += (diff > 0) ? (diff * 2) / 5 : diff / 16;
  }
  if (load < 0) load = 0;
  chip->load_ma = (uint32_t)load;

  int32_t v = base_v + (rand() % 21) - 10;              // แกว่ง +-1.0V
  int32_t i = load;
  if (load > 0) {
    i += (rand() % (load / 10 + 2)) - (load / 20 + 1);  // แกว่งราว +-5%
    if (i < 0) i = 0;
  }

  chip->voltage_dv = (uint16_t)(v < 0 ? 0 : v);
  chip->current_ma = (uint32_t)i;

  // P = V * I * PF
  double watts = (chip->voltage_dv / 10.0) * (chip->current_ma / 1000.0) * (chip->pf_cc / 100.0);
  chip->power_dw = (uint32_t)(watts * 10.0 + 0.5);

  // สะสมพลังงาน: กินไฟ watts วัตต์ นาน 1 วินาที = watts/3600 Wh
  chip->energy_acc_wh += watts / 3600.0;
  chip->energy_wh = (uint32_t)chip->energy_acc_wh;

  chip->alarm = (watts > (double)chip->alarm_threshold_w);
}

static uint16_t read_input_reg(chip_state_t *chip, uint16_t idx) {
  switch (idx) {
    case 0: return chip->voltage_dv;
    case 1: return (uint16_t)(chip->current_ma & 0xFFFF);
    case 2: return (uint16_t)(chip->current_ma >> 16);
    case 3: return (uint16_t)(chip->power_dw & 0xFFFF);
    case 4: return (uint16_t)(chip->power_dw >> 16);
    case 5: return (uint16_t)(chip->energy_wh & 0xFFFF);
    case 6: return (uint16_t)(chip->energy_wh >> 16);
    case 7: return chip->freq_dhz;
    case 8: return chip->pf_cc;
    case 9: return chip->alarm ? 0xFFFF : 0x0000;
    default: return 0;
  }
}

static uint16_t read_hold_reg(chip_state_t *chip, uint16_t idx) {
  switch (idx) {
    case 0: return chip->alarm_threshold_w;
    case 1: return chip->address;
    default: return 0;
  }
}

// ---------- ประกอบและส่ง response ----------

static void send_frame(chip_state_t *chip, uint32_t len) {
  uint16_t crc = modbus_crc(chip->tx_buf, len);
  chip->tx_buf[len]     = (uint8_t)(crc & 0xFF);
  chip->tx_buf[len + 1] = (uint8_t)(crc >> 8);
  uart_write(chip->uart, chip->tx_buf, len + 2);
}

static void send_exception(chip_state_t *chip, uint8_t func, uint8_t code) {
  chip->tx_buf[0] = chip->address;
  chip->tx_buf[1] = func | 0x80;
  chip->tx_buf[2] = code;
  send_frame(chip, 3);
}

static void handle_read(chip_state_t *chip, uint8_t func) {
  uint16_t start = ((uint16_t)chip->rx_buf[2] << 8) | chip->rx_buf[3];
  uint16_t count = ((uint16_t)chip->rx_buf[4] << 8) | chip->rx_buf[5];
  uint16_t limit = (func == 0x04) ? INPUT_REG_COUNT : HOLD_REG_COUNT;

  if (count == 0 || count > limit || start + count > limit) {
    send_exception(chip, func, 0x02); // illegal data address
    return;
  }

  chip->tx_buf[0] = chip->address;
  chip->tx_buf[1] = func;
  chip->tx_buf[2] = (uint8_t)(count * 2);
  for (uint16_t i = 0; i < count; i++) {
    uint16_t value = (func == 0x04) ? read_input_reg(chip, start + i)
                                    : read_hold_reg(chip, start + i);
    chip->tx_buf[3 + i * 2] = (uint8_t)(value >> 8);
    chip->tx_buf[4 + i * 2] = (uint8_t)(value & 0xFF);
  }
  send_frame(chip, 3 + count * 2);
}

static void handle_write_single(chip_state_t *chip) {
  uint16_t reg   = ((uint16_t)chip->rx_buf[2] << 8) | chip->rx_buf[3];
  uint16_t value = ((uint16_t)chip->rx_buf[4] << 8) | chip->rx_buf[5];

  if (reg == 0x0000) {
    chip->alarm_threshold_w = value;
  } else if (reg == 0x0001) {
    if (value < 0x0001 || value > 0x00F7) {
      send_exception(chip, 0x06, 0x03); // illegal data value
      return;
    }
    chip->address = (uint8_t)value;
    printf("PZEM: modbus address changed to 0x%02X\n", chip->address);
  } else {
    send_exception(chip, 0x06, 0x02);
    return;
  }

  // 0x06 ตอบกลับด้วย echo ของ request
  for (uint32_t i = 0; i < 6; i++) {
    chip->tx_buf[i] = chip->rx_buf[i];
  }
  chip->tx_buf[0] = chip->address;
  send_frame(chip, 6);
}

static void process_frame(void *user_data) {
  chip_state_t *chip = (chip_state_t *)user_data;
  uint32_t len = chip->rx_len;
  chip->rx_len = 0;

  if (len < 4) return; // สั้นเกินกว่าจะเป็นเฟรมที่ถูกต้อง

  uint16_t crc_calc = modbus_crc(chip->rx_buf, len - 2);
  uint16_t crc_recv = (uint16_t)chip->rx_buf[len - 2] | ((uint16_t)chip->rx_buf[len - 1] << 8);
  if (crc_calc != crc_recv) {
    printf("PZEM: CRC error (got 0x%04X, want 0x%04X, %u bytes)\n", crc_recv, crc_calc, len);
    return; // Modbus: CRC ไม่ตรง ให้เงียบ ไม่ต้องตอบ
  }

  uint8_t addr = chip->rx_buf[0];
  if (addr != chip->address && addr != GENERAL_ADDRESS) return;

  uint8_t func = chip->rx_buf[1];
  switch (func) {
    case 0x03: // read holding registers
    case 0x04: // read input registers
      if (len != 8) return;
      handle_read(chip, func);
      break;

    case 0x06: // write single holding register
      if (len != 8) return;
      handle_write_single(chip);
      break;

    case 0x42: // reset energy
      chip->energy_acc_wh = 0.0;
      chip->energy_wh = 0;
      chip->tx_buf[0] = chip->address;
      chip->tx_buf[1] = 0x42;
      send_frame(chip, 2);
      printf("PZEM: energy counter reset\n");
      break;

    default:
      send_exception(chip, func, 0x01); // illegal function
      break;
  }
}

// ---------- UART ----------

static void on_uart_rx(void *user_data, uint8_t byte) {
  chip_state_t *chip = (chip_state_t *)user_data;

  if (chip->rx_len < RX_BUF_SIZE) {
    chip->rx_buf[chip->rx_len++] = byte;
  } else {
    chip->rx_len = 0; // เฟรมยาวผิดปกติ ทิ้งแล้วเริ่มใหม่
  }

  // ตัดเฟรมแบบ RTU: ถือว่าจบเฟรมเมื่อสายเงียบครบ 3.5 ตัวอักษร
  timer_stop(chip->frame_timer);
  timer_start(chip->frame_timer, FRAME_GAP_US, false);
}

void chip_init() {
  chip_state_t *chip = calloc(1, sizeof(chip_state_t));
  if (chip == NULL) return;

  // ขา VCC/GND ประกาศไว้ใน chip.json ต้อง init ด้วย ไม่งั้นสายที่ต่อไว้จะลอย
  pin_init("VCC", INPUT);
  pin_init("GND", INPUT);

  // ขาจำลองการมีคน: ถ้าไม่ได้ต่อสายไว้ pulldown จะทำให้อ่านได้ LOW = ไม่มีคน
  chip->occ_pin = pin_init("OCC", INPUT_PULLDOWN);

  chip->address           = GENERAL_ADDRESS;
  chip->alarm_threshold_w = 23000; // ค่า default จาก datasheet (สูงจนเท่ากับปิดการเตือน)
  chip->freq_dhz          = 500;   // 50.0 Hz
  chip->pf_cc             = 95;    // PF 0.95

  chip->attr_voltage   = attr_init("voltage_dv", 2200); // 220.0 V
  chip->attr_idle_ma   = attr_init("idle_ma", 50);      // 0.050 A ตอนโต๊ะว่าง
  chip->attr_active_ma = attr_init("active_ma", 450);   // 0.450 A ตอนมีคนนั่ง
  chip->load_ma        = attr_read(chip->attr_idle_ma);

  const timer_config_t frame_timer_cfg = { .callback = process_frame, .user_data = chip };
  chip->frame_timer = timer_init(&frame_timer_cfg);

  const timer_config_t tick_timer_cfg = { .callback = update_measurements, .user_data = chip };
  chip->tick_timer = timer_init(&tick_timer_cfg);

  const uart_config_t uart_cfg = {
    .baud_rate = 9600,
    .rx        = pin_init("RX", INPUT),
    .tx        = pin_init("TX", OUTPUT),
    .rx_data   = on_uart_rx,
    .user_data = chip,
  };
  chip->uart = uart_init(&uart_cfg);

  update_measurements(chip);
  timer_start(chip->tick_timer, TICK_US, true);

  printf("PZEM-004T v3.0 simulator ready (Modbus RTU slave 0x%02X @ 9600 8N1)\n", chip->address);
}