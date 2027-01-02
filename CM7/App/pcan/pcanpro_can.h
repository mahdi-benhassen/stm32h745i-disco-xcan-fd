#pragma once
#include <stdint.h>

enum
{
  CAN_BUS_1,
  CAN_BUS_2,
  CAN_BUS_TOTAL
};

#define PCAN_FDCAN_CLOCK_HZ   (80000000U)
#define CAN_PAYLOAD_MAX_SIZE  (64U)

struct t_can_msg
{
  uint64_t timestamp64;
  uint32_t timestamp;
  uint32_t id;
  uint32_t tag_low;
  uint32_t tag_high;
  uint16_t tx_delay_us;
  uint8_t  flags;
  uint8_t  size;
  uint8_t  dummy;
  uint8_t  data[CAN_PAYLOAD_MAX_SIZE];
};

struct t_can_stats
{
  uint32_t tx_msgs;
  uint32_t tx_errs;
  uint32_t rx_msgs;
  uint32_t rx_errs;
  uint32_t rx_ovfs;
#ifdef XCAN_DASHBOARD
  uint8_t status;
#endif
};

struct t_can_bitrate
{
  uint16_t brp;
  uint16_t tseg1;
  uint8_t  tseg2;
  uint8_t  sjw;
};

#define MSG_FLAG_STD          (0U << 0)
#define MSG_FLAG_EXT          (1U << 0)
#define MSG_FLAG_RTR          (1U << 1)
#define MSG_FLAG_ECHO_API     (1U << 2)
#define MSG_FLAG_ECHO_HW      (1U << 3)
#define MSG_FLAG_ECHO         (MSG_FLAG_ECHO_API | MSG_FLAG_ECHO_HW)
/* FDCAN */
#define MSG_FLAG_BRS          (1U << 4)
#define MSG_FLAG_FD           (1U << 5)
#define MSG_FLAG_ESI          (1U << 6)
#define MSG_FLAG_SINGLE_SHOT  (1U << 7)

#define CAN_INT_FILTER_MAX (16)
#define CAN_EXT_FILTER_MAX (8)

void pcan_can_poll(void);
uint32_t pcan_can_msg_time(const struct t_can_msg *pmsg, uint32_t nt, uint32_t dt);
int pcan_can_stats(int bus, struct t_can_stats *p_stats);
int pcan_can_init_ex(int bus, uint32_t bitrate);
void pcan_can_set_silent(int bus, uint8_t silent_mode);
void pcan_can_set_iso_mode(int bus, uint8_t iso_mode);
void pcan_can_set_20ab_mode(int bus, uint8_t force_classic);
void pcan_can_set_loopback(int bus, uint8_t loopback);
int pcan_can_set_bus_active(int bus, uint16_t mode);
void pcan_can_tx_abort(int bus);
uint32_t pcan_can_tx_free_slots(int bus);
void pcan_can_set_bitrate(int bus, uint32_t bitrate, int is_data_bitrate);
void pcan_can_set_bitrate_ex(int bus, uint16_t brp, uint8_t tseg1, uint8_t tseg2, uint8_t sjw);
int pcan_can_set_nominal_timing(int bus, uint32_t brp, uint32_t tseg1, uint32_t tseg2, uint32_t sjw);
int pcan_can_set_data_timing(int bus, uint32_t brp, uint32_t tseg1, uint32_t tseg2, uint32_t sjw);
int pcan_can_write(int bus, struct t_can_msg *p_msg);
void pcan_can_install_rx_callback(int bus, int (*rx_isr)(uint8_t, struct t_can_msg *));
void pcan_can_install_tx_callback(int bus, int (*tx_isr)(uint8_t, struct t_can_msg *));
void pcan_can_install_err_callback(int bus, void (*cb)(int, uint32_t));
void pcan_can_install_status_callback(int bus, void (*cb)(uint8_t, uint8_t));

int pcan_can_set_filter_mask(int bus, int num, int format, uint32_t id, uint32_t mask);
int pcan_can_filter_init_stdid_list(int bus, const uint16_t *id_list, int id_len);
