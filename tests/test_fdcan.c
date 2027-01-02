/* Exercise the actual CAN backend with STM32 HAL types and simulated registers. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fdcan.h"
#include "pcanpro_can.h"
#include "pcanpro_timestamp.h"

static FDCAN_GlobalTypeDef regs[2];
FDCAN_HandleTypeDef hfdcan1 = { .Instance = &regs[0] };
FDCAN_HandleTypeDef hfdcan2 = { .Instance = &regs[1] };
static unsigned put[2], sent[2], confirmed[2], status[2], now;
static int blocked, fail_start;
static uint64_t retry_time;
static unsigned last_tag;
static int inject_rx[2], received[2];

uint32_t pcan_timestamp_millis(void) { return now; }
uint64_t pcan_timestamp_us64(void) { return now * 1000ULL; }

HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h)
{
  memset(h->Instance, 0, sizeof(*h->Instance));
  put[h == &hfdcan2] = 0;
  h->State = HAL_FDCAN_STATE_READY;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
  if (h == &hfdcan1 && fail_start) return HAL_ERROR;
  h->State = HAL_FDCAN_STATE_BUSY;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h)
{
  h->State = HAL_FDCAN_STATE_READY;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,
    uint32_t std, uint32_t ext, uint32_t rs, uint32_t re)
{
  assert(std == FDCAN_ACCEPT_IN_RX_FIFO0 && ext == FDCAN_ACCEPT_IN_RX_FIFO0);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableISOMode(FDCAN_HandleTypeDef *h) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_DisableISOMode(FDCAN_HandleTypeDef *h) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *h) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_DisableTxDelayCompensation(FDCAN_HandleTypeDef *h) { return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo) { return inject_rx[h == &hfdcan2]; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo,
                                        FDCAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
  assert(inject_rx[h == &hfdcan2]);
  inject_rx[h == &hfdcan2] = 0;
  *hdr = (FDCAN_RxHeaderTypeDef){ .Identifier = 0x222, .DataLength = FDCAN_DLC_BYTES_8 };
  data[0] = 0x11;
  data[1] = 0x22;
  data[7] = 0x88;
  return HAL_OK;
}
static int receive(uint8_t bus, struct t_can_msg *msg)
{
  assert(msg->id == 0x222 && msg->size == 8 && !msg->flags);
  assert(msg->data[0] == 0x11 && msg->data[1] == 0x22 && msg->data[7] == 0x88);
  ++received[bus];
  return 0;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h)
{
  return 32U - (uint32_t)__builtin_popcount(h->Instance->TXBRP);
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
    const FDCAN_TxHeaderTypeDef *hdr, const uint8_t *data)
{
  unsigned bus = h == &hfdcan2;
  const uint32_t slot = 1U << (put[bus]++ % 32U);
  assert(!(h->Instance->TXBRP & slot));
  assert(hdr->Identifier == 0x222 && hdr->DataLength == FDCAN_DLC_BYTES_8);
  h->LatestTxFifoQRequest = slot;
  h->Instance->TXBTO &= ~slot;
  h->Instance->TXBCF &= ~slot;
  h->Instance->TXBRP |= slot;
  ++sent[bus];
  return HAL_OK;
}
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *h)
{
  return h->LatestTxFifoQRequest;
}
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t slots)
{
  h->Instance->TXBCF |= h->Instance->TXBRP & slots;
  h->Instance->TXBRP &= ~slots;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *s)
{
  *s = (FDCAN_ProtocolStatusTypeDef){ .BusOff = !!(h->Instance->PSR & FDCAN_PSR_BO) };
  return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef *h, FDCAN_ErrorCountersTypeDef *c)
{
  *c = (FDCAN_ErrorCountersTypeDef){ .TxErrorCnt = 12, .RxErrorCnt = 34 };
  return HAL_OK;
}
static int echo(uint8_t bus, struct t_can_msg *m)
{
  if (blocked)
  {
    retry_time = m->timestamp64;
    return -1;
  }
  if (retry_time)
  {
    assert(m->timestamp64 == retry_time);
    retry_time = 0;
  }
  if (bus == 1 && confirmed[bus]) assert(m->tag_low == ++last_tag);
  ++confirmed[bus];
  return 0;
}
static void changed(uint8_t bus, uint8_t value) { status[bus] = value; }
static void complete(unsigned bus)
{
  regs[bus].TXBTO |= regs[bus].TXBRP;
  regs[bus].TXBRP = 0;
}

int main(void)
{
  struct t_can_msg frame = { .id = 0x222, .flags = MSG_FLAG_ECHO_API, .size = 8 };
  struct t_can_stats stats;
  hfdcan1.Init.TxFifoQueueElmtsNbr = hfdcan2.Init.TxFifoQueueElmtsNbr = 32;
  for (unsigned b = 0; b < 2; ++b)
  {
    assert(!pcan_can_init_ex(b, 500000));
    pcan_can_install_tx_callback(b, echo);
    pcan_can_install_rx_callback(b, receive);
    pcan_can_install_status_callback(b, changed);
    assert(!pcan_can_set_bus_active(b, 1));
    assert(!pcan_can_write(b, &frame));
  }
  pcan_can_poll();
  assert(sent[0] == 1 && sent[1] == 1 && !confirmed[0] && !confirmed[1]);
  assert(pcan_can_stats(0, &stats) && !stats.tx_msgs);
  /* CH1 remains pending while CH2 runs independently. */
  complete(1);
  inject_rx[0] = 1;
  now = 1;
  blocked = 1;
  pcan_can_poll();
  ++now;
  blocked = 0;
  pcan_can_poll();
  assert(!confirmed[0] && confirmed[1] == 1);
  assert(received[0] == 1 && !received[1]);
  assert(pcan_can_stats(1, &stats) && stats.tx_msgs == 1);
  HAL_FDCAN_AbortTxRequest(&hfdcan1, 1);
  pcan_can_poll();
  assert(pcan_can_stats(0, &stats) && stats.tx_errs == 1 && !stats.tx_msgs && !confirmed[0]);

  /* Saturate the software ring, wrap both rings, keep client tags in order. */
  for (unsigned batch = 0; batch < 4; ++batch)
  {
    for (unsigned n = 0; n < 127; ++n)
    {
      ++frame.tag_low;
      assert(!pcan_can_write(1, &frame));
    }
    assert(!pcan_can_tx_free_slots(1));
    pcan_can_poll();
    for (unsigned n = 0; n < 4; ++n)
    {
      complete(1);
      pcan_can_poll();
    }
    assert(pcan_can_tx_free_slots(1) == 127 && last_tag == frame.tag_low);
  }
  assert(confirmed[1] == 509);
  assert(!pcan_can_write(0, &frame));
  pcan_can_poll();
  pcan_can_tx_abort(0);
  pcan_can_poll();
  assert(!confirmed[0] && pcan_can_tx_free_slots(0) == 127);

  fail_start = 1;
  assert(pcan_can_set_bus_active(0, 1) < 0);
  assert(pcan_can_write(0, &frame) < 0 && hfdcan2.State == HAL_FDCAN_STATE_BUSY);
  fail_start = 0;
  assert(!pcan_can_set_bus_active(0, 1));
  /* Reverse the direction after restarting CH1. */
  assert(!pcan_can_write(0, &frame));
  pcan_can_poll();
  complete(0);
  inject_rx[1] = 1;
  pcan_can_poll();
  assert(confirmed[0] == 1 && received[1] == 1);
  regs[0].PSR = FDCAN_PSR_BO;
  now += 250;
  pcan_can_poll();
  assert(status[0] == 8 && status[1] == 0);
  regs[0].PSR = 0;
  now += 250;
  pcan_can_poll();
  assert(!status[0]);
  puts("PASS: FDCAN dual start, RX on both channels, pending, TXBTO, echo retry, cancellation, wrap, bus-off");
  return 0;
}
