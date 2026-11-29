/* SPDX-License-Identifier: MIT */
#include "can_node_diag.h"

#include <stddef.h>
#include <string.h>

#include "can_node_config.h"

#define DIAG_READY_MARK 0x48374447U /* "H7DG" */

static bool diag_ready(const can_node_diag_t *d) {
  return (d != NULL) && (d->ready == DIAG_READY_MARK);
}

static can_node_diag_response_t *free_response_slot(can_node_diag_t *d) {
  can_node_diag_response_t *slot = NULL;
  if (d->response_count < CAN_NODE_DIAG_RESPONSES) {
    slot = &d->responses[(d->response_head + d->response_count) %
                         CAN_NODE_DIAG_RESPONSES];
  }
  return slot;
}

static void take_uds_output(can_node_diag_t *d, can_node_diag_response_t *slot,
                            const uds_output_t *out) {
  bool reset_now = false;

  if (out->len != 0U) {
    d->stats.responses++;
    if (slot != NULL) {
      slot->len = out->len;
      slot->reset = out->reset;
      d->response_count++;
    } else {
      d->stats.responses_dropped++;
      reset_now = out->reset;
    }
  } else {
    reset_now = out->reset;
  }

  if (out->reset) {
    d->stats.resets++;
    if (d->reset_deadline_us == UINT64_MAX) {
      d->reset_deadline_us = d->call_us + CAN_NODE_RESET_DEADLINE_US;
    }
  }

  if (reset_now) {
    d->reset_due = true;
  }
}

static void finish_tx(can_node_diag_t *d, bool ok) {
  const can_node_diag_response_t *done = &d->responses[d->response_head];

  if (ok) {
    d->stats.responses_sent++;
  } else {
    d->stats.responses_failed++;
  }

  if (done->reset) {
    if (ok && (d->last_tx_token > d->last_confirmed_token)) {
      d->reset_wait_token = d->last_tx_token;
      d->reset_waiting_confirm = true;
    } else {
      d->reset_due = true;
    }
  }

  d->response_head = (d->response_head + 1U) % CAN_NODE_DIAG_RESPONSES;
  d->response_count--;
  d->sending = false;
}

static void drain_rx(can_node_diag_t *d) {
  const isotp_status_t rxs = isotp_rx_status(&d->tp);

  if (rxs == ISOTP_DONE) {
    const int32_t rx_len = isotp_rx_take(&d->tp);
    if (rx_len > 0) {
      const uint32_t ulen = (uint32_t)rx_len;
      can_node_diag_response_t *slot = free_response_slot(d);
      uds_output_t out = {.len = 0U, .reset = false};

      d->stats.last_rx_msg_len = ulen;
      if (ulen > d->stats.max_rx_msg_len) {
        d->stats.max_rx_msg_len = ulen;
      }
      d->stats.requests++;
      (void)uds_request(&d->uds, d->rx_buf, ulen, d->call_us,
                        (slot != NULL) ? slot->data : d->scratch,
                        UDS_RESPONSE_MAX, &out);
      take_uds_output(d, slot, &out);
    }
  } else if ((rxs != ISOTP_IDLE) && (rxs != ISOTP_BUSY)) {
    d->stats.isotp_rx_errors++;
    d->stats.last_isotp_err = (uint8_t)rxs;
    (void)isotp_rx_take(&d->tp);
  } else {
    /* ISOTP_IDLE or ISOTP_BUSY: nothing complete to dispatch yet. */
  }
}

static void settle(can_node_diag_t *d) {
  if (d->reset_waiting_confirm &&
      (d->last_confirmed_token >= d->reset_wait_token)) {
    d->reset_waiting_confirm = false;
    d->reset_due = true;
  }
  if (d->call_us >= d->reset_deadline_us) {
    d->reset_due = true;
  }

  drain_rx(d);

  for (uint32_t i = 0U; i <= CAN_NODE_DIAG_RESPONSES; i++) {
    if (d->sending) {
      const isotp_status_t txs = isotp_tx_status(&d->tp);
      if (txs == ISOTP_DONE) {
        finish_tx(d, true);
      } else if (txs != ISOTP_BUSY) {
        d->stats.isotp_tx_errors++;
        d->stats.last_isotp_err = (uint8_t)txs;
        finish_tx(d, false);
      } else {
        /* Multi-frame TX still active. */
      }
    }

    if (!d->sending && (d->response_count > 0U) && !d->reset_due &&
        !d->reset_waiting_confirm) {
      const can_node_diag_response_t *next = &d->responses[d->response_head];
      const isotp_status_t st =
          isotp_send(&d->tp, next->data, next->len, (uint32_t)d->call_us);

      if (st == ISOTP_DONE) {
        finish_tx(d, true);
      } else if (st == ISOTP_BUSY) {
        if (isotp_tx_status(&d->tp) == ISOTP_BUSY) {
          d->sending = true;
        } else {
          /* TX mailbox temporarily full before SF/FF queued; retry on next
           * poll. */
          break;
        }
      } else {
        d->stats.isotp_tx_errors++;
        d->stats.last_isotp_err = (uint8_t)st;
        finish_tx(d, false);
      }
    }
  }

  if (d->reset_waiting_confirm &&
      (d->last_confirmed_token >= d->reset_wait_token)) {
    d->reset_waiting_confirm = false;
    d->reset_due = true;
  }
}

static int cantp_send_cb(void *user, uint32_t can_id, const uint8_t *data,
                         uint8_t len) {
  can_node_diag_t *d = (can_node_diag_t *)user;
  if ((d == NULL) || (data == NULL) || (len > CAN_FD_MAX_DL)) {
    return -1;
  }

  can_frame_t frame = {0};
  frame.id = can_id;
  frame.dlc = len;
#if CAN_NODE_EXTENDED_IDS
  frame.flags = (uint8_t)(frame.flags | CAN_FLAG_EXT);
#endif
#if CAN_NODE_CAN_FD
  frame.flags = (uint8_t)(frame.flags | CAN_FLAG_FD);
#if CAN_NODE_CAN_FD_BRS
  frame.flags = (uint8_t)(frame.flags | CAN_FLAG_BRS);
#endif
#endif
  if (len > 0U) {
    (void)memcpy(frame.data, data, len);
  }

  uint64_t token = 0U;
  const bool taken = d->port.send(d->port.ctx, &frame, &token);
  if (taken) {
    d->stats.frames_out++;
    d->last_tx_token = token;
    return 0;
  }

  d->stats.frames_refused++;
  return -1;
}

bool can_node_diag_init(can_node_diag_t *d, const can_node_diag_port_t *port,
                        const uds_backend_t *backend, uint8_t *rx_buf,
                        uint32_t rx_buf_size) {
  bool ok = (d != NULL) && (port != NULL) && (port->send != NULL) &&
            (backend != NULL) && (rx_buf != NULL) &&
            (rx_buf_size >= UDS_REQUEST_MAX);

  if (ok) {
    const isotp_config_t tp_cfg = {
        .tx_id = CAN_NODE_TX_ID,
        .rx_id = CAN_NODE_RX_ID,
        .send = cantp_send_cb,
        .user = d,
        .rx_buf = rx_buf,
        .rx_cap = rx_buf_size,
        .block_size = (uint8_t)CAN_NODE_ISOTP_BS,
        .st_min = (uint8_t)CAN_NODE_ISOTP_STMIN,
        .tx_dl = (uint8_t)CAN_NODE_TX_DL,
        .padding = (int16_t)CAN_NODE_ISOTP_PADDING,
        .n_bs_ms = (uint16_t)CAN_NODE_ISOTP_N_BS_MS,
        .n_cr_ms = (uint16_t)CAN_NODE_ISOTP_N_CR_MS,
        .wft_max = (uint8_t)CAN_NODE_ISOTP_TX_WFT_MAX,
        .addr_mode = (isotp_addr_mode_t)CAN_NODE_ADDR_MODE,
        .tx_addr = (uint8_t)CAN_NODE_TX_ADDR,
        .rx_addr = (uint8_t)CAN_NODE_RX_ADDR,
    };

    (void)memset(d, 0, sizeof(*d));
    d->port = *port;
    d->rx_buf = rx_buf;
    d->rx_buf_size = rx_buf_size;
    d->reset_deadline_us = UINT64_MAX;

    isotp_init(&d->tp, &tp_cfg);
    ok = uds_init(&d->uds, backend);
    if (ok) {
      d->ready = DIAG_READY_MARK;
    }
  }

  return ok;
}

void can_node_diag_on_frame(can_node_diag_t *d, const can_frame_t *frame,
                            uint64_t now_us) {
  if (!diag_ready(d) || (frame == NULL)) {
    return;
  }

  const bool ext_ok =
      (((frame->flags & CAN_FLAG_EXT) != 0U) == (CAN_NODE_EXTENDED_IDS != 0U));
  const bool fd_ok =
      (CAN_NODE_CAN_FD != 0U) ||
      (((frame->flags & CAN_FLAG_FD) == 0U) && (frame->dlc <= 8U));
  if ((frame->id != CAN_NODE_RX_ID) || ((frame->flags & CAN_FLAG_RTR) != 0U) ||
      !ext_ok || !fd_ok) {
    d->stats.frames_ignored++;
    return;
  }

  d->call_us = now_us;
  d->stats.frames_in++;
  isotp_on_frame(&d->tp, frame->data, frame->dlc, (uint32_t)now_us);
  settle(d);
}

void can_node_diag_on_tx_done(can_node_diag_t *d, uint64_t token,
                              uint64_t now_us) {
  if (diag_ready(d)) {
    d->call_us = now_us;
    d->stats.confirms++;
    if (token > d->last_confirmed_token) {
      d->last_confirmed_token = token;
    }
    settle(d);
  }
}

void can_node_diag_poll(can_node_diag_t *d, uint64_t now_us) {
  if (diag_ready(d)) {
    can_node_diag_response_t *slot = NULL;
    uds_output_t out = {.len = 0U, .reset = false};

    d->call_us = now_us;
    isotp_poll(&d->tp, (uint32_t)now_us);
    settle(d);

    slot = free_response_slot(d);
    (void)uds_poll(&d->uds, now_us, (slot != NULL) ? slot->data : d->scratch,
                   UDS_RESPONSE_MAX, &out);
    take_uds_output(d, slot, &out);
    settle(d);
  }
}

uint64_t can_node_diag_next_deadline(const can_node_diag_t *d) {
  uint64_t deadline = UINT64_MAX;
  if (diag_ready(d)) {
    const uint64_t uds_dl = uds_next_deadline(&d->uds);
    const uint64_t rst_dl = d->reset_due ? UINT64_MAX : d->reset_deadline_us;

    deadline = (uds_dl < rst_dl) ? uds_dl : rst_dl;
    if ((isotp_tx_status(&d->tp) == ISOTP_BUSY) ||
        (isotp_rx_status(&d->tp) == ISOTP_BUSY)) {
      deadline = (d->call_us < deadline) ? d->call_us : deadline;
    }
  }
  return deadline;
}

bool can_node_diag_reset_due(const can_node_diag_t *d) {
  return diag_ready(d) && d->reset_due;
}

bool can_node_diag_is_idle(const can_node_diag_t *d) {
  return diag_ready(d) && (isotp_tx_status(&d->tp) != ISOTP_BUSY) &&
         (isotp_rx_status(&d->tp) != ISOTP_BUSY) && !d->sending &&
         !d->reset_waiting_confirm && !uds_busy(&d->uds);
}

const can_node_diag_stats_t *can_node_diag_stats(const can_node_diag_t *d) {
  return diag_ready(d) ? &d->stats : NULL;
}

void can_node_diag_uds_stats(const can_node_diag_t *d, uds_stats_t *out) {
  if (out != NULL) {
    if (diag_ready(d)) {
      uds_get_stats(&d->uds, out);
    } else {
      (void)memset(out, 0, sizeof(*out));
    }
  }
}

uint8_t can_node_diag_session(const can_node_diag_t *d) {
  return diag_ready(d) ? uds_session(&d->uds) : (uint8_t)UDS_SESSION_DEFAULT;
}
