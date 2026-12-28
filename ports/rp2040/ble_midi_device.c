/*
 * PicoRuby BLE-MIDI Device - RP2040 / RP2350 port (CYW43439 + BTstack:
 * Pico W / Pico 2 W)
 *
 * The same API and behaviour as the ESP32 (NimBLE) port, as a client of
 * picoruby-ble's shared BTstack host (ports/rp2040/btstack_owner.h), next to
 * picoruby-ble_midi_host and the BLE class. The GATT database is
 * ble_midi_device_gatt.gatt, compiled by the build; the owner joins it with
 * the other clients' and hands back our own handles.
 *
 *   BTstack (polled, thread context): GAP / ATT events, characteristic
 *                      writes -> decoder -> RX ring (midi_timed_ring.h)
 *   any context      : BLE_MIDI_DEVICE_send_packet -> TX ring, asks the
 *                      owner for a work call (picoruby_btstack_request)
 *   work call        : TX ring -> encoder -> notifications; enable / disable
 *
 * Differences from the ESP32 port:
 *   - CYW43 must be up first (CYW43.init in Ruby): enable reports :error
 *     otherwise.
 *   - Advertising is claimed from the owner: the BLE class's advertising
 *     (of higher priority) pauses ours, and ours comes back after it.
 *   - TX is not held back BLE_MIDI_DEVICE_TX_BATCH_US: it goes on the next
 *     poll of the stack, which comes at the VM's next task switch or idle.
 *   - Bonds are BTstack's (its flash bank); "forget" is not here.
 *
 * Built with BLE_MIDI_DEVICE_ENABLED=1 (picoruby-r2p2's CMakeLists.txt sets
 * it where there is a CYW43); stubs otherwise.
 */

#include "../../include/ble_midi_device_config.h"
#include "../../include/ble_midi_device.h"

#if BLE_MIDI_DEVICE_ENABLED

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "btstack.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include "btstack_owner.h"      /* picoruby-ble ports/rp2040 */
#include "ble_midi_codec.h"     /* picoruby-midi_transport */
#include "midi_timed_ring.h"    /* picoruby-midi_transport */
#include "midi_transport.h"     /* picoruby-midi_transport */

#include "ble_midi_device_gatt.h"   /* generated from ble_midi_device_gatt.gatt */

#define VAL_HANDLE  ATT_CHARACTERISTIC_7772E5DB_3868_4112_A1A9_F2669D106BF3_01_VALUE_HANDLE
#define CCCD_HANDLE ATT_CHARACTERISTIC_7772E5DB_3868_4112_A1A9_F2669D106BF3_01_CLIENT_CONFIGURATION_HANDLE
#define NAME_HANDLE ATT_CHARACTERISTIC_GAP_DEVICE_NAME_01_VALUE_HANDLE

#define TX_MASK (BLE_MIDI_DEVICE_TX_PACKETS - 1)

/* A notification carries MTU - 3; HCI_ACL_PAYLOAD_SIZE (btstack_config.h)
 * caps the MTU at 255 + 4 - 4 */
#define TX_BUF_MAX 256

typedef struct {
    uint8_t  p[4];
    uint16_t ts;
} tx_entry_t;

/* --- state --- */
static bool s_inited;
static midi_transport_t s_transport;
static midi_tmask_t s_bit;
static char s_name[30] = BLE_MIDI_DEVICE_NAME;

static volatile bool s_wanted;      /* enable(true) asked for */
static volatile bool s_held;        /* we hold the BTstack host */
static volatile ble_midi_device_state_t s_state = BLE_MIDI_DEVICE_OFF;
static volatile hci_con_handle_t s_conn = HCI_CON_HANDLE_INVALID;
static volatile bool s_subscribed;
static volatile uint16_t s_mtu = 23;
static bool s_adv_on;

/* RX: the BTstack callbacks produce, the input task or Ruby consumes */
static midi_timed_ring_t *s_rx;
static ble_midi_decoder_t s_dec;
static ble_midi_sync_t s_sync;
static volatile int32_t s_rx_latency = BLE_MIDI_DEVICE_RX_LATENCY_US;
static int64_t s_rx_now;            /* arrival of the packet being decoded */
static int32_t s_rx_budget;         /* its correction */

/* TX: any context produces, the work call consumes */
static tx_entry_t *s_tx;
static volatile uint32_t s_tx_head, s_tx_tail;
static uint8_t *s_txbuf;            /* TX_BUF_MAX */
static size_t s_tx_pending;         /* a notification refused, to send again */
static uint8_t s_tx_done;           /* how far the oldest TX entry got (SysEx) */
static ble_midi_encoder_t s_enc;
static bool s_enc_open;             /* s_enc holds a packet being filled */

static ble_midi_device_stats_t s_stats;

/* Advertising data: flags + the MIDI service UUID; the name goes in the
 * scan response. BTstack keeps the pointers. */
static uint8_t s_adv[3 + 18];
static uint8_t s_rsp[31];

static picoruby_btstack_client_t s_client;

static inline int64_t now_us(void)
{
    return (int64_t)time_us_64();
}

static inline uint16_t now_ts(void)
{
    return (uint16_t)((now_us() / 1000) & BLE_MIDI_TS_MASK);
}

/* ---------------------------------------------------------------------
 * RX
 * ------------------------------------------------------------------- */

static int32_t rx_budget(void)
{
    int32_t l = s_rx_latency;
    if (l < 0) return ble_midi_sync_auto_budget(s_stats.interval_1250us);
    return l;
}

static void rx_push(void *arg, const uint8_t pkt[4], uint16_t ts)
{
    (void)arg;
    int64_t at = ble_midi_sync_release(&s_sync, ts, s_rx_now, s_rx_budget);
    if (!midi_timed_ring_push(s_rx, pkt, at, ble_midi_sync_sent_us(&s_sync))) {
        s_stats.rx_dropped++;
        return;
    }
    s_stats.rx_messages++;
}

static void set_subscribed(bool on)
{
    bool was = s_subscribed;
    s_subscribed = on;
    s_state = on ? BLE_MIDI_DEVICE_CONNECTED : BLE_MIDI_DEVICE_LINKED;
    if (on && !was) {
        MIDI_transport_notify(s_bit, MIDI_TRANSPORT_EV_CONNECTED);
    } else if (!on && was) {
        MIDI_transport_notify(s_bit, MIDI_TRANSPORT_EV_DISCONNECTED);
    }
}

static void tx_clear(void);

static uint16_t att_read(hci_con_handle_t conn, uint16_t handle, uint16_t offset,
                         uint8_t *buffer, uint16_t buffer_size)
{
    (void)conn;
    if (handle == NAME_HANDLE) {
        return att_read_callback_handle_blob((const uint8_t *)s_name, (uint16_t)strlen(s_name),
                                             offset, buffer, buffer_size);
    }
    if (handle == CCCD_HANDLE) {
        uint8_t v[2] = { s_subscribed ? 1 : 0, 0 };
        return att_read_callback_handle_blob(v, 2, offset, buffer, buffer_size);
    }
    return 0;   /* BLE-MIDI: reads return no payload */
}

static void adv_stop(void);
static void link_down(void);

/* A central uses our service on a link it made through another client's
 * advertising (all advertisers share the address: macOS reconnects a
 * BLE-MIDI device by it, whoever advertises then). Take the link, as if it
 * had connected through ours: one central at a time. */
static bool adopt(hci_con_handle_t conn)
{
    if (!s_wanted || !s_held || s_conn != HCI_CON_HANDLE_INVALID) return false;
    if (!picoruby_btstack_link_join(&s_client, conn)) return false;
    adv_stop();
    link_down();
    s_conn = conn;
    s_state = BLE_MIDI_DEVICE_LINKED;
    s_stats.connections++;
    bd_addr_t a;
    uint8_t type = 0;
    uint16_t interval = 0;
    picoruby_btstack_link_peer(conn, a, &type, &interval);
    memcpy(s_stats.peer, a, 6);
    s_stats.peer_type = type;
    s_stats.interval_1250us = interval;
    s_stats.encrypted = false;
    s_stats.bonded = false;
    uint16_t mtu = att_server_get_mtu(conn);
    if (mtu >= 23) s_mtu = mtu;
    printf("BLE-MIDI device: connected %s (through another client's advertising)\n", bd_addr_to_str(a));
    return true;
}

static int att_write(hci_con_handle_t conn, uint16_t handle, uint16_t mode,
                     uint16_t offset, uint8_t *buf, uint16_t len)
{
    (void)mode; (void)offset;
    if (conn != s_conn && !adopt(conn)) return 0;
    if (handle == CCCD_HANDLE) {
        bool on = len >= 1 && (buf[0] & 0x01);
        set_subscribed(on);
        if (!on) tx_clear();
        return 0;
    }
    if (handle == VAL_HANDLE) {
        s_stats.rx_packets++;
        s_rx_now = now_us();
        s_rx_budget = rx_budget();
        if (ble_midi_decode(&s_dec, buf, len, rx_push, NULL) != 0) {
            s_stats.decode_errors = s_dec.errors;
        }
        midi_timed_ring_commit(s_rx);
        return 0;
    }
    return 0;
}

int BLE_MIDI_DEVICE_bytes_available(void)
{
    if (s_rx == NULL) return 0;
    return midi_timed_ring_bytes_due(s_rx);
}

int BLE_MIDI_DEVICE_read_packet(uint8_t *buf, size_t maxlen)
{
    if (s_rx == NULL) return 0;
    return midi_timed_ring_read(s_rx, buf, maxlen);
}

bool BLE_MIDI_DEVICE_read_now(uint8_t pkt[4], int64_t *sent_us)
{
    if (s_rx == NULL) return false;
    return midi_timed_ring_pop_now(s_rx, pkt, sent_us);
}

void BLE_MIDI_DEVICE_set_rx_latency(int32_t us)
{
    if (us < -1) us = -1;
    if (us > 100000) us = 100000;
    s_rx_latency = us;
}

int32_t BLE_MIDI_DEVICE_rx_latency_setting(void) { return s_rx_latency; }

/* ---------------------------------------------------------------------
 * TX
 * ------------------------------------------------------------------- */

static void tx_clear(void)
{
    uint32_t irq = save_and_disable_interrupts();
    s_tx_tail = s_tx_head;
    restore_interrupts(irq);
    s_tx_pending = 0;
    s_tx_done = 0;
    s_enc_open = false;
    s_enc.sysex_open = false;
}

int BLE_MIDI_DEVICE_send_packet(uint8_t cable, uint8_t cin,
                                uint8_t b1, uint8_t b2, uint8_t b3)
{
    (void)cable;
    if (s_tx == NULL || !BLE_MIDI_DEVICE_is_connected()) {
        s_stats.tx_dropped++;
        return -1;
    }
    uint16_t ts = now_ts();
    uint32_t irq = save_and_disable_interrupts();
    uint32_t head = s_tx_head;
    uint32_t next = (head + 1) & TX_MASK;
    if (next == s_tx_tail) {
        restore_interrupts(irq);
        s_stats.tx_dropped++;
        return -1;
    }
    s_tx[head].p[0] = cin & 0x0F;
    s_tx[head].p[1] = b1;
    s_tx[head].p[2] = b2;
    s_tx[head].p[3] = b3;
    s_tx[head].ts = ts;
    s_tx_head = next;
    restore_interrupts(irq);
    s_stats.tx_messages++;
    picoruby_btstack_request(&s_client);
    return 0;
}

/* true: sent (or the link is gone and it is dropped); false: try again
 * when BTstack says it can send (ATT_EVENT_CAN_SEND_NOW) */
static bool notify(const uint8_t *buf, size_t len)
{
    hci_con_handle_t conn = s_conn;
    if (conn == HCI_CON_HANDLE_INVALID || !s_subscribed) return true;
    if (!att_server_can_send_packet_now(conn)) {
        s_stats.tx_retries++;
        picoruby_btstack_request_can_send_now(&s_client, conn);
        return false;
    }
    uint16_t handle = picoruby_btstack_att_handle(&s_client, VAL_HANDLE);
    if (handle == 0) return true;
    uint8_t rc = att_server_notify(conn, handle, buf, (uint16_t)len);
    if (rc == ERROR_CODE_SUCCESS) {
        s_stats.tx_packets++;
        return true;
    }
    if (rc == BTSTACK_ACL_BUFFERS_FULL) {
        s_stats.tx_retries++;
        picoruby_btstack_request_can_send_now(&s_client, conn);
        return false;
    }
    return true;
}

static void tx_flush(void)
{
    if (!BLE_MIDI_DEVICE_is_connected()) {
        tx_clear();
        return;
    }
    if (s_tx_pending) {
        if (!notify(s_txbuf, s_tx_pending)) return;
        s_tx_pending = 0;
        s_enc_open = false;
    }
    size_t cap = (size_t)s_mtu - 3;
    if (cap > TX_BUF_MAX) cap = TX_BUF_MAX;
    if (cap < 5) cap = 5;

    for (;;) {
        tx_entry_t ent;
        uint32_t irq = save_and_disable_interrupts();
        bool empty = (s_tx_tail == s_tx_head);
        if (!empty) ent = s_tx[s_tx_tail];
        restore_interrupts(irq);
        if (empty) break;

        if (!s_enc_open) {
            ble_midi_encoder_begin(&s_enc, s_txbuf, cap, ent.ts);
            s_enc_open = true;
        }
        uint8_t done = s_tx_done;
        if (ble_midi_encode(&s_enc, ent.p, ent.ts, &done)) {
            s_tx_done = 0;
            irq = save_and_disable_interrupts();
            s_tx_tail = (s_tx_tail + 1) & TX_MASK;
            restore_interrupts(irq);
            continue;
        }
        s_tx_done = done;
        /* packet full */
        if (!notify(s_txbuf, s_enc.len)) {
            s_tx_pending = s_enc.len;
            return;
        }
        s_enc_open = false;
    }
    if (s_enc_open && ble_midi_encoder_pending(&s_enc)) {
        if (!notify(s_txbuf, s_enc.len)) {
            s_tx_pending = s_enc.len;
            return;
        }
    }
    s_enc_open = false;
}

/* ---------------------------------------------------------------------
 * GAP / advertising
 * ------------------------------------------------------------------- */

static void adv_stop(void)
{
    s_adv_on = false;
    picoruby_btstack_unclaim(&s_client, PICORUBY_BTSTACK_PROC_ADV);
}

static void adv_start(void)
{
    if (!s_wanted || !s_held || !picoruby_btstack_ready() || s_conn != HCI_CON_HANDLE_INVALID) return;
    if (s_adv_on) return;
    /* the BLE class may be advertising (it has priority): then ours waits
     * for proc_free */
    if (!picoruby_btstack_claim(&s_client, PICORUBY_BTSTACK_PROC_ADV)) {
        s_state = BLE_MIDI_DEVICE_STARTING;
        return;
    }

    /* flags: LE General Discoverable, BR/EDR not supported */
    size_t n = 0;
    s_adv[n++] = 2;
    s_adv[n++] = BLUETOOTH_DATA_TYPE_FLAGS;
    s_adv[n++] = 0x06;
    s_adv[n++] = 17;
    s_adv[n++] = BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS;
    memcpy(&s_adv[n], BLE_MIDI_SERVICE_UUID_LE, 16);
    n += 16;

    size_t name_len = strlen(s_name);
    if (name_len > sizeof(s_rsp) - 2) name_len = sizeof(s_rsp) - 2;
    s_rsp[0] = (uint8_t)(name_len + 1);
    s_rsp[1] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
    memcpy(&s_rsp[2], s_name, name_len);

    bd_addr_t null_addr;
    memset(null_addr, 0, sizeof(null_addr));
    /* ADV_IND (connectable, scannable), all channels, no filter */
    gap_advertisements_set_params(BLE_MIDI_DEVICE_ADV_ITVL, BLE_MIDI_DEVICE_ADV_ITVL,
                                  0, 0, null_addr, 0x07, 0x00);
    gap_advertisements_set_data((uint8_t)n, s_adv);
    gap_scan_response_set_data((uint8_t)(name_len + 2), s_rsp);
    picoruby_btstack_advertise(&s_client, true);
    s_adv_on = true;
    s_state = BLE_MIDI_DEVICE_ADVERTISING;
}

static void link_down(void)
{
    s_conn = HCI_CON_HANDLE_INVALID;
    s_subscribed = false;
    s_mtu = 23;
    tx_clear();
    ble_midi_decoder_reset(&s_dec);
    ble_midi_sync_reset(&s_sync);
    if (s_rx) midi_timed_ring_clear(s_rx);
}

static void on_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel; (void)size;
    if (packet_type != HCI_EVENT_PACKET || !s_held) return;

    switch (hci_event_packet_get_type(packet)) {
    case HCI_EVENT_META_GAP:
        if (hci_event_gap_meta_get_subevent_code(packet) != GAP_SUBEVENT_LE_CONNECTION_COMPLETE) break;
        /* The owner hands us the links our advertising made, and has
         * turned the advertising off (one central at a time) */
        if (gap_subevent_le_connection_complete_get_role(packet) != HCI_ROLE_SLAVE) break;
        if (gap_subevent_le_connection_complete_get_status(packet) != ERROR_CODE_SUCCESS) {
            break;
        }
        s_adv_on = false;
        {
            hci_con_handle_t conn = gap_subevent_le_connection_complete_get_connection_handle(packet);
            link_down();
            s_conn = conn;
            s_state = BLE_MIDI_DEVICE_LINKED;
            s_stats.connections++;
            bd_addr_t a;
            gap_subevent_le_connection_complete_get_peer_address(packet, a);
            memcpy(s_stats.peer, a, 6);   /* bd_addr_t is most significant first */
            s_stats.peer_type = gap_subevent_le_connection_complete_get_peer_address_type(packet);
            s_stats.encrypted = false;
            s_stats.bonded = false;
            s_stats.interval_1250us = gap_subevent_le_connection_complete_get_conn_interval(packet);
            printf("BLE-MIDI device: connected %s\n", bd_addr_to_str(a));
            if (!s_wanted) {
                gap_disconnect(conn);
                break;
            }
#if BLE_MIDI_DEVICE_CONN_ITVL_MIN > 0
            if (s_stats.interval_1250us > BLE_MIDI_DEVICE_CONN_ITVL_MAX) {
                gap_request_connection_parameter_update(conn, BLE_MIDI_DEVICE_CONN_ITVL_MIN,
                                                        BLE_MIDI_DEVICE_CONN_ITVL_MAX, 0, 200);
            }
#endif
        }
        break;

    case HCI_EVENT_LE_META:
        if (hci_event_le_meta_get_subevent_code(packet) == HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE
            && hci_subevent_le_connection_update_complete_get_connection_handle(packet) == s_conn) {
            s_stats.interval_1250us = hci_subevent_le_connection_update_complete_get_conn_interval(packet);
        }
        break;

    case HCI_EVENT_DISCONNECTION_COMPLETE:
        if (hci_event_disconnection_complete_get_connection_handle(packet) == s_conn) {
            printf("BLE-MIDI device: disconnected (reason 0x%02X)\n",
                   hci_event_disconnection_complete_get_reason(packet));
            bool was = s_subscribed;
            link_down();
            if (was) MIDI_transport_notify(s_bit, MIDI_TRANSPORT_EV_DISCONNECTED);
            s_state = s_wanted ? BLE_MIDI_DEVICE_STARTING : BLE_MIDI_DEVICE_OFF;
            adv_start();
        }
        break;

    case HCI_EVENT_ENCRYPTION_CHANGE:
        if (hci_event_encryption_change_get_connection_handle(packet) == s_conn) {
            s_stats.encrypted = hci_event_encryption_change_get_encryption_enabled(packet) != 0;
        }
        break;

    case SM_EVENT_PAIRING_COMPLETE:
        if (sm_event_pairing_complete_get_handle(packet) == s_conn
            && sm_event_pairing_complete_get_status(packet) == ERROR_CODE_SUCCESS) {
            s_stats.bonded = true;
        }
        break;

    case ATT_EVENT_MTU_EXCHANGE_COMPLETE:
        if (att_event_mtu_exchange_complete_get_handle(packet) == s_conn) {
            s_mtu = att_event_mtu_exchange_complete_get_MTU(packet);
        }
        break;

    case ATT_EVENT_CAN_SEND_NOW:
        tx_flush();
        break;

    default:
        break;
    }
}

/* ---------------------------------------------------------------------
 * The BTstack client
 * ------------------------------------------------------------------- */

static void client_ready(void)
{
    printf("BLE-MIDI device: advertising as \"%s\"\n", s_name);
    adv_start();
}

static void client_down(int reason)
{
    (void)reason;
    bool was = s_subscribed;
    link_down();
    s_adv_on = false;
    if (was) MIDI_transport_notify(s_bit, MIDI_TRANSPORT_EV_DISCONNECTED);
    if (s_wanted) s_state = BLE_MIDI_DEVICE_STARTING;
}

static void client_work(void)
{
    tx_flush();
}

/* The BLE class took the advertising: the owner has stopped it */
static void client_yield(int proc)
{
    if (proc != PICORUBY_BTSTACK_PROC_ADV) return;
    s_adv_on = false;
    if (s_wanted && s_conn == HCI_CON_HANDLE_INVALID) s_state = BLE_MIDI_DEVICE_STARTING;
}

static void client_proc_free(int proc)
{
    if (proc == PICORUBY_BTSTACK_PROC_ADV) adv_start();
}

static picoruby_btstack_client_t s_client = {
    .name = "BLE-MIDI device",
    .priority = 0,
    .on_ready = client_ready,
    .on_reset = client_down,
    .on_event = on_event,
    .on_work = client_work,
    .yield = client_yield,
    .proc_free = client_proc_free,
};

static void do_enable(void)
{
    if (!s_wanted || s_held) return;
    s_state = BLE_MIDI_DEVICE_STARTING;
    picoruby_btstack_set_att_db(&s_client, profile_data, att_read, att_write);
    if (picoruby_btstack_acquire(&s_client) != 0) {
        s_state = BLE_MIDI_DEVICE_ERROR;
        return;
    }
    s_held = true;
    adv_start();    /* at once when the host was up already */
}

static void do_disable(void)
{
    if (s_wanted || !s_held) return;
    hci_con_handle_t conn = s_conn;
    if (conn != HCI_CON_HANDLE_INVALID) gap_disconnect(conn);
    adv_stop();
    bool was = s_subscribed;
    link_down();
    if (was) MIDI_transport_notify(s_bit, MIDI_TRANSPORT_EV_DISCONNECTED);
    s_held = false;
    picoruby_btstack_release(&s_client);
    s_state = BLE_MIDI_DEVICE_OFF;
}

/* ---------------------------------------------------------------------
 * Transport + public API
 * ------------------------------------------------------------------- */

static int t_send(void *ctx, uint8_t cable, uint8_t cin, uint8_t b1, uint8_t b2, uint8_t b3)
{
    (void)ctx;
    return BLE_MIDI_DEVICE_send_packet(cable, cin, b1, b2, b3);
}
static int t_read(void *ctx, uint8_t *buf, size_t maxlen) { (void)ctx; return BLE_MIDI_DEVICE_read_packet(buf, maxlen); }
static int t_avail(void *ctx) { (void)ctx; return BLE_MIDI_DEVICE_bytes_available(); }
static bool t_connected(void *ctx) { (void)ctx; return BLE_MIDI_DEVICE_is_connected(); }

static const midi_transport_ops_t s_ops = {
    .send_packet     = t_send,
    .read_bytes      = t_read,
    .bytes_available = t_avail,
    .is_connected    = t_connected,
    .transport_id    = MIDI_TRANSPORT_ID_BLE,
};

/* Received packets are due: wake whoever reads them */
static void rx_wake(void *arg)
{
    (void)arg;
    MIDI_transport_notify(s_bit, MIDI_TRANSPORT_EV_DATA_READY);
}

int BLE_MIDI_DEVICE_init(void)
{
    if (s_inited) return 0;
    if (s_rx == NULL) s_rx = midi_timed_ring_new(BLE_MIDI_DEVICE_RX_PACKETS, "ble_midi_dev_rx",
                                                 rx_wake, NULL);
    if (s_tx == NULL) s_tx = calloc(BLE_MIDI_DEVICE_TX_PACKETS, sizeof(tx_entry_t));
    if (s_txbuf == NULL) s_txbuf = malloc(TX_BUF_MAX);
    if (!s_rx || !s_tx || !s_txbuf) {
        printf("BLE-MIDI device: out of memory\n");
        return -1;
    }
    ble_midi_decoder_reset(&s_dec);

    s_transport.ops = &s_ops;
    s_transport.ctx = NULL;
    s_bit = MIDI_transport_register_with(&s_transport,
                                         MIDI_TRANSPORT_F_PACKET_SOURCE | MIDI_TRANSPORT_F_TRACK_CLOCK);
    s_inited = true;
    return 0;
}

bool BLE_MIDI_DEVICE_available(void) { return true; }

/* Called from the VM: BTstack runs in the same (polled) thread context, so
 * the work is done here at once rather than handed to a task. */
int BLE_MIDI_DEVICE_enable(bool on)
{
    if (BLE_MIDI_DEVICE_init() != 0) return -1;
    s_wanted = on;
    if (on && s_state == BLE_MIDI_DEVICE_ERROR) s_state = BLE_MIDI_DEVICE_OFF;
    if (on) do_enable();
    else if (s_held) do_disable();
    else s_state = BLE_MIDI_DEVICE_OFF;
    return 0;
}

bool BLE_MIDI_DEVICE_is_enabled(void) { return s_wanted; }

void BLE_MIDI_DEVICE_set_name(const char *name)
{
    if (name == NULL) return;
    strncpy(s_name, name, sizeof(s_name) - 1);
    s_name[sizeof(s_name) - 1] = '\0';
    /* advertising restarts with it when it is on and nobody is connected */
    if (s_adv_on) {
        adv_stop();
        adv_start();
    }
}

const char *BLE_MIDI_DEVICE_name(void) { return s_name; }

bool BLE_MIDI_DEVICE_is_connected(void)
{
    return s_conn != HCI_CON_HANDLE_INVALID && s_subscribed;
}

midi_tmask_t BLE_MIDI_DEVICE_transport_bit(void) { return s_bit; }

void BLE_MIDI_DEVICE_disconnect(void)
{
    hci_con_handle_t conn = s_conn;
    if (conn != HCI_CON_HANDLE_INVALID) gap_disconnect(conn);
}

void BLE_MIDI_DEVICE_stats(ble_midi_device_stats_t *out)
{
    if (out == NULL) return;
    *out = s_stats;
    out->state = s_state;
    out->mtu = s_mtu;
    out->decode_errors = s_dec.errors;
    out->rx_late = s_sync.late;
    out->rx_latency_us = rx_budget();
}

#else  /* !BLE_MIDI_DEVICE_ENABLED */

#include <string.h>

int  BLE_MIDI_DEVICE_init(void) { return -1; }
bool BLE_MIDI_DEVICE_available(void) { return false; }
int  BLE_MIDI_DEVICE_enable(bool on) { (void)on; return -1; }
bool BLE_MIDI_DEVICE_is_enabled(void) { return false; }
void BLE_MIDI_DEVICE_set_name(const char *name) { (void)name; }
const char *BLE_MIDI_DEVICE_name(void) { return ""; }
bool BLE_MIDI_DEVICE_is_connected(void) { return false; }
midi_tmask_t BLE_MIDI_DEVICE_transport_bit(void) { return 0; }
int  BLE_MIDI_DEVICE_send_packet(uint8_t cable, uint8_t cin, uint8_t b1, uint8_t b2, uint8_t b3)
{
    (void)cable; (void)cin; (void)b1; (void)b2; (void)b3;
    return -1;
}
int  BLE_MIDI_DEVICE_bytes_available(void) { return 0; }
int  BLE_MIDI_DEVICE_read_packet(uint8_t *buf, size_t maxlen) { (void)buf; (void)maxlen; return 0; }
bool BLE_MIDI_DEVICE_read_now(uint8_t pkt[4], int64_t *sent_us) { (void)pkt; (void)sent_us; return false; }
void BLE_MIDI_DEVICE_disconnect(void) {}
void BLE_MIDI_DEVICE_set_rx_latency(int32_t us) { (void)us; }
int32_t BLE_MIDI_DEVICE_rx_latency_setting(void) { return 0; }
void BLE_MIDI_DEVICE_stats(ble_midi_device_stats_t *out)
{
    if (out) memset(out, 0, sizeof(*out));
}

#endif /* BLE_MIDI_DEVICE_ENABLED */
