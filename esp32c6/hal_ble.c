/*
 * ESP32 NimBLE BLE serial transport.
 *
 * Implements hw/hal_ble.h for both ESP32 platforms.  The GATT table exposes
 * the CC2541 FFE0 and Nordic NUS endpoints from
 * docs/fc/ble-msp-transport-design.md section 5; every write feeds one RX
 * byte stream and one TX stream is notified to every subscribed endpoint.
 *
 * NimBLE/GATT code stays in the platform layer.  main/ only sees the
 * byte-stream contract through uart_manager.c.
 *
 * Reference: ESP-IDF v5.5.6 examples/bluetooth/nimble/bleprph.
 */
#include "sdkconfig.h"

#ifdef CONFIG_BT_ENABLED

#include "hal_ble.h"

#include <string.h>

#include "ble/ble_window.h"
#include "platform.h"

#include "esp_bt.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nimble/nimble_npl.h"
#include "host/ble_hs.h"
#include "nimble/hci_common.h"
#include "host/ble_hs_adv.h"
#include "host/ble_uuid.h"
#include "host/ble_att.h"
#include "host/util/util.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define HAL_BLE_RX_RING_SIZE 2048u
#define HAL_BLE_TX_RING_SIZE 4096u
#define HAL_BLE_RX_PDU_MAX   1024u
#define HAL_BLE_TX_CHUNK_MAX 512u
#define HAL_BLE_NAME_MAX     32

static const char *TAG = "hal_ble";

typedef struct {
    uint8_t *storage;
    uint32_t capacity;
    uint32_t mask;
    uint32_t head;
    uint32_t tail;
    SemaphoreHandle_t lock;
} bleRing_t;

static uint8_t s_rxStorage[HAL_BLE_RX_RING_SIZE];
static uint8_t s_txStorage[HAL_BLE_TX_RING_SIZE];
static bleRing_t s_rxRing;
static bleRing_t s_txRing;

static bool s_initialised;
static volatile bool s_ready;
static volatile bool s_connected;
static volatile uint32_t s_generation;
static uint16_t s_connHandle = BLE_HS_CONN_HANDLE_NONE;
static uint8_t s_ownAddrType;
static char s_advertisingName[HAL_BLE_NAME_MAX];

static bleWindow_t s_window;
static portMUX_TYPE s_stateLock = portMUX_INITIALIZER_UNLOCKED;

static volatile bool s_subFfe1;
static volatile bool s_subNus2;
static volatile bool s_subNus3;
static volatile bool s_subAbf2;
static volatile bool s_subSb1k2;
static uint32_t s_txDropBytes;
static uint32_t s_rxDropBytes;

static volatile uint8_t s_lastConnectStatus = 0xFF;
static volatile uint8_t s_lastDisconnectReason = 0xFF;
static volatile uint16_t s_lastConnectHandle = 0xFFFF;
static volatile uint16_t s_lastDisconnectHandle = 0xFFFF;

static uint16_t s_ffe1Handle;
static uint16_t s_nus2Handle;
static uint16_t s_nus3Handle;
static uint16_t s_abf1Handle;
static uint16_t s_abf2Handle;
static uint16_t s_abf3Handle;
static uint16_t s_abf4Handle;
static uint16_t s_sb1k1Handle;
static uint16_t s_sb1k2Handle;

static struct ble_npl_event s_txEvent;

static const ble_uuid128_t s_ffe0Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xe0, 0xff, 0x00, 0x00);
static const ble_uuid128_t s_ffe1Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xe1, 0xff, 0x00, 0x00);
static const ble_uuid128_t s_nusUuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
static const ble_uuid128_t s_nus2Uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);
static const ble_uuid128_t s_nus3Uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e);
static const ble_uuid128_t s_abf0Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xf0, 0xab, 0x00, 0x00);
static const ble_uuid128_t s_abf1Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xf1, 0xab, 0x00, 0x00);
static const ble_uuid128_t s_abf2Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xf2, 0xab, 0x00, 0x00);
static const ble_uuid128_t s_abf3Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xf3, 0xab, 0x00, 0x00);
static const ble_uuid128_t s_abf4Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xf4, 0xab, 0x00, 0x00);
static const ble_uuid128_t s_sb1kUuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00);
static const ble_uuid128_t s_sb1k1Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x01, 0x10, 0x00, 0x00);
static const ble_uuid128_t s_sb1k2Uuid = BLE_UUID128_INIT(
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x02, 0x10, 0x00, 0x00);

static int bleGapEventCb(struct ble_gap_event *event, void *arg);
static int bleGattAccessCb(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg);
static int bleSbAccessCb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg);
static void bleScheduleTx(void);
void ble_store_config_init(void);

/* Write and notify are both enabled so either Configurator or canonical NUS
 * clients can use the same byte pipe (design section 5). */
#define BLE_PIPE_CHR_FLAGS \
    (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | \
     BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY)

static const struct ble_gatt_svc_def s_gattServices[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_ffe0Uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_ffe1Uuid.u,
                .access_cb = bleGattAccessCb,
                .flags = BLE_PIPE_CHR_FLAGS,
                .val_handle = &s_ffe1Handle,
            },
            { 0 },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_nusUuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_nus2Uuid.u,
                .access_cb = bleGattAccessCb,
                .flags = BLE_PIPE_CHR_FLAGS,
                .val_handle = &s_nus2Handle,
            },
            {
                .uuid = &s_nus3Uuid.u,
                .access_cb = bleGattAccessCb,
                .flags = BLE_PIPE_CHR_FLAGS,
                .val_handle = &s_nus3Handle,
            },
            { 0 },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_abf0Uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_abf1Uuid.u,
                .access_cb = bleGattAccessCb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &s_abf1Handle,
            },
            {
                .uuid = &s_abf2Uuid.u,
                .access_cb = bleGattAccessCb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_abf2Handle,
            },
            {
                .uuid = &s_abf3Uuid.u,
                .access_cb = bleSbAccessCb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &s_abf3Handle,
            },
            {
                .uuid = &s_abf4Uuid.u,
                .access_cb = bleGattAccessCb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_abf4Handle,
            },
            { 0 },
        },
    },
    { 0 },
};

static size_t bleRingRead(bleRing_t *ring, uint8_t *out, size_t maxLen,
                          TickType_t wait)
{
    size_t len;
    uint32_t offset;
    size_t first;

    if (ring == NULL || ring->lock == NULL || out == NULL || maxLen == 0) {
        return 0;
    }
    if (xSemaphoreTake(ring->lock, wait) != pdTRUE) {
        return 0;
    }
    len = (size_t)(ring->head - ring->tail);
    if (len > maxLen) {
        len = maxLen;
    }
    offset = ring->tail & ring->mask;
    first = ring->capacity - offset;
    if (first > len) {
        first = len;
    }
    memcpy(out, &ring->storage[offset], first);
    if (len > first) {
        memcpy(out + first, &ring->storage[0], len - first);
    }
    ring->tail += (uint32_t)len;
    (void)xSemaphoreGive(ring->lock);
    return len;
}

static size_t bleRingPeek(bleRing_t *ring, uint8_t *out, size_t maxLen)
{
    size_t len;
    uint32_t offset;
    size_t first;

    if (ring == NULL || ring->lock == NULL || out == NULL || maxLen == 0) {
        return 0;
    }
    if (xSemaphoreTake(ring->lock, portMAX_DELAY) != pdTRUE) {
        return 0;
    }
    len = (size_t)(ring->head - ring->tail);
    if (len > maxLen) {
        len = maxLen;
    }
    offset = ring->tail & ring->mask;
    first = ring->capacity - offset;
    if (first > len) {
        first = len;
    }
    memcpy(out, &ring->storage[offset], first);
    if (len > first) {
        memcpy(out + first, &ring->storage[0], len - first);
    }
    (void)xSemaphoreGive(ring->lock);
    return len;
}

static void bleRingConsume(bleRing_t *ring, size_t len)
{
    uint32_t used;

    if (ring == NULL || ring->lock == NULL || len == 0) {
        return;
    }
    if (xSemaphoreTake(ring->lock, portMAX_DELAY) != pdTRUE) {
        return;
    }
    used = ring->head - ring->tail;
    if (len > used) {
        len = used;
    }
    ring->tail += (uint32_t)len;
    (void)xSemaphoreGive(ring->lock);
}

static bool bleRingWriteAll(bleRing_t *ring, const uint8_t *data, size_t len,
                            TickType_t wait)
{
    uint32_t used;
    uint32_t offset;
    size_t first;

    if (ring == NULL || ring->lock == NULL || data == NULL || len == 0) {
        return false;
    }
    if (xSemaphoreTake(ring->lock, wait) != pdTRUE) {
        return false;
    }
    used = ring->head - ring->tail;
    if ((size_t)(ring->capacity - used) < len) {
        (void)xSemaphoreGive(ring->lock);
        return false;
    }
    offset = ring->head & ring->mask;
    first = ring->capacity - offset;
    if (first > len) {
        first = len;
    }
    memcpy(&ring->storage[offset], data, first);
    if (len > first) {
        memcpy(&ring->storage[0], data + first, len - first);
    }
    ring->head += (uint32_t)len;
    (void)xSemaphoreGive(ring->lock);
    return true;
}

static uint32_t bleRingUsed(bleRing_t *ring)
{
    uint32_t used;

    if (ring == NULL || ring->lock == NULL) {
        return 0;
    }
    if (xSemaphoreTake(ring->lock, 0) != pdTRUE) {
        return ring->capacity;
    }
    used = ring->head - ring->tail;
    (void)xSemaphoreGive(ring->lock);
    return used;
}

static void bleRingReset(bleRing_t *ring)
{
    if (ring == NULL || ring->lock == NULL) {
        return;
    }
    if (xSemaphoreTake(ring->lock, portMAX_DELAY) != pdTRUE) {
        return;
    }
    ring->head = 0;
    ring->tail = 0;
    (void)xSemaphoreGive(ring->lock);
}

static void bleResetRings(void)
{
    bleRingReset(&s_rxRing);
    bleRingReset(&s_txRing);
}

static bool bleNotify(uint16_t handle, const uint8_t *data, size_t len)
{
    struct os_mbuf *om;

    if (handle == 0 || data == NULL || len == 0) {
        return false;
    }
    om = ble_hs_mbuf_from_flat(data, (uint16_t)len);
    if (om == NULL) {
        return false;
    }
    /* The mbuf is consumed whether the notify succeeds or fails. */
    return ble_gatts_notify_custom(s_connHandle, handle, om) == 0;
}

static void bleTxEventCb(struct ble_npl_event *ev)
{
    uint8_t chunk[HAL_BLE_TX_CHUNK_MAX];
    size_t payload;
    uint16_t mtu;

    (void)ev;
    if (!s_connected || s_connHandle == BLE_HS_CONN_HANDLE_NONE) {
        return;
    }
    mtu = ble_att_mtu(s_connHandle);
    payload = mtu > 3u ? (size_t)(mtu - 3u) : 20u;
    if (payload < 20u) {
        payload = 20u;
    }
    if (payload > sizeof(chunk)) {
        payload = sizeof(chunk);
    }

    for (;;) {
        size_t len = bleRingPeek(&s_txRing, chunk, payload);
        bool delivered = false;

        if (len == 0) {
            break;
        }
        if (!s_subFfe1 && !s_subNus2 && !s_subNus3 &&
            !s_subAbf2 && !s_subSb1k2) {
            bleRingConsume(&s_txRing, len);
            s_txDropBytes += (uint32_t)len;
            continue;
        }
        if (s_subFfe1) {
            delivered = bleNotify(s_ffe1Handle, chunk, len) || delivered;
        }
        if (s_subNus2) {
            delivered = bleNotify(s_nus2Handle, chunk, len) || delivered;
        }
        if (s_subNus3) {
            delivered = bleNotify(s_nus3Handle, chunk, len) || delivered;
        }
        if (s_subAbf2) {
            delivered = bleNotify(s_abf2Handle, chunk, len) || delivered;
        }
        if (s_subSb1k2) {
            delivered = bleNotify(s_sb1k2Handle, chunk, len) || delivered;
        }
        if (!delivered) {
            bleRingConsume(&s_txRing, len);
            s_txDropBytes += (uint32_t)len;
            continue;
        }
        bleRingConsume(&s_txRing, len);
    }
}

static void bleScheduleTx(void)
{
    if (s_initialised) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_txEvent);
    }
}

static int bleStartAdvertising(void)
{
    struct ble_hs_adv_fields fields;
    struct ble_hs_adv_fields rspFields;
    struct ble_gap_adv_params params;
    const char *name = ble_svc_gap_device_name();
    int rc;

    static const ble_uuid16_t adv_service_uuid = BLE_UUID16_INIT(0xffe0);

    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (const uint8_t *)name;
    fields.name_len = (uint8_t)strlen(name);
    fields.name_is_complete = 1;
    fields.uuids16 = &adv_service_uuid;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv fields failed: %d", rc);
        return rc;
    }

    /* Some Windows centrals (observed with Intel AX210) discover the
     * ADV_IND but never send CONNECT_IND unless the advertiser answers
     * SCAN_REQ with a non-empty SCAN_RSP.  Android does not require it.
     * Advertising an empty scan response is not enough for those stacks,
     * so advertise the 128-bit NUS UUID there. */
    memset(&rspFields, 0, sizeof(rspFields));
    rspFields.uuids128 = &s_nusUuid;
    rspFields.num_uuids128 = 1;
    rspFields.uuids128_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rspFields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv rsp fields failed: %d", rc);
        return rc;
    }

    memset(&params, 0, sizeof(params));
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    params.itvl_min = 0x20;
    params.itvl_max = 0x20;
    params.channel_map = 0x07;

    rc = ble_gap_adv_start(s_ownAddrType, NULL, BLE_HS_FOREVER, &params,
                           bleGapEventCb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv start failed: %d", rc);
    }
    return rc;
}

static void bleSbNotify(const uint8_t *data, size_t len)
{
    struct os_mbuf *om;

    if (s_connHandle == BLE_HS_CONN_HANDLE_NONE || s_abf4Handle == 0) {
        return;
    }
    om = ble_hs_mbuf_from_flat(data, (uint16_t)len);
    if (om != NULL) {
        (void)ble_gatts_notify_custom(s_connHandle, s_abf4Handle, om);
    }
}

static void bleSbHandshake(const uint8_t *pkt, uint16_t len)
{
    uint8_t resp[24];

    if (len < 2) {
        return;
    }
    if (pkt[0] == 0x02 && len >= 4 && pkt[2] == 0x08) {
        if (pkt[3] == 0x03) {
            static const uint8_t init_resp[] = {0x03, 0x00, 0x02, 0x08, 0x03};
            bleSbNotify(init_resp, sizeof(init_resp));
        } else if (pkt[3] == 0x2d) {
            memset(resp, 0, sizeof(resp));
            resp[0] = 0x26;
            resp[1] = 0x00;
            resp[2] = 0x14;
            resp[3] = 0x08;
            resp[4] = 0x01;
            resp[5] = 0x12;
            resp[6] = 0x10;
            bleSbNotify(resp, 23);
        }
        return;
    }
    if (pkt[0] == 0x0e) {
        static const uint8_t info_resp[] = {
            0xf6, 0x00, 0x0d,
            0x08, 0x01,
            0x12, 0x09,
            'S', 'P', 'E', 'E', 'D', 'Y', 'B', 'E', 'E',
        };
        bleSbNotify(info_resp, sizeof(info_resp));
    }
}

static int bleSbAccessCb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t pkt[64];
    uint16_t total;

    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    total = OS_MBUF_PKTLEN(ctxt->om);
    if (total == 0 || total > sizeof(pkt)) {
        return 0;
    }
    if (ble_hs_mbuf_to_flat(ctxt->om, pkt, sizeof(pkt), NULL) != 0) {
        return 0;
    }
    bleSbHandshake(pkt, total);
    return 0;
}

static int bleGattAccessCb(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t pdu[HAL_BLE_RX_PDU_MAX];
    uint16_t total;

    (void)conn_handle;
    (void)arg;

    total = OS_MBUF_PKTLEN(ctxt->om);

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        return 0;
    }
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (total == 0) {
        return 0;
    }
    if (total > sizeof(pdu) ||
        ble_hs_mbuf_to_flat(ctxt->om, pdu, sizeof(pdu), NULL) != 0) {
        s_rxDropBytes += total;
        return 0;
    }
    if (!bleRingWriteAll(&s_rxRing, pdu, total, 0)) {
        s_rxDropBytes += total;
    }
    return 0;
}

static int bleGapEventCb(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    ESP_LOGI(TAG, "gap event: type=%d", (int)event->type);
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
        ESP_LOGI(TAG, "connect event: handle=%u status=%d",
                 (unsigned)event->connect.conn_handle, event->connect.status);
        s_lastConnectStatus = (uint8_t)event->connect.status;
        s_lastConnectHandle = event->connect.conn_handle;
        if (event->connect.status == 0) {
            bool advActive = ble_gap_adv_active();
            struct ble_gap_conn_desc desc;

            if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0) {
                ESP_LOGI(TAG,
                         "connect: handle=%u itvl=%u latency=%u timeout=%u our_addr_type=%u peer_addr_type=%u",
                         (unsigned)event->connect.conn_handle,
                         (unsigned)desc.conn_itvl,
                         (unsigned)desc.conn_latency,
                         (unsigned)desc.supervision_timeout,
                         (unsigned)desc.our_id_addr.type,
                         (unsigned)desc.peer_id_addr.type);
            } else {
                ESP_LOGW(TAG, "connect: handle=%u desc unavailable",
                         (unsigned)event->connect.conn_handle);
            }

            taskENTER_CRITICAL(&s_stateLock);
            s_connected = true;
            s_connHandle = event->connect.conn_handle;
            s_generation++;
            bleWindowOnConnect(&s_window, platformMillis());
            taskEXIT_CRITICAL(&s_stateLock);

            s_subFfe1 = false;
            s_subNus2 = false;
            s_subNus3 = false;
            bleResetRings();
            if (advActive) {
                (void)ble_gap_adv_stop();
            }
        } else {
            bool advertising;
            bool advActive;

            taskENTER_CRITICAL(&s_stateLock);
            advertising = bleWindowAdvertising(&s_window);
            taskEXIT_CRITICAL(&s_stateLock);
            advActive = ble_gap_adv_active();
            ESP_LOGW(TAG,
                     "connect failed: status=%d adv_window=%d adv_active=%d",
                     event->connect.status, advertising ? 1 : 0,
                     advActive ? 1 : 0);
            if (advertising) {
                (void)bleStartAdvertising();
            }
        }
        return 0;
    }

    case BLE_GAP_EVENT_DISCONNECT: {
        bool advertising;

        s_lastDisconnectReason = (uint8_t)event->disconnect.reason;
        s_lastDisconnectHandle = event->disconnect.conn.conn_handle;
        ESP_LOGW(TAG, "disconnect: handle=%u reason=0x%x",
                 (unsigned)event->disconnect.conn.conn_handle,
                 (unsigned)event->disconnect.reason);
        taskENTER_CRITICAL(&s_stateLock);
        s_connected = false;
        s_connHandle = BLE_HS_CONN_HANDLE_NONE;
        s_generation++;
        (void)bleWindowOnDisconnect(&s_window, platformMillis());
        advertising = bleWindowAdvertising(&s_window);
        taskEXIT_CRITICAL(&s_stateLock);

        s_subFfe1 = false;
        s_subNus2 = false;
        s_subNus3 = false;
        bleResetRings();
        if (advertising) {
            (void)bleStartAdvertising();
        }
        return 0;
    }

    case BLE_GAP_EVENT_ADV_COMPLETE: {
        bool advertising;

        taskENTER_CRITICAL(&s_stateLock);
        advertising = bleWindowAdvertising(&s_window) && !s_connected;
        taskEXIT_CRITICAL(&s_stateLock);
        ESP_LOGI(TAG, "adv complete: reason=0x%x restart=%d",
                 (unsigned)event->adv_complete.reason, advertising ? 1 : 0);
        if (advertising) {
            (void)bleStartAdvertising();
        }
        return 0;
    }

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "subscribe: attr=%u notify=%u indicate=%u",
                 (unsigned)event->subscribe.attr_handle,
                 (unsigned)event->subscribe.cur_notify,
                 (unsigned)event->subscribe.cur_indicate);
        if (event->subscribe.attr_handle == s_ffe1Handle) {
            s_subFfe1 = event->subscribe.cur_notify != 0;
        } else if (event->subscribe.attr_handle == s_nus2Handle) {
            s_subNus2 = event->subscribe.cur_notify != 0;
        } else if (event->subscribe.attr_handle == s_nus3Handle) {
            s_subNus3 = event->subscribe.cur_notify != 0;
        } else if (event->subscribe.attr_handle == s_abf2Handle) {
            s_subAbf2 = event->subscribe.cur_notify != 0;
            if (s_subAbf2) {
                static const uint8_t kick[] = {0x24, 0x4d, 0x3c, 0x00, 0x02, 0x02};
                (void)bleRingWriteAll(&s_rxRing, kick, sizeof(kick), 0);
            }
        } else if (event->subscribe.attr_handle == s_sb1k2Handle) {
            s_subSb1k2 = event->subscribe.cur_notify != 0;
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "mtu: handle=%u mtu=%u",
                 (unsigned)event->mtu.conn_handle,
                 (unsigned)event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

static void bleOnReset(int reason)
{
    ESP_LOGW(TAG, "host reset: %d", reason);
    s_ready = false;
}

static void bleOnSync(void)
{
    int rc;
    bool advertising;

    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ensure_addr failed: %d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_ownAddrType);
    if (rc != 0) {
        ESP_LOGE(TAG, "infer_auto failed: %d", rc);
        return;
    }
    s_ready = true;
    taskENTER_CRITICAL(&s_stateLock);
    advertising = bleWindowAdvertising(&s_window);
    taskEXIT_CRITICAL(&s_stateLock);
    {
        int advRc = advertising ? bleStartAdvertising() : -1;

        ESP_LOGI(TAG, "sync: own_addr_type=%u adv_start_rc=%d",
                 (unsigned)s_ownAddrType, advRc);
    }
}

static void bleGattRegisterCb(struct ble_gatt_register_ctxt *ctxt, void *arg)
{
    char buf[BLE_UUID_STR_LEN];

    (void)arg;
    switch (ctxt->op) {
    case BLE_GATT_REGISTER_OP_SVC:
        ESP_LOGI(TAG, "svc %s", ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf));
        break;
    case BLE_GATT_REGISTER_OP_CHR:
        ESP_LOGI(TAG, "chr %s", ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf));
        break;
    case BLE_GATT_REGISTER_OP_DSC:
        ESP_LOGI(TAG, "dsc %s", ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf));
        break;
    default:
        break;
    }
}

static void bleHostTask(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

bool halBleInit(const char *advertisingName)
{
    esp_err_t err;
    int rc;

    if (s_initialised) {
        return s_ready;
    }

    /* Keep the BLE stack off the USB console during normal operation; only
     * errors are emitted.  The per-event INFO logs otherwise flood the console
     * while a central is connected. */
    esp_log_level_set("hal_ble", ESP_LOG_ERROR);
    esp_log_level_set("NimBLE", ESP_LOG_ERROR);
    esp_log_level_set("BLE_INIT", ESP_LOG_ERROR);

    s_rxRing.storage = s_rxStorage;
    s_rxRing.capacity = HAL_BLE_RX_RING_SIZE;
    s_rxRing.mask = HAL_BLE_RX_RING_SIZE - 1u;
    s_txRing.storage = s_txStorage;
    s_txRing.capacity = HAL_BLE_TX_RING_SIZE;
    s_txRing.mask = HAL_BLE_TX_RING_SIZE - 1u;
    s_rxRing.lock = xSemaphoreCreateMutex();
    s_txRing.lock = xSemaphoreCreateMutex();
    if (s_rxRing.lock == NULL || s_txRing.lock == NULL) {
        ESP_LOGE(TAG, "ring lock allocation failed");
        return false;
    }

    if (advertisingName == NULL || advertisingName[0] == '\0') {
        advertisingName = "FC";
    }
    strncpy(s_advertisingName, advertisingName, sizeof(s_advertisingName) - 1u);
    s_advertisingName[sizeof(s_advertisingName) - 1u] = '\0';

    err = nvs_flash_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %d (not erasing FC storage)", (int)err);
        return false;
    }

    err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %d", (int)err);
        return false;
    }
    (void)esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_P9);
    (void)esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9);

    ble_hs_cfg.reset_cb = bleOnReset;
    ble_hs_cfg.sync_cb = bleOnSync;
    ble_hs_cfg.gatts_register_cb = bleGattRegisterCb;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 0;
    ble_hs_cfg.sm_sc = 0;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(s_gattServices);
    if (rc != 0) {
        ESP_LOGE(TAG, "gatts count failed: %d", rc);
        return false;
    }
    rc = ble_gatts_add_svcs(s_gattServices);
    if (rc != 0) {
        ESP_LOGE(TAG, "gatts add failed: %d", rc);
        return false;
    }
    ESP_LOGI(TAG, "GATT services added (FFE0+NUS), ready=%d",
             s_ready ? 1 : 0);
    rc = ble_svc_gap_device_name_set(s_advertisingName);
    if (rc != 0) {
        ESP_LOGE(TAG, "device name failed: %d", rc);
        return false;
    }

    /* IDF bleprph reference: initialise the NVS-backed bond store before the
     * host starts, otherwise connection security/store lookups fail. */
    ble_store_config_init();

    bleWindowInit(&s_window, platformMillis());
    ble_npl_event_init(&s_txEvent, bleTxEventCb, NULL);
    s_initialised = true;
    nimble_port_freertos_init(bleHostTask);

    ESP_LOGI(TAG, "advertising as '%s'", s_advertisingName);
    return true;
}

void halBlePoll(uint32_t nowMs)
{
    bleWindowAction_t action;
    uint32_t deadlineMs = 0;

    if (!s_initialised) {
        return;
    }
    taskENTER_CRITICAL(&s_stateLock);
    action = bleWindowPoll(&s_window, nowMs);
    deadlineMs = s_window.deadlineMs;
    taskEXIT_CRITICAL(&s_stateLock);

    if (action == BLE_WINDOW_STOP_ADV) {
        ESP_LOGI(TAG, "window closed: now=%u deadline=%u",
                 (unsigned)nowMs, (unsigned)deadlineMs);
        if (ble_gap_adv_active()) {
            (void)ble_gap_adv_stop();
        }
    }
}

bool halBleGetStatus(hal_ble_status_t *out)
{
    bool advertising;

    if (out == NULL || !s_initialised) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    taskENTER_CRITICAL(&s_stateLock);
    advertising = bleWindowAdvertising(&s_window);
    out->window_deadline_ms = s_window.deadlineMs;
    taskEXIT_CRITICAL(&s_stateLock);

    out->ready = s_ready;
    out->connected = s_connected;
    out->advertising = advertising;
    out->adv_active = ble_gap_adv_active() != 0;
    out->generation = s_generation;
    out->tx_drop_bytes = s_txDropBytes;
    out->rx_drop_bytes = s_rxDropBytes;
    return true;
}

bool halBleSetAdvertising(bool enable)
{
    if (!s_initialised || !s_ready) {
        return false;
    }
    if (enable) {
        taskENTER_CRITICAL(&s_stateLock);
        if (s_connected) {
            taskEXIT_CRITICAL(&s_stateLock);
            return false;
        }
        bleWindowInit(&s_window, platformMillis());
        taskEXIT_CRITICAL(&s_stateLock);
        {
            int rc = bleStartAdvertising();

            return rc == 0 || rc == BLE_HS_EALREADY;
        }
    }

    taskENTER_CRITICAL(&s_stateLock);
    s_window.advertising = false;
    taskEXIT_CRITICAL(&s_stateLock);
    if (ble_gap_adv_active()) {
        (void)ble_gap_adv_stop();
    }
    return true;
}

bool halBleIsReady(void)
{
    return s_initialised && s_ready;
}

bool halBleIsConnected(void)
{
    return s_connected;
}

bool halBleIsAdvertising(void)
{
    bool advertising;

    taskENTER_CRITICAL(&s_stateLock);
    advertising = bleWindowAdvertising(&s_window);
    taskEXIT_CRITICAL(&s_stateLock);
    return advertising && s_ready && ble_gap_adv_active();
}

int halBleRead(uint8_t *buf, int maxLen, int timeoutMs)
{
    size_t len;

    if (!s_initialised || buf == NULL || maxLen <= 0) {
        return 0;
    }
    len = bleRingRead(&s_rxRing, buf, (size_t)maxLen, 0);
    if (len > 0 || timeoutMs <= 0) {
        return (int)len;
    }
    {
        TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeoutMs);

        while ((int32_t)(xTaskGetTickCount() - deadline) < 0) {
            vTaskDelay(1);
            len = bleRingRead(&s_rxRing, buf, (size_t)maxLen, 0);
            if (len > 0) {
                return (int)len;
            }
        }
    }
    return 0;
}

int halBleWrite(const uint8_t *data, int len)
{
    if (!s_initialised || data == NULL || len <= 0) {
        return 0;
    }
    if (!bleRingWriteAll(&s_txRing, data, (size_t)len, pdMS_TO_TICKS(10))) {
        s_txDropBytes += (uint32_t)len;
        return 0;
    }
    bleScheduleTx();
    return len;
}

int halBleTryWrite(const uint8_t *data, int len)
{
    if (!s_initialised || data == NULL || len <= 0) {
        return 0;
    }
    if (!bleRingWriteAll(&s_txRing, data, (size_t)len, 0)) {
        s_txDropBytes += (uint32_t)len;
        return 0;
    }
    bleScheduleTx();
    return len;
}

bool halBleWaitTxDone(uint32_t timeoutMs)
{
    TickType_t start;

    if (!s_initialised) {
        return false;
    }
    start = xTaskGetTickCount();
    for (;;) {
        if (bleRingUsed(&s_txRing) == 0 && !ble_npl_event_is_queued(&s_txEvent)) {
            return true;
        }
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeoutMs)) {
            return false;
        }
        vTaskDelay(1);
    }
}

uint32_t halBleConnectionGeneration(void)
{
    return s_generation;
}

#endif /* CONFIG_BT_ENABLED */
