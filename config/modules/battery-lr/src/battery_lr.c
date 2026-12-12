/*
 * Report the left and right halves' battery levels as two separate Battery
 * Services, labelled "left" / "right" through their Characteristic
 * Presentation Format descriptors, so macOS can show "L xx% R yy%".
 *
 * Runs on the central (left) half. The right half's level comes from ZMK's
 * peripheral battery fetching (CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING).
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/logging/log.h>

#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/workqueue.h>
#include <zmk/events/battery_state_changed.h>

LOG_MODULE_REGISTER(battery_lr, CONFIG_ZMK_LOG_LEVEL);

/* Bluetooth SIG Assigned Numbers, GATT namespace descriptions. */
#define CPF_DESC_LEFT 0x010D
#define CPF_DESC_RIGHT 0x010E

static uint8_t right_level;

static ssize_t read_left(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
                         uint16_t len, uint16_t offset) {
    uint8_t level = zmk_battery_state_of_charge();
    return bt_gatt_attr_read(conn, attr, buf, len, offset, &level, sizeof(level));
}

static ssize_t read_right(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf,
                          uint16_t len, uint16_t offset) {
    uint8_t level = right_level;
    return bt_gatt_attr_read(conn, attr, buf, len, offset, &level, sizeof(level));
}

static void ccc_changed(const struct bt_gatt_attr *attr, uint16_t value) {
    LOG_INF("Battery notifications %s", value == BT_GATT_CCC_NOTIFY ? "enabled" : "disabled");
}

static const struct bt_gatt_cpf left_cpf = {
    .format = 0x04, /* uint8 */
    .exponent = 0,
    .unit = 0x27AD,     /* percentage */
    .name_space = 0x01, /* Bluetooth SIG */
    .description = CPF_DESC_LEFT,
};

static const struct bt_gatt_cpf right_cpf = {
    .format = 0x04,
    .exponent = 0,
    .unit = 0x27AD,
    .name_space = 0x01,
    .description = CPF_DESC_RIGHT,
};

/*
 * GATT services are laid out in the order of their (sorted) names, so
 * bas_left comes before bas_right.
 */
BT_GATT_SERVICE_DEFINE(bas_left, BT_GATT_PRIMARY_SERVICE(BT_UUID_BAS),
                       BT_GATT_CHARACTERISTIC(BT_UUID_BAS_BATTERY_LEVEL,
                                              BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                                              BT_GATT_PERM_READ, read_left, NULL, NULL),
                       BT_GATT_CCC(ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
                       BT_GATT_CPF(&left_cpf), );

BT_GATT_SERVICE_DEFINE(bas_right, BT_GATT_PRIMARY_SERVICE(BT_UUID_BAS),
                       BT_GATT_CHARACTERISTIC(BT_UUID_BAS_BATTERY_LEVEL,
                                              BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                                              BT_GATT_PERM_READ, read_right, NULL, NULL),
                       BT_GATT_CCC(ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
                       BT_GATT_CPF(&right_cpf), );

/* attrs[0] is the service declaration, attrs[1] the characteristic declaration
 * whose value attribute bt_gatt_notify() resolves. */
#define LEVEL_ATTR_IDX 1

static void notify(const struct bt_gatt_attr *attr, uint8_t level) {
    int rc = bt_gatt_notify(NULL, attr, &level, sizeof(level));
    if (rc < 0 && rc != -ENOTCONN) {
        LOG_WRN("Failed to notify battery level (err %d)", rc);
    }
}

/*
 * bt_gatt_notify() can block indefinitely waiting for a free ACL TX buffer
 * while the host link is backed up. The right half's level arrives on the
 * system work queue, which also processes key scans from both halves, so
 * notifying from there could stall the whole keyboard. Do every notify from
 * ZMK's low-priority work queue instead; the listener only records the level.
 */
#define PENDING_LEFT BIT(0)
#define PENDING_RIGHT BIT(1)

static atomic_t pending;
static atomic_t left_level;

static void notify_work_handler(struct k_work *work) {
    atomic_val_t todo = atomic_clear(&pending);

    if (todo & PENDING_LEFT) {
        notify(&bas_left.attrs[LEVEL_ATTR_IDX], (uint8_t)atomic_get(&left_level));
    }
    if (todo & PENDING_RIGHT) {
        notify(&bas_right.attrs[LEVEL_ATTR_IDX], right_level);
    }
}

static K_WORK_DEFINE(notify_work, notify_work_handler);

static void schedule_notify(atomic_val_t which) {
    atomic_or(&pending, which);
    k_work_submit_to_queue(zmk_workqueue_lowprio_work_q(), &notify_work);
}

static int battery_lr_listener(const zmk_event_t *eh) {
    const struct zmk_battery_state_changed *local = as_zmk_battery_state_changed(eh);
    if (local) {
        LOG_DBG("Left battery %u%%", local->state_of_charge);
        atomic_set(&left_level, local->state_of_charge);
        schedule_notify(PENDING_LEFT);
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_peripheral_battery_state_changed *periph =
        as_zmk_peripheral_battery_state_changed(eh);
    if (periph && periph->source == 0) { /* the Adv360 has one peripheral: the right half */
        LOG_DBG("Right battery %u%%", periph->state_of_charge);
        right_level = periph->state_of_charge;
        schedule_notify(PENDING_RIGHT);
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(battery_lr, battery_lr_listener);
ZMK_SUBSCRIPTION(battery_lr, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(battery_lr, zmk_peripheral_battery_state_changed);
