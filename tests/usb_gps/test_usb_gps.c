#include "USB_GPS.h"
#include "usbd_cdc_if.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static USBD_CDC_HandleTypeDef cdc;
USBD_HandleTypeDef hUsbDeviceHS = { &cdc, USBD_STATE_CONFIGURED };
static uint8_t usb_buffer[64], sent[40];
static uint16_t sent_length;
static USBCallback receive_callback;
static uint32_t irq_mask;

uint8_t *CDCInitRxbufferNcallback(USBCallback tx, USBCallback rx)
{ (void)tx; receive_callback = rx; return usb_buffer; }
uint8_t CDC_Transmit_HS(uint8_t *buffer, uint16_t length)
{ memcpy(sent, buffer, length); sent_length = length; cdc.TxState = 1; return USBD_OK; }
uint32_t HAL_GetTick(void) { return 123; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t state) { irq_mask = state; }

static void checksum(uint8_t *frame, size_t length)
{ frame[length - 1] = USB_GPS_CalculateChecksum(frame, (uint16_t)(length - 1)); }

/* Independent byte vectors verify the agreed high-to-low field order. */
static void test_bitfield_layout(void)
{
    USB_GPS_Ctrl_s ctrl;
    uint8_t gimbal[17] = {0x55, 0x10};
    uint8_t chassis[16] = {0x55, 0x11};
    uint8_t match[6] = {0x55, 0x12, 0, 0x34, 0x12};
    for (unsigned raw = 0; raw < 256; ++raw) {
        gimbal[2] = chassis[2] = match[2] = (uint8_t)raw;
        checksum(gimbal, sizeof(gimbal));
        checksum(chassis, sizeof(chassis));
        checksum(match, sizeof(match));
        USB_GPS_Receive(gimbal, sizeof(gimbal));
        USB_GPS_Receive(chassis, sizeof(chassis));
        USB_GPS_Receive(match, sizeof(match));
        USB_GPS_Task();
        USB_GPS_GetCtrlData(&ctrl, 1);
        assert(ctrl.gimbal_cmd.shoot_mode == (raw >> 7));
        assert(ctrl.gimbal_cmd.bull_freq == ((raw >> 2) & 31));
        assert(ctrl.gimbal_cmd.gimbal_mode == ((raw >> 1) & 1));
        assert(ctrl.gimbal_cmd.big_yaw_mode == (raw & 1));
        assert(ctrl.chassis_cmd.chassis_mode == (raw >> 6));
        assert(ctrl.chassis_cmd.robot_pose == ((raw >> 4) & 3));
        assert(ctrl.game_ite_id == 1);
        assert(ctrl.game_its_cmd.is_buy_pill == (raw >> 7));
        assert(ctrl.game_its_cmd.buy_pill == 0x1234);

        USB_GPS_Send_61_NonRealTime_s status = {0};
        status.gimbal_mode = raw >> 7;
        status.chassis_mode = (raw >> 5) & 3;
        status.sentinel_pose = (raw >> 3) & 3;
        status.is_hurt = (raw >> 2) & 1;
        status.reserved = raw & 3;
        cdc.TxState = 0;
        assert(USB_GPS_SendNonRealTime(&status) == USBD_OK);
        assert(sent[2] == (raw & 0xfc));
        assert(sent[8] == USB_GPS_CalculateChecksum(sent, 8));

        USB_GPS_Send_62_MatchStatus_s feedback = {0};
        feedback.game_progress = raw >> 7;
        feedback.shooter_locked = (raw >> 6) & 1;
        feedback.rfid_detected = (raw >> 5) & 1;
        feedback.rfid_type = (raw >> 2) & 7;
        feedback.out_of_battle = (raw >> 1) & 1;
        feedback.has_exchange_ammo = raw & 1;
        feedback.allow_ammo = 0x1234;
        cdc.TxState = 0;
        assert(USB_GPS_SendMatchStatus(&feedback) == USBD_OK);
        assert(sent_length == 8 && sent[1] == 0x62 && sent[2] == raw);
        assert(sent[4] == 0x34 && sent[5] == 0x12);
        assert(sent[7] == USB_GPS_CalculateChecksum(sent, 7));
    }
}

/* Fixed V4 wire vectors: independent of packed structs and checksum helper. */
static void test_v4_wire_frames(void)
{
    /* 0x11: spin/defend, angle=1, vx=-2, vy=3.5; checksum is byte 15. */
    const uint8_t chassis[] = {
        0x55, 0x11, 0x60,
        0x00, 0x00, 0x80, 0x3f,
        0x00, 0x00, 0x00, 0xc0,
        0x00, 0x00, 0x60, 0x40, 0xe5
    };
    USB_GPS_Ctrl_s ctrl;
    USB_GPS_Init();
    USB_GPS_Receive(chassis, 15);
    USB_GPS_Task();
    USB_GPS_GetCtrlData(&ctrl, 0);
    assert(ctrl.chassis_id == 0);
    USB_GPS_Receive(chassis + 15, 1);
    USB_GPS_Task();
    USB_GPS_GetCtrlData(&ctrl, 1);
    assert(ctrl.chassis_id == 1);
    assert(ctrl.chassis_cmd.chassis_mode == USB_GPS_CHASSIS_SPIN);
    assert(ctrl.chassis_cmd.robot_pose == USB_GPS_POSE_DEFEND);
    assert(ctrl.chassis_cmd.follow_gimbal_angle == 1.0f);
    assert(ctrl.chassis_cmd.vx == -2.0f && ctrl.chassis_cmd.vy == 3.5f);

    /* 0x60: all nine float32 fields, in document order without a height byte. */
    const uint8_t expected[] = {
        0x55, 0x60,
        0x00, 0x00, 0x80, 0x3f,
        0x00, 0x00, 0x00, 0xc0,
        0x00, 0x00, 0x60, 0x40,
        0x00, 0x00, 0x80, 0xc0,
        0x00, 0x00, 0xa0, 0x40,
        0x00, 0x00, 0xc0, 0xc0,
        0x00, 0x00, 0xe0, 0x40,
        0x00, 0x00, 0x00, 0xc1,
        0x00, 0x00, 0x10, 0x41, 0xa6
    };
    USB_GPS_Send_60_RealTime_s realtime = {0};
    realtime.pitch = 1.0f;
    realtime.small_yaw = -2.0f;
    realtime.big_yaw = 3.5f;
    realtime.offset_angle = -4.0f;
    realtime.speed_x = 5.0f;
    realtime.speed_y = -6.0f;
    realtime.speed_w = 7.0f;
    realtime.accel_x = -8.0f;
    realtime.accel_y = 9.0f;
    cdc.TxState = 0;
    assert(USB_GPS_SendRealTime(&realtime) == USBD_OK);
    assert(sent_length == sizeof(expected));
    assert(memcmp(sent, expected, sizeof(expected)) == 0);
}

int main(void)
{
    USB_GPS_Ctrl_s ctrl;
    USB_GPS_Statistics_s stats;
    uint8_t gimbal[17] = {0x55, 0x10, 0x8f, 1};
    uint8_t chassis[16] = {0x55, 0x11, 0x60};
    float yaw = 1.25f, pitch = -0.5f, speed = 2.0f;
    memcpy(gimbal + 4, &yaw, 4); memcpy(gimbal + 8, &pitch, 4);
    memcpy(gimbal + 12, &speed, 4); checksum(gimbal, sizeof(gimbal));
    memcpy(chassis + 3, &yaw, 4); checksum(chassis, sizeof(chassis));
    USB_GPS_Init();
    assert(receive_callback != NULL);
    USB_GPS_Task();
    memcpy(usb_buffer, gimbal, 7); receive_callback(7); USB_GPS_Task();
    USB_GPS_GetCtrlData(&ctrl, 0); assert(ctrl.gimbal_id == 0);
    memcpy(usb_buffer, gimbal + 7, 10); memcpy(usb_buffer + 10, chassis, sizeof(chassis));
    receive_callback(26); USB_GPS_Task();
    USB_GPS_GetCtrlData(&ctrl, 1);
    assert(ctrl.gimbal_id == 2 && ctrl.chassis_id == 1);
    assert(ctrl.gimbal_cmd.shoot_mode == 1 && ctrl.gimbal_cmd.bull_freq == 3);
    assert(ctrl.gimbal_cmd.gimbal_scan.small_yaw == yaw);
    assert(ctrl.gimbal_cmd.gimbal_scan.small_yaw_range == pitch);
    assert(ctrl.gimbal_cmd.big_yaw.yaw_angle == speed);
    assert(ctrl.chassis_cmd.robot_pose == 2 && ctrl.chassis_cmd.chassis_mode == 1);
    assert(ctrl.last_chassis_rx_ms == 123);
    USB_GPS_GetCtrlData(&ctrl, 0); assert(ctrl.gimbal_id == 0 && ctrl.chassis_id == 0);
    gimbal[16]++; USB_GPS_Receive(gimbal, sizeof(gimbal));
    USB_GPS_Receive(chassis, sizeof(chassis)); USB_GPS_Task();
    USB_GPS_GetStatistics(&stats); assert(stats.valid_frames == 3 && stats.checksum_errors == 1);
    USB_GPS_Send_61_NonRealTime_s status = {0};
    status.gimbal_mode = 1; status.chassis_mode = 2; status.sentinel_pose = 1;
    status.is_hurt = 1; status.reserved = 3; status.bullet_speed = speed;
    assert(USB_GPS_SendNonRealTime(&status) == USBD_OK);
    assert(sent_length == 9 && sent[0] == 0x55 && sent[1] == 0x61 && sent[2] == 0xcc);
    assert(sent[8] == USB_GPS_CalculateChecksum(sent, 8));
    assert(USB_GPS_SendNonRealTime(&status) == USBD_BUSY);
    cdc.TxState = 0;
    USB_GPS_Send_63_Radar_s radar = {0}; radar.data[5] = 0x0b;
    assert(USB_GPS_SendRadar(&radar) == USBD_OK);
    assert(sent_length == 9 && sent[1] == 0x63 && sent[7] == 0x0b);
    assert(sent[8] == USB_GPS_CalculateChecksum(sent, 8));
    test_bitfield_layout();
    test_v4_wire_frames();
    puts("USB GPS protocol tests passed");
    return 0;
}
