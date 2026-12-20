#include "RM_Motor.hpp"

#include <cmath>
#include <cstring>
#include <algorithm>

// 大疆 RoboMaster 电机（经典 CAN 1 Mbps）
//
// 反馈帧格式（8 字节，大端）：
//   [0:1] 编码器值 0~8191
//   [2:3] 转速 rpm（int16）
//   [4:5] 实际电流/电压原始值（int16）
//   [6]   温度 ℃
//   [7]   保留
//
// 控制帧格式（8 字节，大端，四个 int16）：
//   M3508/M2006 电流控制：ID 1~4 -> CAN ID 0x200；ID 5~8 -> CAN ID 0x1FF
//   GM6020 电压控制    ：ID 1~4 -> CAN ID 0x1FF；ID 5~7 -> CAN ID 0x2FF

namespace
{
constexpr float kTwoPi = 2.0f * PI;

inline int16_t clamp_i16(int value, int limit)
{
    if (value > limit) value = limit;
    if (value < -limit) value = -limit;
    return static_cast<int16_t>(value);
}

inline int rm_cmd_limit(RM_MotorType type)
{
    switch (type)
    {
        case RM_M3508:  return static_cast<int>(RM_M3508_CMD_MAX);
        case RM_M2006:  return static_cast<int>(RM_M2006_CMD_MAX);
        case RM_GM6020: return static_cast<int>(RM_GM6020_CMD_MAX);
        default:        return static_cast<int>(RM_M3508_CMD_MAX);
    }
}
} // namespace

RM_Status MOTOR_RM::RM_SetRaw(int16_t _raw)
{
    const int limit = rm_cmd_limit(TYPE);
    cmd_raw = clamp_i16(_raw, limit);

    switch (TYPE)
    {
        case RM_M3508:
            cmd = static_cast<float>(cmd_raw) * RM_M3508_CURRENT_MAX / RM_M3508_CMD_MAX;
            break;
        case RM_M2006:
            cmd = static_cast<float>(cmd_raw) * RM_M2006_CURRENT_MAX / RM_M2006_CMD_MAX;
            break;
        case RM_GM6020:
            cmd = static_cast<float>(cmd_raw) * RM_GM6020_VOLTAGE_MAX / RM_GM6020_CMD_MAX;
            break;
    }
    return RM_OK;
}

RM_Status MOTOR_RM::RM_SetCurrent(float _current_a)
{
    float max_a;
    float max_raw;
    switch (TYPE)
    {
        case RM_M3508:
            max_a = RM_M3508_CURRENT_MAX;
            max_raw = RM_M3508_CMD_MAX;
            break;
        case RM_M2006:
            max_a = RM_M2006_CURRENT_MAX;
            max_raw = RM_M2006_CMD_MAX;
            break;
        default:
            // GM6020 不支持电流控制
            return RM_ERROR;
    }

    if (!std::isfinite(_current_a))
        return RM_ERROR;
    _current_a = std::max(-max_a, std::min(max_a, _current_a));

    const int raw = static_cast<int>(std::lroundf(_current_a * max_raw / max_a));
    cmd_raw = static_cast<int16_t>(raw);
    cmd = _current_a;
    return RM_OK;
}

RM_Status MOTOR_RM::RM_SetVoltage(float _voltage_v)
{
    if (TYPE != RM_GM6020)
        return RM_ERROR;
    if (!std::isfinite(_voltage_v))
        return RM_ERROR;

    _voltage_v = std::max(-RM_GM6020_VOLTAGE_MAX,
                          std::min(RM_GM6020_VOLTAGE_MAX, _voltage_v));

    const int raw = static_cast<int>(
        std::lroundf(_voltage_v * RM_GM6020_CMD_MAX / RM_GM6020_VOLTAGE_MAX));
    cmd_raw = static_cast<int16_t>(raw);
    cmd = _voltage_v;
    return RM_OK;
}

// 解包 rx_frame 里最近一帧
RM_Status MOTOR_RM::RM_update(void)
{
    if (rx_frame.len < 8 || (rx_frame.can_id & CAN_EFF_MASK) != RX_ID)
        return RM_ERROR;

    const uint8_t *d = rx_frame.data;

    ecd        = static_cast<uint16_t>((static_cast<uint16_t>(d[0]) << 8) | d[1]);
    angle      = static_cast<float>(ecd) * kTwoPi / RM_ECD_PER_REV;
    speed_rpm  = static_cast<int16_t>((static_cast<uint16_t>(d[2]) << 8) | d[3]);
    speed_rad_s = static_cast<float>(speed_rpm) * kTwoPi / 60.0f;
    current_raw = static_cast<int16_t>((static_cast<uint16_t>(d[4]) << 8) | d[5]);
    temperature = d[6];

    switch (TYPE)
    {
        case RM_M3508:
            current_a = static_cast<float>(current_raw) * RM_M3508_CURRENT_MAX / RM_M3508_CMD_MAX;
            torque    = current_a * RM_M3508_TORQUE_PER_A;
            break;
        case RM_M2006:
            current_a = static_cast<float>(current_raw) * RM_M2006_CURRENT_MAX / RM_M2006_CMD_MAX;
            torque    = current_a * RM_M2006_TORQUE_PER_A;
            break;
        case RM_GM6020:
            current_a = static_cast<float>(current_raw) * RM_GM6020_CURRENT_MAX / RM_M3508_CMD_MAX;
            torque    = 0.0f;
            break;
    }

    online = true;
    rx_cnt++;
    return RM_OK;
}

// 回调里直接拿到一帧时用这个重载：校验 ID/长度，存帧，喂狗，再解包
RM_Status MOTOR_RM::RM_update(const can_frame &frame)
{
    if ((frame.can_id & CAN_EFF_MASK) != RX_ID || frame.len < 8)
        return RM_ERROR;

    rx_frame = frame;
    run_dog();
    return RM_update();
}

void MOTOR_RM::run_dog(void)
{
    watch_dog_cnt = 0;
    online = true;
}

RM_Status MOTOR_RM::watch_dog(void)
{
    if (watch_dog_timeout == 0)
        return RM_OK;   // 看门狗关闭

    if (watch_dog_cnt < watch_dog_timeout)
        watch_dog_cnt++;

    if (watch_dog_cnt >= watch_dog_timeout)
    {
        online = false;
        return RM_ERROR;
    }
    return RM_OK;
}

can_frame MOTOR_RM::RM_PackFrame(uint16_t tx_id, const int16_t raw[4])
{
    can_frame frame = {};
    frame.can_id = tx_id;
    frame.len = 8;
    for (int i = 0; i < 4; ++i)
    {
        const uint16_t v = static_cast<uint16_t>(raw[i]);
        frame.data[2 * i + 0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
        frame.data[2 * i + 1] = static_cast<uint8_t>(v & 0xFFu);
    }
    return frame;
}

RM_Status MOTOR_RM::RM_SendFrame(MotorsSocketCAN *bus, uint16_t tx_id,
                                 const int16_t raw[4])
{
    if (bus == nullptr)
        return RM_ERROR;
    const can_frame frame = RM_PackFrame(tx_id, raw);
    return (bus->tx_send_now(frame) < 0) ? RM_ERROR : RM_OK;
}

RM_Status MOTOR_RM::RM_SendAll(MotorsSocketCAN *bus, MOTOR_RM **motors, int count)
{
    if (bus == nullptr || motors == nullptr || count <= 0)
        return RM_ERROR;

    // 三个发帧 ID：0x1FF / 0x200 / 0x2FF；每帧最多四路
    uint16_t sent_ids[3] = {0, 0, 0};
    int sent_num = 0;
    RM_Status ret = RM_OK;

    for (int i = 0; i < count; ++i)
    {
        MOTOR_RM *m = motors[i];
        if (m == nullptr)
            continue;

        bool already_sent = false;
        for (int g = 0; g < sent_num; ++g)
        {
            if (sent_ids[g] == m->TX_ID)
            {
                already_sent = true;
                break;
            }
        }
        if (already_sent || sent_num >= 3)
            continue;

        sent_ids[sent_num++] = m->TX_ID;

        int16_t raw[4] = {0, 0, 0, 0};
        for (int j = 0; j < count; ++j)
        {
            MOTOR_RM *p = motors[j];
            if (p == nullptr || p->TX_ID != m->TX_ID)
                continue;
            if (p->TX_SLOT < 4)
                raw[p->TX_SLOT] = p->cmd_raw;
        }

        const can_frame frame = RM_PackFrame(m->TX_ID, raw);
        const RM_Status st = (bus->tx_send_now(frame) < 0) ? RM_ERROR : RM_OK;

        for (int j = 0; j < count; ++j)
        {
            MOTOR_RM *p = motors[j];
            if (p == nullptr || p->TX_ID != m->TX_ID)
                continue;
            p->motor_send_state = st;
            if (st != RM_OK)
                p->motor_send_error_cnt++;
        }
        if (st != RM_OK)
            ret = RM_ERROR;
    }
    return ret;
}

RM_Status MOTOR_RM::RM_SendAll(MotorsSocketCAN *bus,
                               const std::vector<MOTOR_RM *> &motors)
{
    if (motors.empty())
        return RM_ERROR;
    std::vector<MOTOR_RM *> list(motors.begin(), motors.end());
    return RM_SendAll(bus, list.data(), static_cast<int>(list.size()));
}

// 一条总线只有一个接收回调，收到帧后按 RX_ID 分发给各电机解包
void MOTOR_RM::attach(MotorsSocketCAN *bus, MOTOR_RM **motors, int count)
{
    if (bus == nullptr || motors == nullptr || count <= 0)
        return;

    std::vector<MOTOR_RM *> list;
    list.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i)
        list.push_back(motors[i]);

    bus->add_can_callback([list](const can_frame &frame)
    {
        const uint16_t id = static_cast<uint16_t>(frame.can_id & CAN_EFF_MASK);
        for (MOTOR_RM *m : list)
        {
            if (m != nullptr && id == m->RX_ID)
                m->RM_update(frame);
        }
    });
}

void MOTOR_RM::attach(MotorsSocketCAN *bus, const std::vector<MOTOR_RM *> &motors)
{
    if (motors.empty())
        return;
    std::vector<MOTOR_RM *> list(motors.begin(), motors.end());
    attach(bus, list.data(), static_cast<int>(list.size()));
}
