#ifndef __RM_MOTOR_HPP__
#define __RM_MOTOR_HPP__

#include "protocol/can.hpp"

#ifndef PI
#define PI 3.1415926f
#endif

#include <cstdint>
#include <vector>

// 与达妙 DM_Status 保持同样的写法：Linux 下没有 HAL_StatusTypeDef。
typedef enum
{
    RM_OK = 0x00U,
    RM_ERROR = 0x01U,
    RM_BUSY = 0x02U,
    RM_TIMEOUT = 0x03U
} RM_Status;

// 大疆 RoboMaster 电机/电调类型
typedef enum
{
    RM_M3508 = 0x00,   ///< M3508 + C620：电流控制，-16384~16384 对应 ±20 A
    RM_M2006 = 0x01,   ///< M2006 + C610：电流控制，-10000~10000 对应 ±10 A
    RM_GM6020 = 0x02   ///< GM6020：电压控制，-25000~25000 对应 ±24 V
} RM_MotorType;

// 协议固定量程
constexpr float RM_ECD_PER_REV        = 8192.0f;    // 编码器一圈计数
constexpr float RM_M3508_CMD_MAX      = 16384.0f;   // 电流控制满量程
constexpr float RM_M3508_CURRENT_MAX  = 20.0f;      // A
constexpr float RM_M3508_TORQUE_PER_A = 0.3f;       // N·m/A（输出轴）
constexpr float RM_M2006_CMD_MAX      = 10000.0f;   // 电流控制满量程
constexpr float RM_M2006_CURRENT_MAX  = 10.0f;      // A
constexpr float RM_M2006_TORQUE_PER_A = 0.18f;      // N·m/A（输出轴）
constexpr float RM_GM6020_CMD_MAX     = 25000.0f;   // 电压控制满量程
constexpr float RM_GM6020_VOLTAGE_MAX = 24.0f;      // V
// GM6020 反馈电流换算：手册/固件版本若不同，改这一个常量即可
constexpr float RM_GM6020_CURRENT_MAX = 20.0f;      // A（反馈满量程，待按手册确认）

namespace rm_detail
{
// 反馈 CAN ID：
//   M3508/M2006：0x200 + 电调 ID(1~8)
//   GM6020     ：0x204 + 电机 ID(1~7)
inline uint16_t calc_rx_id(RM_MotorType type, uint8_t id)
{
    return static_cast<uint16_t>((type == RM_GM6020 ? 0x204u : 0x200u) + id);
}

// 控制帧 CAN ID：
//   M3508/M2006：ID 1~4 -> 0x200；ID 5~8 -> 0x1FF
//   GM6020     ：ID 1~4 -> 0x1FF；ID 5~7 -> 0x2FF
inline uint16_t calc_tx_id(RM_MotorType type, uint8_t id)
{
    if (type == RM_GM6020)
        return (id <= 4u) ? 0x1FFu : 0x2FFu;
    return (id <= 4u) ? 0x200u : 0x1FFu;
}

// 8 字节控制帧里四个 int16 槽位的下标 0~3
inline uint8_t calc_tx_slot(uint8_t id)
{
    return static_cast<uint8_t>((id - 1u) & 0x03u);
}
} // namespace rm_detail

class MOTOR_RM
{
public:
    const uint8_t MOTOR_ID;       // 电机/电调 ID：M3508/M2006=1~8，GM6020=1~7
    const uint16_t RX_ID;         // 反馈帧 ID
    const uint16_t TX_ID;         // 控制帧 ID（同组四台共用）
    const uint8_t TX_SLOT;        // 在控制帧中的槽位 0~3
    const RM_MotorType TYPE;
    MotorsSocketCAN *can_rev;     // 经典 CAN（1 Mbps）接口

    // 最近一帧反馈
    bool    online      = false;  // 收到有效反馈且看门狗未超时
    uint16_t ecd        = 0;      // 原始编码器值 0~8191
    float   angle       = 0.0f;   // 编码器角 rad [0, 2π)
    int16_t speed_rpm   = 0;      // 反馈转速 rpm（协议原值）
    float   speed_rad_s = 0.0f;   // rpm -> rad/s
    int16_t current_raw = 0;      // 反馈第 4~5 字节原始值（电流/电压）
    float   current_a   = 0.0f;   // 换算后的电流 A（M3508/M2006；GM6020 见常量）
    float   torque      = 0.0f;   // 估算输出力矩 N·m（M3508/M2006）
    uint8_t temperature = 0;      // MOS/电机温度 ℃

    can_frame rx_frame = {};      // 最近一帧反馈
    uint32_t  rx_cnt = 0;         // 有效反馈帧计数

    // 控制量缓存：RM_SetCurrent/RM_SetVoltage/RM_SetRaw 写入，RM_SendAll 统一打包发送
    int16_t  cmd_raw = 0;         // 发送帧里的原始控制值
    float    cmd     = 0.0f;      // 物理控制量：电流 A 或电压 V

    uint32_t motor_send_error_cnt = 0;
    RM_Status motor_send_state = RM_TIMEOUT;

    // 软件看门狗：watch_dog() 每次 +1，run_dog() 清零；
    // 连续 watch_dog_timeout 次未收到反馈则 online=false（0 = 关闭）。
    uint32_t watch_dog_cnt = 0;
    uint32_t watch_dog_timeout = 5;

    // ---- 控制量设置（只缓存，不直接发帧）----
    RM_Status RM_SetCurrent(float _current_a);  // 仅 M3508/M2006
    RM_Status RM_SetVoltage(float _voltage_v);  // 仅 GM6020
    RM_Status RM_SetRaw(int16_t _raw);          // 原始控制值（自动按型号限幅）

    // ---- 反馈解包 ----
    RM_Status RM_update(void);                  // 解包 rx_frame
    RM_Status RM_update(const can_frame &frame); // 回调里直接解包一帧
    RM_Status watch_dog(void);
    void      run_dog(void);

    // ---- 总线注册 / 发送 ----
    // 一条总线只有一个接收回调，同一根总线上的电机一次性交给 attach()。
    static void attach(MotorsSocketCAN *bus, MOTOR_RM **motors, int count);
    static void attach(MotorsSocketCAN *bus, const std::vector<MOTOR_RM *> &motors);

    // 把四个 int16 打成 8 字节经典 CAN 帧（大端）
    static can_frame RM_PackFrame(uint16_t tx_id, const int16_t raw[4]);

    // 发送一帧原始四路控制值
    static RM_Status RM_SendFrame(MotorsSocketCAN *bus, uint16_t tx_id,
                                  const int16_t raw[4]);

    // 按 TX_ID 自动分组，每组只发一帧（ID 1~4 / 5~8 共用一帧）
    static RM_Status RM_SendAll(MotorsSocketCAN *bus, MOTOR_RM **motors, int count);
    static RM_Status RM_SendAll(MotorsSocketCAN *bus,
                                const std::vector<MOTOR_RM *> &motors);

    MOTOR_RM(uint8_t motor_id, MotorsSocketCAN *CAN_rev,
             RM_MotorType type = RM_M3508)
        : MOTOR_ID(motor_id),
          RX_ID(rm_detail::calc_rx_id(type, motor_id)),
          TX_ID(rm_detail::calc_tx_id(type, motor_id)),
          TX_SLOT(rm_detail::calc_tx_slot(motor_id)),
          TYPE(type),
          can_rev(CAN_rev)
    {
        rx_frame.can_id = 0xFFFF;   // 还没收到反馈时 RM_update() 返回 RM_ERROR
    }
};

#endif
