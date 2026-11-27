#include "DM_Motor.hpp"

//达妙电机

/*

tips:   这个达妙电机有时候重新烧录代码后的1s之内不能动电机，不然会死机，尽量不要频繁发送电机启动命令,该达妙电机的库可能存在问题需要解决，程序的写法尽量和官方的技术手册一样
使用DM4310的时候要在main函数设置电机原点然后启动电机，达妙电机会一直发送报文给我们
第一个数据是err，内容代表如下：

*/

#ifndef PI
#define PI 3.1415926f
#endif

// 参考实现发一帧用 can_rev->Send(Id, pData) / FD_Send(Id, pData)，
// 这里是 can.hpp 的写法：组一个 can_frame（或 canfd_frame），用 tx_send_now() 发。
// 用 tx_send_now() 而不是 transmit() 是因为 transmit() 返回 void（入队就返回），
// 拿不到这一帧到底发没发成功，motor_send_state / motor_send_error_cnt 就没意义了。

DM_Status MOTOR_DM::DM_Start() // 进入电机  发送指令
{
    can_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFC;
    motor_send_state = (this->can_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

DM_Status MOTOR_DM::DM_FD_Start() // 进入电机  发送指令
{
    canfd_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.flags = CANFD_BRS | CANFD_FDF;   // ★ BRS：数据段切到 dbitrate(5M)，缺 FDF 会按经典帧发
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFC;
    motor_send_state = (this->canfd_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

DM_Status MOTOR_DM::DM_End() // 退出电机   发送指令
{
    can_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFD;
    motor_send_state = (this->can_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

DM_Status MOTOR_DM::DM_FD_End() // 退出电机   发送指令
{
    canfd_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.flags = CANFD_BRS | CANFD_FDF;   // ★ BRS：数据段切到 dbitrate(5M)，缺 FDF 会按经典帧发
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFD;
    motor_send_state = (this->canfd_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

DM_Status MOTOR_DM::DM_Clear_Err() // 清除错误   发送指令
{
    can_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFB;
    motor_send_state = (this->can_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

DM_Status MOTOR_DM::DM_FD_Clear_Err() // 清除错误   发送指令
{
    canfd_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.flags = CANFD_BRS | CANFD_FDF;   // ★ BRS：数据段切到 dbitrate(5M)，缺 FDF 会按经典帧发
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFB;
    motor_send_state = (this->canfd_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

DM_Status MOTOR_DM::DM_Savezero() // 保存位置零点   发送指令
{
    can_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFE;
    motor_send_state = (this->can_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

DM_Status MOTOR_DM::DM_FD_Savezero() // 保存位置零点   发送指令
{
    canfd_frame frame = {};
    frame.can_id = this->TX_ID;
    frame.len = 8;
    frame.flags = CANFD_BRS | CANFD_FDF;   // ★ BRS：数据段切到 dbitrate(5M)，缺 FDF 会按经典帧发
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFE;
    motor_send_state = (this->canfd_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}


//浮点数到无符号整数
int float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    if (x > x_max)
        x = x_max;
    else if (x < x_min)
        x = x_min;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}


float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

//MIT模式
/**
 * @brief  MIT模式控下控制帧,kp=0,kd不为0（kd给0会震荡）
 * @param  ID     数据帧的ID
 * @param  _pos   位置给定
 * @param  _vel   速度给定
 * @param  _KP    位置比例系数
 * @param  _KD    位置微分系数
 * @param  _torq  转矩给定值
 */
DM_Status MOTOR_DM::DM_MIT(float _pos, float _vel, float _KP, float _KD, float _torq) // MIT 模式
{
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    if(this->ERR == 1)
    {
        pos_tmp = float_to_uint(_pos, P_MIN, P_MAX, 16);
        vel_tmp = float_to_uint(_vel, V_MIN, V_MAX, 12);
        kp_tmp = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
        kd_tmp = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
        tor_tmp = float_to_uint(_torq, T_MIN, T_MAX, 12);

        can_frame frame = {};
        frame.can_id = this->TX_ID;
        frame.len = 8;
        frame.data[0] = (pos_tmp >> 8);
        frame.data[1] = pos_tmp;
        frame.data[2] = (vel_tmp >> 4);
        frame.data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
        frame.data[4] = kp_tmp;
        frame.data[5] = (kd_tmp >> 4);
        frame.data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
        frame.data[7] = tor_tmp;
        motor_send_state = (this->can_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
        if (motor_send_state != DM_OK)
        {
            motor_send_error_cnt++;
        }
        return motor_send_state;
    }
    else
    {
        return DM_ERROR;
    }

}

//MIT模式
/**
 * @brief  MIT模式控下控制帧,kp=0,kd不为0（kd给0会震荡）
 * @param  Id     数据帧的ID
 * @param  _pos   位置给定
 * @param  _vel   速度给定
 * @param  _KP    位置比例系数
 * @param  _KD    位置微分系数
 * @param  _torq  转矩给定值
 */
DM_Status MOTOR_DM::DM_FD_MIT(float _pos, float _vel, float _KP, float _KD, float _torq) // MIT 模式
{
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    if(this->ERR == 1)
    {
        pos_tmp = float_to_uint(_pos, P_MIN, P_MAX, 16);
        vel_tmp = float_to_uint(_vel, V_MIN, V_MAX, 12);
        kp_tmp = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
        kd_tmp = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
        tor_tmp = float_to_uint(_torq, T_MIN, T_MAX, 12);

        canfd_frame frame = {};
        frame.can_id = this->TX_ID;
        frame.len = 8;
        frame.flags = CANFD_BRS | CANFD_FDF;   // ★ BRS：数据段切到 dbitrate(5M)，缺 FDF 会按经典帧发
        frame.data[0] = (pos_tmp >> 8);
        frame.data[1] = pos_tmp;
        frame.data[2] = (vel_tmp >> 4);
        frame.data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
        frame.data[4] = kp_tmp;
        frame.data[5] = (kd_tmp >> 4);
        frame.data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
        frame.data[7] = tor_tmp;
        motor_send_state = (this->canfd_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
        if (motor_send_state != DM_OK)
        {
            motor_send_error_cnt++;
        }
        return motor_send_state;
    }
    else
    {
        return DM_ERROR;
    }

}

/**
 * @brief帧 ID 为设定的 CAN ID 值加上 0x100 的偏移
 * @param _pos：位置给定，浮点型，低位在前，高位在后
 * @param _vel：速度给定，浮点型，低位在前，高位在后
 * @param
 * @param 此处发送命令的 CAN ID 是 0x100+ID。速度给定是梯形加速度运行下最高速度的，即为匀速段的速度值。
 */
DM_Status MOTOR_DM::DM_POS(float _pos, float _vel) // 位置速度模式
{
    uint8_t *pbuf, *vbuf;
    pbuf = (uint8_t *)&_pos;
    vbuf = (uint8_t *)&_vel;

    can_frame frame = {};
    frame.can_id = this->TX_ID + 0x100;
    frame.len = 8;
    frame.data[0] = *pbuf;
    frame.data[1] = *(pbuf + 1);
    frame.data[2] = *(pbuf + 2);
    frame.data[3] = *(pbuf + 3);
    frame.data[4] = *vbuf;
    frame.data[5] = *(vbuf + 1);
    frame.data[6] = *(vbuf + 2);
    frame.data[7] = *(vbuf + 3);
    motor_send_state = (this->can_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

/**
 * @brief  速度模式控下控制帧
 * @param  Id     数据帧的ID
 * @param  _vel   速度给定
 */

DM_Status MOTOR_DM::DM_VEL(float _vel) // 速度模式
{
    uint8_t *vbuf;
    vbuf = (uint8_t *)&_vel;

    // 速度模式只有 4 字节：len 写 4，不是 8
    can_frame frame = {};
    frame.can_id = this->TX_ID + 0x200;
    frame.len = 4;
    frame.data[0] = *vbuf;
    frame.data[1] = *(vbuf + 1);
    frame.data[2] = *(vbuf + 2);
    frame.data[3] = *(vbuf + 3);

    motor_send_state = (this->can_rev->tx_send_now(frame) < 0) ? DM_ERROR : DM_OK;
    if (motor_send_state != DM_OK)
    {
        motor_send_error_cnt++;
    }
    return motor_send_state;
}

//角度累加
void MOTOR_DM::update_PI_mang_inf_basic_zeromang(void)
{
    if (this->first == 0)
    {
        this->Last_mang = this->mang;
        this->first = 1;
    }

    if ((this->mang - this->Last_mang) < -PI)
    {
        this->nsqd_8PI_Cnt_mang += 2 * PI;
        this->motor_number++;
    }
    else if ((this->mang - this->Last_mang) > PI)
    {
        this->nsqd_8PI_Cnt_mang -= 2 * PI;
        this->motor_number--;
    }
    this->mang_inf = this->nsqd_8PI_Cnt_mang + this->mang;
    this->Last_mang = this->mang;
}

void MOTOR_DM::update_Bi_PI_mang_inf_basic_zeromang(float min,float max)
{
    if (this->first == 0)
    {
        this->Last_mang = this->mang;
        this->first = 1;
    }

    if (mang < min)
    {
        this->nsqd_8PI_Cnt_mang += 2 * PI;
        this->motor_number++;
    }
    else if (mang > max)
    {
        this->nsqd_8PI_Cnt_mang -= 2 * PI;
        this->motor_number--;
    }
    this->mang_inf = this->nsqd_8PI_Cnt_mang + this->mang;
    this->Last_mang = this->mang;
}
void MOTOR_DM::update_4PI_mang_inf_basic_zeromang(void)
{
    if (this->first == 0)
    {
        this->Last_mang = this->mang;
        this->first = 1;
    }

    if ((this->mang - this->Last_mang) < -4 * PI)
    {
        this->nsqd_8PI_Cnt_mang += 8 * PI;
        this->motor_number++;
    }
    else if ((this->mang - this->Last_mang) > 4 * PI)
    {
        this->nsqd_8PI_Cnt_mang -= 8 * PI;
        this->motor_number--;
    }
    this->mang_inf = this->nsqd_8PI_Cnt_mang + this->mang;
    this->Last_mang = this->mang;
}

DM_Status MOTOR_DM::DM_update(void) // 得到数据
{
    uint32_t can_id;
    const uint8_t *rx_buf;

    // 参考实现直接读 can_rev->RxHeader / can_rev->rx_buf；这里是 attach() 的回调
    // 或 DM_update(frame) 提前把帧存进 rx_frame（经典CAN）/ rxfd_frame（CANFD）。
    if (this->can_rev != nullptr)
    {
        if (this->rx_frame.len < 8)
        {
            return DM_ERROR;
        }
        can_id = this->rx_frame.can_id & CAN_EFF_MASK;
        rx_buf = this->rx_frame.data;
    }
    else if (this->canfd_rev != nullptr)
    {
        if (this->rxfd_frame.len < 8)
        {
            return DM_ERROR;
        }
        can_id = this->rxfd_frame.can_id & CAN_EFF_MASK;
        rx_buf = this->rxfd_frame.data;
    }
    else
    {
        return DM_ERROR;
    }

    if (can_id != RX_ID)
    {
        return DM_ERROR;
    }
    id = (rx_buf[0]) & 0x0F;
    ERR = (rx_buf[0]) >> 4;
    p_int = ((rx_buf[1] << 8) | rx_buf[2]);
    v_int = (rx_buf[3] << 4) | (rx_buf[4] >> 4) % 16384;
    t_int = ((rx_buf[4] & 0xF) << 8) | rx_buf[5];
    mang = uint_to_float(p_int, P_MIN, P_MAX, 16);   // (-12.5,12.5)
    sp = uint_to_float(v_int, V_MIN, V_MAX, 12);     // (-45.0,45.0)
    Torque = uint_to_float(t_int, T_MIN, T_MAX, 12); // (-18.0,18.0)
    T_Rotor = (float)(rx_buf[6]);
    T_MOS = (float)(rx_buf[7]);

    // 看门狗已经超时的话，即使这里重复解包的是旧帧，也不能把 0x0D 清掉。
    if (this->watch_dog_timeout != 0 && this->watch_dog_cnt >= this->watch_dog_timeout)
    {
        if (this->ERR == 0 || this->ERR == 1)
        {
            this->ERR = 0x0D;
        }
    }
    return DM_OK;
}

// 回调里直接拿到一帧时用这个重载：校验 ID/长度，存帧，喂狗，再走原来的解包逻辑。
// 先喂狗是为了让超时后的第一帧有效反馈能把 0x0D 恢复成帧里的 ERR。
DM_Status MOTOR_DM::DM_update(const can_frame &frame)
{
    if (this->can_rev == nullptr || (frame.can_id & CAN_EFF_MASK) != this->RX_ID ||
        frame.len < 8)
    {
        return DM_ERROR;
    }
    this->rx_frame = frame;
    this->run_dog();          // 新帧先喂狗，再解包
    return this->DM_update();
}

DM_Status MOTOR_DM::DM_update(const canfd_frame &frame)
{
    if (this->canfd_rev == nullptr || (frame.can_id & CAN_EFF_MASK) != this->RX_ID ||
        frame.len < 8)
    {
        return DM_ERROR;
    }
    this->rxfd_frame = frame;
    this->run_dog();          // 新帧先喂狗，再解包
    return this->DM_update();
}

// 收到一帧有效反馈，喂狗。
void MOTOR_DM::run_dog(void)
{
    this->watch_dog_cnt = 0;
}

// 周期调用（例如 1 kHz）。连续 watch_dog_timeout 次没被 run_dog() 清零，
// 就认为通讯丢失。只改 ERR==0/1 的情况，8/9/A/B/C/E 这些真实故障码保留。
DM_Status MOTOR_DM::watch_dog(void)
{
    if (this->watch_dog_timeout == 0)
    {
        return DM_ERROR;
    }
    if (this->watch_dog_cnt < this->watch_dog_timeout)
    {
        this->watch_dog_cnt++;
    }
    if (this->watch_dog_cnt >= this->watch_dog_timeout)
    {
        if (this->ERR == 0 || this->ERR == 1)
        {
            this->ERR = 0x00;
            return DM_ERROR;
        }
    }
    return DM_OK;
}

// 一条总线只有一个接收回调（见 protocol/can_iso.hpp），所以库在这里统一注册一次：
// 收到帧后按反馈 ID 直接调用 DM_update(frame)，解包和喂狗都在回调里完成。
void MOTOR_DM::attach(MotorsSocketCAN *bus, MOTOR_DM **motors, int count)
{
    if (bus == nullptr || motors == nullptr || count <= 0)
    {
        return;
    }

    std::vector<MOTOR_DM *> list;
    for (int i = 0; i < count; i++)
    {
        list.push_back(motors[i]);
    }

    bus->add_can_callback([list](const can_frame &frame)
    {
        for (size_t i = 0; i < list.size(); i++)
        {
            if (list[i] != nullptr && (frame.can_id & CAN_EFF_MASK) == list[i]->RX_ID)
            {
                list[i]->DM_update(frame);
            }
        }
    });
}

void MOTOR_DM::attach(MotorsSocketCANFD *bus, MOTOR_DM **motors, int count)
{
    if (bus == nullptr || motors == nullptr || count <= 0)
    {
        return;
    }

    std::vector<MOTOR_DM *> list;
    for (int i = 0; i < count; i++)
    {
        list.push_back(motors[i]);
    }

    bus->add_canfd_callback([list](const canfd_frame &frame)
    {
        for (size_t i = 0; i < list.size(); i++)
        {
            if (list[i] != nullptr && (frame.can_id & CAN_EFF_MASK) == list[i]->RX_ID)
            {
                list[i]->DM_update(frame);
            }
        }
    });
}
