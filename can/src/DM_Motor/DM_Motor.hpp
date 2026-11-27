#ifndef __DM_MOTOR_HPP__
#define __DM_MOTOR_HPP__

#include "protocol/can.hpp"
#ifndef PI
#define PI 3.1415926f
#endif

// 参考实现跑在 STM32 HAL 上，函数返回 HAL_StatusTypeDef（HAL_OK / HAL_ERROR / ...）。
// Linux 下没有 HAL，这里给一个意思一样的枚举，函数签名和 if 判断都可以照着抄。
typedef enum
{
    DM_OK = 0x00U,
    DM_ERROR = 0x01U,
    DM_BUSY = 0x02U,
    DM_TIMEOUT = 0x03U
} DM_Status;

class MOTOR_DM
{
	public :
		const uint16_t RX_ID;      //电机反馈ID
		const uint16_t TX_ID;      //电机发送ID（达妙实验室里通常和 RX_ID 相同）
		MotorsSocketCAN *can_rev;    // 经典CAN接口
		MotorsSocketCANFD *canfd_rev; // CANFD接口

		//电机数据
		// 参考实现里这些成员第一次 DM_update() 之前是不赋值的，这里都清 0，
		// 免得 DM_MIT() 的 ERR == 1 判断读到随机值。
		int16_t id = 0;   		 //达妙串口助手设置的
		int16_t ERR = 0; 				 // 反馈回来的电机错误信息，8：超压 9：欠压 A：过电流 B：mos过温 C：线圈过温 D：通讯丢失 E：过载
		int p_int = 0;
    int v_int = 0;
    int t_int = 0;
    float mang = 0;    // 位置 16位
    float sp = 0;      // 速度 12位
    float Torque = 0;  // 扭矩 12位
    float T_Rotor = 0; // 表示电机内部线圈的平均温度 单位：摄氏度
    float T_MOS = 0;   // 表示驱动上 MOS 的平均温度

    float nsqd_8PI_Cnt_mang = 0; // 圈速*编码值
    float mang_inf = 0;          // 过圈编码值
    uint8_t first = 0;           // 初始标志
    float Last_mang = 0;         // 上次的角度值，判断过圈用
    int16_t motor_number = 0;    // 圈速

		// 最近一帧反馈。参考实现读的是 USER_CAN 里的 rx_buf / RxHeader，
		// 这里由 attach() 注册的回调按反馈 ID 填进来，并直接调用 DM_update(frame) 解包。
		can_frame rx_frame = {};      // 经典CAN反馈
		canfd_frame rxfd_frame = {};  // CANFD反馈

		uint32_t motor_send_error_cnt = 0;      // 达妙单电机发送错误计次
    DM_Status motor_send_state = DM_TIMEOUT; // 电机发送状态/是否有调用标志

		// 软件看门狗：watch_dog() 每调用一次计一次，run_dog() 清零。
		// 连续 watch_dog_timeout 次没有收到有效反馈，就把 ERR 置成通讯丢失(0x0D)。
		uint32_t watch_dog_cnt = 0;
		uint32_t watch_dog_timeout = 5;   // 0 = 关闭看门狗

		//函数
		DM_Status DM_Start();
		DM_Status DM_FD_Start();
    DM_Status DM_End();
		DM_Status DM_FD_End();
		DM_Status DM_Clear_Err();
		DM_Status DM_FD_Clear_Err();
    DM_Status DM_Savezero();
		DM_Status DM_FD_Savezero();
    DM_Status DM_MIT(float _pos, float _vel, float _KP, float _KD, float _torq);
		DM_Status DM_FD_MIT(float _pos, float _vel, float _KP, float _KD, float _torq);
    DM_Status DM_POS(float _pos, float _vel);
    DM_Status DM_VEL(float _vel);
    void update_4PI_mang_inf_basic_zeromang(void);                   // 不改变0点的过圈检测
		void update_PI_mang_inf_basic_zeromang(void);                    // 不改变0点的过圈检测
    void update_Bi_PI_mang_inf_basic_zeromang(float min,float max);  // 机械臂专用过圈检测
    DM_Status DM_update(void);                                       // 解包 rx_frame / rxfd_frame 里最近一帧
    DM_Status DM_update(const can_frame &frame);                     // 直接解包回调收到的经典 CAN 帧
    DM_Status DM_update(const canfd_frame &frame);                   // 直接解包回调收到的 CAN FD 帧
    DM_Status watch_dog(void);                                       // 周期调用；超时把 ERR 置为 0x0D
    void run_dog(void);                                              // 收到有效反馈时喂狗，计数清零

		// 一条总线只有一个接收回调，同一根总线上的电机要一次性交给 attach()，
		// 回调收到帧后按 RX_ID 直接调用 DM_update(frame)。
		static void attach(MotorsSocketCAN *bus, MOTOR_DM **motors, int count);
		static void attach(MotorsSocketCANFD *bus, MOTOR_DM **motors, int count);

    MOTOR_DM(const uint16_t rx_id, const uint16_t tx_id, MotorsSocketCAN *CAN_rev, float p_min = -PI, float p_max = PI,
             float v_min = -45, float v_max = 45, float t_min = -10, float t_max = 10)
        : RX_ID(rx_id), TX_ID(tx_id), can_rev(CAN_rev), canfd_rev(nullptr),
          P_MIN(p_min), P_MAX(p_max), V_MIN(v_min), V_MAX(v_max),
          T_MIN(t_min), T_MAX(t_max),
          KP_MIN(0.0f), KP_MAX(500.0f), KD_MIN(0.0f), KD_MAX(5.0f)
    {
        rx_frame.can_id = 0xFFFF;   // 还没收到过反馈时，DM_update() 返回 DM_ERROR
        rxfd_frame.can_id = 0xFFFF;
    }

    MOTOR_DM(const uint16_t rx_id, const uint16_t tx_id, MotorsSocketCANFD *CAN_fd, float p_min = -PI, float p_max = PI,
             float v_min = -45, float v_max = 45, float t_min = -10, float t_max = 10)
        : RX_ID(rx_id), TX_ID(tx_id), can_rev(nullptr), canfd_rev(CAN_fd),
          P_MIN(p_min), P_MAX(p_max), V_MIN(v_min), V_MAX(v_max),T_MIN(t_min), T_MAX(t_max),
          KP_MIN(0.0f), KP_MAX(500.0f), KD_MIN(0.0f), KD_MAX(5.0f)
    {
        rx_frame.can_id = 0xFFFF;
        rxfd_frame.can_id = 0xFFFF;
    }

private:
    float P_MIN, P_MAX,
          V_MIN, V_MAX,
          T_MIN, T_MAX,
          KP_MIN, KP_MAX,
          KD_MIN, KD_MAX;
    // 这里定义的东西是用给class类里面的函数参数定义

};

//浮点数到无符号整数
int float_to_uint(float x, float x_min, float x_max, int bits);

//无符号整数到浮点数
float uint_to_float(int x_int, float x_min, float x_max, int bits);

#endif
