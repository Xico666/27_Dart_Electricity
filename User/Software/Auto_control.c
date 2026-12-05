#include "Auto_control.h"
#include "Global_status.h"

#include "IMU_updata.h"
#include "referee_system.h"
#include "UART_data_txrx.h"

#include "CRC8_CRC16.h"
#include "string.h"

#ifndef PI
#define PI 3.14159265358979323846f
#endif

STM32_data_t toMINIPC;
MINIPC_data_t fromMINIPC;

uint8_t data[128];
uint8_t rx_data[100];

void decodeMINIPCdata(VisionData *target, uint8_t *buff, uint16_t len)
{
    // 1. 长度检查：结构体现在是 7 字节
    if (len < sizeof(VisionData)) return;

    // 2. 搜帧逻辑：在整个收到的包里找 0xA5
    for (int i = 0; i <= (len - sizeof(VisionData)); i++) 
    {
        if (buff[i] == 0xA5) 
        {
            //找到帧头后，把后续数据拷贝进结构体
            if (verify_CRC8_check_sum(&buff[i], sizeof(VisionData)))
            {
                memcpy(target, &buff[i], sizeof(VisionData));
                break;
            }
        }
    }
}
void decodeRADARdata(RadarData *target, uint8_t *buff, uint16_t len)
{
    if (len < sizeof(RadarData)) return;

    for (int i = 0; i <= (len - sizeof(RadarData)); i++) 
    {
        if (buff[i] == 0xBB) 
        {
            memcpy(target, &buff[i], sizeof(RadarData));
            break;
        }
    }
}

void decodeODINdata(OdinData *target, uint8_t *buff, uint16_t len)
{
    if (len < sizeof(OdinData)) return;

    for (int i = 0; i <= (len - sizeof(OdinData)); i++) 
    {
        if (buff[i] == 0xBB) 
        {
            memcpy(target, &buff[i], sizeof(OdinData));
            break;
        }
    }
}

int encodeSTM32(STM32_data_t *target, unsigned char tx_buff[], unsigned int len)
{
    memcpy(tx_buff, target, len);
    return 0;
}

/**
 * @brief 向上位机发送自瞄相关数据
 * 
 * @param yaw yaw轴当前角度（弧度）
 * @param pitch pitch轴当前角度（弧度）
 * @param omega yaw轴当前角速度（rad/s）
 */
void STM32_to_MINIPC(float yaw,float pitch,float omega)
{
    toMINIPC.FrameHeader.sof = 0xA5;
    toMINIPC.FrameHeader.crc8 = 0x00;
    toMINIPC.To_minipc_data.curr_pitch = pitch;//IMU_data.AHRS.pitch;
    toMINIPC.To_minipc_data.curr_yaw = yaw;//IMU_data.AHRS.yaw;
    toMINIPC.To_minipc_data.curr_omega = omega;//cos(IMU_data.AHRS.pitch) * IMU_data.gyro[2] - sin(IMU_data.AHRS.pitch) * IMU_data.gyro[1];
    toMINIPC.To_minipc_data.autoaim = 1;
    if (Referee_data.robot_id >= 100)
        toMINIPC.To_minipc_data.enemy_color = 1;
    else
        toMINIPC.To_minipc_data.enemy_color = 0;
    toMINIPC.To_minipc_data.state = 0;
    toMINIPC.FrameTailer.crc16 = get_CRC16_check_sum((uint8_t *)&toMINIPC.FrameHeader.sof, 17, 0xffff);
    toMINIPC.enter = 0x0A;
    encodeSTM32(&toMINIPC, data, sizeof(STM32_data_t));
    // VirCom_send(data, sizeof(STM32_data_t));
    UART_send_data(UART1_data, data, sizeof(STM32_data_t));
}

void MINIPC_to_STM32()
{
    if (fabs(fromMINIPC.from_minipc_data.shoot_yaw - IMU_data.AHRS.yaw) > PI / 2.0f) // 过零点处理
    {
        if (fromMINIPC.from_minipc_data.shoot_yaw > PI / 2.0f)
            fromMINIPC.from_minipc_data.shoot_yaw -= 2 * PI;
        else if (fromMINIPC.from_minipc_data.shoot_yaw < -PI / 2.0f)
            fromMINIPC.from_minipc_data.shoot_yaw += 2 * PI;
    }
    Global.Auto.input.shoot_pitch = fromMINIPC.from_minipc_data.shoot_pitch - IMU_data.AHRS.pitch;
    Global.Auto.input.shoot_yaw = fromMINIPC.from_minipc_data.shoot_yaw - IMU_data.AHRS.yaw;
    Global.Auto.input.fire = fromMINIPC.from_minipc_data.fire;
    Global.Auto.input.target_id = fromMINIPC.from_minipc_data.target_id;
    if(fromMINIPC.from_minipc_data.shoot_pitch==0&&fromMINIPC.from_minipc_data.shoot_yaw==0)
        Global.Auto.input.fire = -1;
}
