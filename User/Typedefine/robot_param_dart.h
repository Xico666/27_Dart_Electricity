/**
  * @file       robot_param_dart.h
  * @brief      27 赛季飞镖机器人参数配置（框架层，具体数值后续补）
  */

#ifndef ROBOT_PARAM_DART_H
#define ROBOT_PARAM_DART_H

#define INCLUDED_ROBOT_PARAM_H

/* 机型：飞镖没有底盘 / 云台 / 摩擦轮 */
#define CHASSIS_TYPE            CHASSIS_NONE
#define GIMBAL_TYPE             GIMBAL_NONE
#define SHOOT_TYPE              SHOOT_NONE
#define MECHANICAL_ARM_TYPE     MECHANICAL_ARM_NONE
#define CUSTOM_CONTROLLER_TYPE  CUSTOM_CONTROLLER_NONE

/* 电机库开关 */
#define USE_DJIMotor (1)
#define USE_DMMotor  (1)
#define USE_LZMotor  (1)

/* 大疆电机减速比：motor.h 的 M3508_P 直接引用，必须保留 */
#define WHEEL_RATIO (14.0f)

#endif /* ROBOT_PARAM_DART_H */