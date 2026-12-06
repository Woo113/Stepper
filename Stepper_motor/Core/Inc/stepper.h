#ifndef INC_STEPPER_H_
#define INC_STEPPER_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

// 0: 跳過歸零 (先純測 ROS 與馬達移動)
// 1: 開機自動往反方向歸零，直到經過光電開關
#define ENABLE_HOMING_ON_BOOT     0

// 35電機 (200步/圈), 導程 4mm
// 擴充板 MS1~MS3 全關 = 1 (50步/mm); 全開 = 16 (800步/mm)
#define MOTOR_FULL_STEPS_PER_REV  200.0f
#define MICROSTEPPING             4.0f
#define LEAD_MM                   4.0f
#define STEPS_PER_MM              ((MOTOR_FULL_STEPS_PER_REV * MICROSTEPPING) / LEAD_MM)

// 軟體安全行程限制 (mm)
#define MIN_HEIGHT_MM             0.0f
#define MAX_HEIGHT_MM             100.0f

// 方向
#define DIR_UP                    GPIO_PIN_SET
#define DIR_DOWN                  GPIO_PIN_RESET

// === 加減速斜坡參數 (1/2 細分: 100 steps/mm) ===
#define TIM3_HALF_STEP_CLOCK      466666.67f  // 84MHz / (89+1) / 2
#define STEPPER_MIN_SPEED_SPS     500.0f      // 起跳/煞停速度
#define STEPPER_MAX_SPEED_SPS     17000.0f     // 最高巡航速度
#define STEPPER_ACCEL_SPS2        22000.0f     // 加速度

typedef enum {
    STEPPER_STATE_UNHOMED = 0,
    STEPPER_STATE_HOMING,
    STEPPER_STATE_IDLE,
    STEPPER_STATE_MOVING
} StepperState_t;

typedef struct {
    TIM_HandleTypeDef *htim;
    GPIO_TypeDef *step_port;
    uint16_t step_pin;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;

    volatile StepperState_t state;
    volatile int32_t current_steps;
    volatile int32_t target_steps;
    volatile bool step_pin_high;

    volatile float current_speed;
    volatile int8_t current_dir;
} Stepper_t;

extern Stepper_t z_axis_motor;

void Stepper_Init(TIM_HandleTypeDef *htim);
void Stepper_StartHoming(void);
void Stepper_SetTargetHeightMM(float height_mm);
float Stepper_GetCurrentHeightMM(void);

// 給中斷呼叫
void Stepper_TIM_ISR_Handler(void);
void Stepper_LimitSwitch_ISR_Handler(void);

#endif /* INC_STEPPER_H_ */
