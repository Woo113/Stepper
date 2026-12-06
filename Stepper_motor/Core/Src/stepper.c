#include "stepper.h"
#include <math.h>
#include <stdlib.h>

Stepper_t z_axis_motor;

static inline void Stepper_UpdateTimerARR(float speed_sps) {
    if (speed_sps < STEPPER_MIN_SPEED_SPS) {
        speed_sps = STEPPER_MIN_SPEED_SPS;
    }
    uint32_t arr = (uint32_t)(TIM3_HALF_STEP_CLOCK / speed_sps) - 1;
    if (arr < 20) arr = 20;         // 防止數值過小卡死中斷
    if (arr > 65535) arr = 65535;   // 16-bit Timer 上限
    __HAL_TIM_SET_AUTORELOAD(z_axis_motor.htim, arr);
}

void Stepper_Init(TIM_HandleTypeDef *htim) {
    z_axis_motor.htim = htim;
    z_axis_motor.step_port = Motor_step_GPIO_Port;
    z_axis_motor.step_pin  = Motor_step_Pin;
    z_axis_motor.dir_port  = Motor_dir_GPIO_Port;
    z_axis_motor.dir_pin   = Motor_dir_Pin;

    z_axis_motor.current_steps = 0;
    z_axis_motor.target_steps = 0;
    z_axis_motor.step_pin_high = false;

    z_axis_motor.current_speed = STEPPER_MIN_SPEED_SPS;
    z_axis_motor.current_dir = 1;
    Stepper_UpdateTimerARR(STEPPER_MIN_SPEED_SPS);

#if ENABLE_HOMING_ON_BOOT
    z_axis_motor.state = STEPPER_STATE_UNHOMED;
#else
    z_axis_motor.state = STEPPER_STATE_IDLE;
#endif

    HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_RESET);
}

void Stepper_StartHoming(void) {
#if ENABLE_HOMING_ON_BOOT
    z_axis_motor.state = STEPPER_STATE_HOMING;
    HAL_GPIO_WritePin(z_axis_motor.dir_port, z_axis_motor.dir_pin, DIR_DOWN);
    HAL_TIM_Base_Start_IT(z_axis_motor.htim);
#endif
}

void Stepper_SetTargetHeightMM(float height_mm) {
    if (z_axis_motor.state == STEPPER_STATE_HOMING) return;

    if (height_mm < MIN_HEIGHT_MM) height_mm = MIN_HEIGHT_MM;
    if (height_mm > MAX_HEIGHT_MM) height_mm = MAX_HEIGHT_MM;

    int32_t new_target = (int32_t)(height_mm * STEPS_PER_MM + 0.5f);
    z_axis_motor.target_steps = new_target;

    if (z_axis_motor.target_steps != z_axis_motor.current_steps) {
        if (z_axis_motor.state == STEPPER_STATE_IDLE) {
            // 從靜止起步：設定方向並從最低速開始
            z_axis_motor.current_dir = (z_axis_motor.target_steps > z_axis_motor.current_steps) ? 1 : -1;
            HAL_GPIO_WritePin(z_axis_motor.dir_port, z_axis_motor.dir_pin,
                              (z_axis_motor.current_dir > 0) ? DIR_UP : DIR_DOWN);
            z_axis_motor.current_speed = STEPPER_MIN_SPEED_SPS;
            Stepper_UpdateTimerARR(z_axis_motor.current_speed);
            z_axis_motor.state = STEPPER_STATE_MOVING;
            HAL_TIM_Base_Start_IT(z_axis_motor.htim);
        }
        // 若原本就在 MOVING，不強制切方向，交給 ISR 自動減速再換向
    }
}

float Stepper_GetCurrentHeightMM(void) {
    return (float)z_axis_motor.current_steps / STEPS_PER_MM;
}

void Stepper_TIM_ISR_Handler(void) {
    if (z_axis_motor.state != STEPPER_STATE_MOVING) {
        return;
    }

    // 階段 1：拉高 STEP 腳位（產生上升沿，推動馬達走 1 步）
    if (!z_axis_motor.step_pin_high) {
        HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_SET);
        z_axis_motor.step_pin_high = true;
        return;
    }

    // 階段 2：拉低 STEP 腳位，更新步數並計算下一步的速度
    HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_RESET);
    z_axis_motor.step_pin_high = false;

    z_axis_motor.current_steps += z_axis_motor.current_dir;
    int32_t diff = z_axis_motor.target_steps - z_axis_motor.current_steps;

    // 情況 A：已抵達目標
    if (diff == 0) {
        HAL_TIM_Base_Stop_IT(z_axis_motor.htim);
        z_axis_motor.current_speed = STEPPER_MIN_SPEED_SPS;
        z_axis_motor.state = STEPPER_STATE_IDLE;
        return;
    }

    int8_t desired_dir = (diff > 0) ? 1 : -1;
    float v = z_axis_motor.current_speed;
    float a = STEPPER_ACCEL_SPS2;

    // 情況 B：中途收到反向指令 ➔ 先減速到最低速再翻轉 DIR
    if (desired_dir != z_axis_motor.current_dir) {
        if (v > STEPPER_MIN_SPEED_SPS) {
            v -= a / v;
            if (v < STEPPER_MIN_SPEED_SPS) v = STEPPER_MIN_SPEED_SPS;
        } else {
            z_axis_motor.current_dir = desired_dir;
            HAL_GPIO_WritePin(z_axis_motor.dir_port, z_axis_motor.dir_pin,
                              (desired_dir > 0) ? DIR_UP : DIR_DOWN);
        }
    }
    // 情況 C：同方向正常行進 ➔ 判斷要加速、巡航或減速
    else {
        int32_t rem_steps = abs(diff);
        float stop_dist = (v * v - STEPPER_MIN_SPEED_SPS * STEPPER_MIN_SPEED_SPS) / (2.0f * a);

        if ((float)rem_steps <= stop_dist) {
            // 進入減速段
            v -= a / v;
            if (v < STEPPER_MIN_SPEED_SPS) v = STEPPER_MIN_SPEED_SPS;
        } else if (v < STEPPER_MAX_SPEED_SPS) {
            // 進入加速段
            v += a / v;
            if (v > STEPPER_MAX_SPEED_SPS) v = STEPPER_MAX_SPEED_SPS;
        }
    }

    z_axis_motor.current_speed = v;
    Stepper_UpdateTimerARR(v);
}

void Stepper_LimitSwitch_ISR_Handler(void) {
    HAL_TIM_Base_Stop_IT(z_axis_motor.htim);
    HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_RESET);
    z_axis_motor.step_pin_high = false;

    z_axis_motor.current_steps = 0;
    z_axis_motor.target_steps = 0;
    z_axis_motor.state = STEPPER_STATE_IDLE;
}
