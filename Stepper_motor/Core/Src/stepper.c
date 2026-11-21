#include "stepper.h"
#include <math.h>

Stepper_t z_axis_motor;

void Stepper_Init(TIM_HandleTypeDef *htim) {
    z_axis_motor.htim = htim;
    z_axis_motor.step_port = Motor_step_GPIO_Port;
    z_axis_motor.step_pin  = Motor_step_Pin;
    z_axis_motor.dir_port  = Motor_dir_GPIO_Port;
    z_axis_motor.dir_pin   = Motor_dir_Pin;

    z_axis_motor.current_steps = 0;
    z_axis_motor.target_steps = 0;
    z_axis_motor.step_pin_high = false;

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
    if (z_axis_motor.state == STEPPER_STATE_UNHOMED ||
        z_axis_motor.state == STEPPER_STATE_HOMING) {
        return;
    }

    if (height_mm < MIN_HEIGHT_MM) height_mm = MIN_HEIGHT_MM;
    if (height_mm > MAX_HEIGHT_MM) height_mm = MAX_HEIGHT_MM;

    z_axis_motor.target_steps = (int32_t)lroundf(height_mm * STEPS_PER_MM);

    if (z_axis_motor.target_steps != z_axis_motor.current_steps) {
        z_axis_motor.state = STEPPER_STATE_MOVING;
        HAL_TIM_Base_Start_IT(z_axis_motor.htim);
    }
}

float Stepper_GetCurrentHeightMM(void) {
    return (float)z_axis_motor.current_steps / STEPS_PER_MM;
}

void Stepper_TIM_ISR_Handler(void) {
    if (z_axis_motor.state == STEPPER_STATE_HOMING) {
        if (!z_axis_motor.step_pin_high) {
            HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_SET);
            z_axis_motor.step_pin_high = true;
        } else {
            HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_RESET);
            z_axis_motor.step_pin_high = false;
        }
        return;
    }

    if (z_axis_motor.state == STEPPER_STATE_MOVING) {
        if (z_axis_motor.step_pin_high) {
            HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_RESET);
            z_axis_motor.step_pin_high = false;
            return;
        }

        int32_t error = z_axis_motor.target_steps - z_axis_motor.current_steps;
        if (error == 0) {
            z_axis_motor.state = STEPPER_STATE_IDLE;
            HAL_TIM_Base_Stop_IT(z_axis_motor.htim);
            return;
        }

        if (error > 0) {
            HAL_GPIO_WritePin(z_axis_motor.dir_port, z_axis_motor.dir_pin, DIR_UP);
            z_axis_motor.current_steps++;
        } else {
            HAL_GPIO_WritePin(z_axis_motor.dir_port, z_axis_motor.dir_pin, DIR_DOWN);
            z_axis_motor.current_steps--;
        }

        HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_SET);
        z_axis_motor.step_pin_high = true;
    }
}

void Stepper_LimitSwitch_ISR_Handler(void) {
    HAL_TIM_Base_Stop_IT(z_axis_motor.htim);
    HAL_GPIO_WritePin(z_axis_motor.step_port, z_axis_motor.step_pin, GPIO_PIN_RESET);
    z_axis_motor.step_pin_high = false;

    z_axis_motor.current_steps = 0;
    z_axis_motor.target_steps = 0;
    z_axis_motor.state = STEPPER_STATE_IDLE;
}
