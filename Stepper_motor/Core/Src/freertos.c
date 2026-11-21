#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float32.h>

#include "stepper.h"

// 宣告外部硬體 Handle
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef htim3;

// micro-ROS Transport 函式宣告 (來自 micro_ros_stm32cubemx_utils)
bool cubemx_transport_open(struct uxrCustomTransport * transport);
bool cubemx_transport_close(struct uxrCustomTransport * transport);
size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

// 收到目標高度時的 Callback (完全非阻塞)
void target_height_callback(const void * msgin) {
    const std_msgs__msg__Float32 * msg = (const std_msgs__msg__Float32 *)msgin;
    Stepper_SetTargetHeightMM(msg->data);
}

void StartDefaultTask(void *argument) {
    // 1. 初始化步進馬達並執行開機歸零
    Stepper_Init(&htim3);
    Stepper_StartHoming();

    // (選配) 如果你還沒接極限開關想先純測試移動，可以把上面那行註解掉，
    // 改成直接把開機當下位置當原點：
    // z_axis_motor.state = STEPPER_STATE_IDLE;

    // 2. 設定 micro-ROS UART DMA 傳輸
    rmw_uros_set_custom_transport(
        true,
        (void *) &huart2,
        cubemx_transport_open,
        cubemx_transport_close,
        cubemx_transport_write,
        cubemx_transport_read
    );

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_node_t node;
    rcl_subscription_t subscriber;
    rcl_publisher_t publisher;
    rclc_executor_t executor;

    std_msgs__msg__Float32 sub_msg;
    std_msgs__msg__Float32 pub_msg;

    // 等待電腦端的 micro-ROS Agent 上線
    while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
        osDelay(100);
    }

    // 3. 初始化 Node, Subscriber, Publisher 與 Executor
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "stm32_z_axis_node", "", &support);

    rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "target_height"
    );

    rclc_publisher_init_default(
        &publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "current_height"
    );

    rclc_executor_init(&executor, &support.context, 1, &allocator);
    rclc_executor_add_subscription(
        &executor, &subscriber, &sub_msg, &target_height_callback, ON_NEW_DATA
    );

    // 4. 主迴圈：持續處理 ROS 指令，並以約 10Hz 回報目前高度
    uint32_t last_pub_tick = HAL_GetTick();
    for (;;) {
        // 非阻塞監聽新指令 (timeout 10ms)
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

        // 每 100ms 發布一次目前計算出來的高度
        if (HAL_GetTick() - last_pub_tick >= 100) {
            pub_msg.data = Stepper_GetCurrentHeightMM();
            rcl_publish(&publisher, &pub_msg, NULL);
            last_pub_tick = HAL_GetTick();
        }

        osDelay(5);
    }
}
