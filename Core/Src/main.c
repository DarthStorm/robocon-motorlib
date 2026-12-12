#include "main.h"
#include "motor.h"

// Motor instance
Motor motor;
#define GRIPPER_TARGET_STEP_DEG 5.0f
static uint8_t position_target_initialized;
static uint32_t current_control_last_tick_ms;

COM_InitTypeDef BspCOMInit;

__IO uint32_t BspButtonState = BUTTON_RELEASED; // volatile

// CAN receive variables
FDCAN_RxHeaderTypeDef rxHeader;
uint8_t rxData[8];

/**
- @brief  Configures the system clock.
 *
- @details Configures the internal HSI oscillator and PLL to generate
-          a system clock frequency of 170 MHz. Also configures the
-          AHB, APB1 and APB2 bus clock dividers.
 *
- @note   Uses HSI as the PLL clock source.
- @note   Enters Error_Handler() if clock configuration fails.
 *
- @retval None
 */
void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {
        0
    };
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {
        0
    };

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    /* 16 MHz HSI / 4 * 85 / 2 = 170 MHz system clock. */
    RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
    RCC_OscInitStruct.PLL.PLLN = 85;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;

    if (HAL_RCC_OscConfig( & RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig( & RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

/**
- @brief  Initializes the GPIO peripherals.
 *
- @details Enables the clock for GPIO ports A, B, C and F,
-          allowing the corresponding GPIO peripherals to operate.
 *
- @note   Individual GPIO pin configurations are handled separately
-          by the respective BSP initialization functions.
 *
- @retval None
 */
static void MX_GPIO_Init(void) {
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
}

/**
- Stops everything with a while(true) loop.
 */
void Error_Handler(void) {
    __disable_irq();

    while (1) {}
}

FDCAN_HandleTypeDef hfdcan1;

static void MX_FDCAN1_Init(void) {
    hfdcan1.Instance = FDCAN1;
    /* Use the peripheral clock directly, with classic CAN in normal mode. */
    hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission = DISABLE;
    hfdcan1.Init.TransmitPause = DISABLE;
    hfdcan1.Init.ProtocolException = DISABLE;
    /*
     * FDCAN uses PCLK1 at 170 MHz (see HAL_FDCAN_MspInit).
     * 170 MHz / prescaler 10 = 17 MHz time-quantum clock (58.8 ns/TQ).
     * Each bit is Sync(1) + Segment1(14) + Segment2(2) = 17 TQ,
     * so the nominal bit rate is 17 MHz / 17 = 1 Mbit/s.
     */
    hfdcan1.Init.NominalPrescaler = 10;
    hfdcan1.Init.NominalSyncJumpWidth = 1;
    hfdcan1.Init.NominalTimeSeg1 = 14;
    hfdcan1.Init.NominalTimeSeg2 = 2;
    /* Data-phase timings are required by HAL; classic CAN does not use them. */
    hfdcan1.Init.DataPrescaler = 1;
    hfdcan1.Init.DataSyncJumpWidth = 1;
    hfdcan1.Init.DataTimeSeg1 = 1;
    hfdcan1.Init.DataTimeSeg2 = 1;
    hfdcan1.Init.StdFiltersNbr = 1;
    hfdcan1.Init.ExtFiltersNbr = 0;
    hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }
}



void setup(void);
void loop(void);
/**
- @brief Main program entry point.
 */
int main(void) {
	setup();
    while (1) {
    	loop();
    }
}

void FDCAN_Filter_Init(void) {
    FDCAN_FilterTypeDef sFilterConfig = {0};
    /* Route only standard ID 0x201 feedback frames to receive FIFO 0. */
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x201; // Feedback CAN ID
    sFilterConfig.FilterID2 = 0x7FF; // Exact match mask
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }
    // Reject all non-matching standard/extended frames
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        Error_Handler();
    }
}



void setup(void) {
    // Initialise HAL, clocks, GPIO, FDCAN timing, and the receive filter.
    HAL_Init();

    SystemClock_Config();
    MX_GPIO_Init();
    MX_FDCAN1_Init();
    FDCAN_Filter_Init();

    BspCOMInit.BaudRate   = 115200;
    BspCOMInit.WordLength = COM_WORDLENGTH_8B;
    BspCOMInit.StopBits   = COM_STOPBITS_1;
    BspCOMInit.Parity     = COM_PARITY_NONE;
    BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
    if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE) {
        Error_Handler();
    }

    BSP_LED_Init(LED_GREEN);
    BSP_LED_Off(LED_GREEN);
    for (uint8_t flash = 0U; flash < 3U; flash++) {
        BSP_LED_On(LED_GREEN);
        HAL_Delay(100U);
        BSP_LED_Off(LED_GREEN);
        HAL_Delay(100U);
    }
    BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

    // Motor commands use ID 0x200; feedback is expected on ID 0x201.
    motor = create_motor(0x200, 0x201);
    current_control_last_tick_ms = HAL_GetTick();

    // Start FDCAN peripheral.
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }

    // Enable CAN FIFO0 receive interrupt.
    if (HAL_FDCAN_ActivateNotification(
            &hfdcan1,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
            0) != HAL_OK)
    {
        Error_Handler();
    }
}

void loop(void) {
    uint32_t now_ms = HAL_GetTick();
    uint32_t elapsed_ms = now_ms - current_control_last_tick_ms;
    current_control_last_tick_ms = now_ms;

    // The first valid encoder reading becomes the initial hold position.
    if (motor.has_valid_feedback && !position_target_initialized) {
        set_motor_position_target_deg(&motor, get_motor_output_angle_deg(&motor));
        position_target_initialized = 1U;
    }

    // Each button press advances the gripper target by a tunable output angle.
    if (BspButtonState == BUTTON_PRESSED) {
        BspButtonState = BUTTON_RELEASED;
        if (position_target_initialized) {
            set_motor_position_target_deg(
                &motor, motor.position_pid.target_deg + GRIPPER_TARGET_STEP_DEG);
        }
    }

    // PC13 is the Nucleo user button on this board.
    // This example leaves the software interlock inactive.
    set_motor_interlock(&motor, 0U);

    // PID current request flows through the existing clamp and current ramp.
    update_motor_position_control(&motor, elapsed_ms);

    // Advance at the measured loop interval; the controller applies a fixed rate.
    update_motor_current_ramp(&motor, elapsed_ms);

    // Only queue a command when the interlock is inactive
    // and feedback is recent.
    if (!motor.interlock_active &&
        !check_motor_feedback_timeout(&motor))
    {
        if (send_motor_command(&hfdcan1, &motor) != HAL_OK)
        {
            BSP_LED_Off(LED_GREEN);
        }
        else
        {
            BSP_LED_On(LED_GREEN);
        }
    }
    else
    {
        BSP_LED_Off(LED_GREEN);
    }

    // Add other non-blocking application tasks here.

    HAL_Delay(1);
}

void BSP_PB_Callback(Button_TypeDef Button) {
    if (Button == BUTTON_USER) {
        BspButtonState = BUTTON_PRESSED;
    }
}

/**
- @brief Handles new CAN messages received through FIFO0.
 *
- Reads the received CAN frame, validates it and updates
- the motor feedback if the frame is valid.
 */
void HAL_FDCAN_RxFifo0Callback(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t RxFifo0ITs)
{
    // Called by HAL for FIFO0 events; ignore other FDCAN instances.
    if (hfdcan != &hfdcan1)
        return;

    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)
    {
        // Read received CAN message.
        if (HAL_FDCAN_GetRxMessage(
                hfdcan,
                FDCAN_RX_FIFO0,
                &rxHeader,
                rxData) != HAL_OK)
        {
            return;
        }

        // Validate and decode motor feedback.
        if (validate_motor_feedback(&motor, &rxHeader))
        {
            read_motor_feedback(&motor, rxData);
        }
    }
}
