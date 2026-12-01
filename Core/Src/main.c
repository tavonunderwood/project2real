/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>  // VSB: Suppress llabs warnings
#include <stdbool.h>  // VSB: Need in order to use bool data type
#include <math.h>

#include "EndEffector.h"
#include "GCode.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
    CAL_Z_UP,
    CAL_X_RIGHT,
    CAL_X_LEFT,
    CAL_Y_FORWARD,
	CAL_Y_BACKWARD,
	CAL_Z_DOWN,
	CAL_POSITIONING,
    CAL_WAIT,
    CAL_DONE
} CalibrationState;

CalibrationState calState = CAL_Z_UP;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define STEPS_PER_REV   200
#define MICROSTEP       2
#define LEAD_MM         8.0   // Acme: 2mm pitch, 4-start -> 8mm lead
#define STEPS_PER_MM    ((STEPS_PER_REV*MICROSTEP)/LEAD_MM) // 50 steps/mm

/* GPIO pins (edit to your board wiring) */
#define Y_STEP_PORT D3_GPIO_Port
#define Y_STEP_PIN  D3_Pin
#define Y_DIR_PORT  D2_GPIO_Port
#define Y_DIR_PIN   D2_Pin

#define X_STEP_PORT D1_GPIO_Port
#define X_STEP_PIN  D1_Pin
#define X_DIR_PORT  D0_GPIO_Port
#define X_DIR_PIN   D0_Pin

#define Z_STEP_PORT D5_GPIO_Port
#define Z_STEP_PIN  D5_Pin
#define Z_DIR_PORT  D4_GPIO_Port
#define Z_DIR_PIN   D4_Pin


/* STEP pulse width/us and min idle/us */
#define STEP_PULSE_US 500 // .5steps/sec,
#define IDLE_US       500

#define MAX_VALUES 10
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim15;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

//SD_HandleTypeDef hsd1;

#define RX_SIZE 10

uint8_t rxData[RX_SIZE];


volatile uint8_t dataReady = 0;


//Can now turn this on and off to control motor
volatile uint8_t zMotorRunning = 0;
volatile uint8_t yMotorRunning = 0;
volatile uint8_t xMotorRunning = 0;

volatile bool rightOK = true;
volatile bool downOK = true;
volatile bool backOK = true;
uint8_t moveForward; // variables that read the store the pin states of the buttons
uint8_t moveBack;
uint8_t moveRight;
uint8_t moveLeft;
uint8_t movingDown = false;

double z_position = 0;
double y_position = 0;
double x_position = 0;

volatile uint8_t xStepState = 0;
volatile uint8_t yStepState = 0;
volatile uint8_t zStepState = 0;

float lastPrintTime = 0;

const int segments = 120;

volatile int32_t zPulseCount = 0;
volatile int32_t zTargetPulses = 0;

volatile int32_t xPulseCount = 0;
volatile int32_t xTargetPulses = 0;

volatile int32_t yPulseCount = 0;
volatile int32_t yTargetPulses = 0;

uint8_t calibrated = 0;

GPIO_PinState leftButtonState;
GPIO_PinState rightButtonState;
GPIO_PinState forwardButtonState;
GPIO_PinState backButtonState;

uint8_t resumed = 0;
uint8_t cancelled = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void SystemPower_Config(void);
static void MX_GPIO_Init(void);
static void MX_ICACHE_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM15_Init(void);
/* USER CODE BEGIN PFP */
void Calibrate();
static bool G94_RequestPosition(double *offsetX,
                                double *offsetY);

static bool G94_ParsePosition(const char *response,
                              double *offsetX,
                              double *offsetY);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* DWT-based microsecond delay (enable DWT first) */

/* Enable DWT cycle counter for microsecond delays */


static inline void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (HAL_RCC_GetHCLKFreq() / 1000000U) * us;
    while ((DWT->CYCCNT - start) < cycles) { __NOP(); }
}

/* Issue one STEP pulse on given pin */
static inline void step_pulse(GPIO_TypeDef* port, uint16_t pin)
{

	HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    delay_us(STEP_PULSE_US);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

void printPosition(double xpos, double ypos, double zpos) {
	char buffer[100];
	int len = snprintf(buffer, sizeof(buffer), "X: %.2f Y: %.2f Z: %.2f\r\n", xpos, ypos, zpos);
	if (len > 0 && len <sizeof(buffer))
	{
		HAL_UART_Transmit(&huart1, (uint8_t *)buffer, (uint16_t)len, 100);
	}

}
void line_move_xyz_mm(
    double dx,
    double dy,
    double dz,
    double feed_mm_min)
{
	double L = sqrt(dx*dx + dy*dy + dz*dz);
	if (L == 0.0) return;

	int32_t sx_total = (int32_t) llround(dx * STEPS_PER_MM);
	int32_t sy_total = (int32_t) llround(dy * STEPS_PER_MM);
	int32_t sz_total = (int32_t) llround(dz * STEPS_PER_MM);

    if (sx_total >=0){
    	HAL_GPIO_WritePin(X_DIR_PORT,X_DIR_PIN, RESET);
    }
    else
    {
    	HAL_GPIO_WritePin(X_DIR_PORT,X_DIR_PIN, SET);
    }

    if (sy_total >=0){
    	HAL_GPIO_WritePin(Y_DIR_PORT,Y_DIR_PIN, SET);
	}
	else
	{
		HAL_GPIO_WritePin(Y_DIR_PORT,Y_DIR_PIN, RESET);
	}

    if (sz_total >=0){
    	HAL_GPIO_WritePin(Z_DIR_PORT,Z_DIR_PIN, RESET);
    }
    else
    {
    	HAL_GPIO_WritePin(Z_DIR_PORT,Z_DIR_PIN, SET);
    }

    int32_t ax = llabs(sx_total); //abs of long integer
    int32_t ay = llabs(sy_total);
    int32_t az = llabs(sz_total);

    int32_t n_steps = ax;

    if (ay > n_steps)
        n_steps = ay;

    if (az > n_steps)
        n_steps = az;

    if (n_steps == 0) return;
    if (!isfinite(feed_mm_min) || feed_mm_min <= 0.0)
        return;
    /* Feed control: total time to traverse length L at feed F */
    double feed_mm_s = feed_mm_min / 60.0;
    double total_s = L / feed_mm_s;
    double step_interval_us = (total_s * 1e6) / n_steps;

    /* DDA accumulators */
    int32_t err_x = 0, err_y = 0, err_z = 0;
    int32_t x_steps = 0, y_steps = 0, z_steps = 0;

    for (int32_t i = 0; i < n_steps; ++i) {
        uint32_t t0 = DWT->CYCCNT;

        /* Decide stepping this tick */
        err_x += ax;
        err_y += ay;
        err_z += az;

        bool do_x = false, do_y = false, do_z = false;
        if (err_x >= n_steps) { err_x -= n_steps; do_x = true; }
        if (err_y >= n_steps) { err_y -= n_steps; do_y = true; }
        if (err_z >= n_steps) { err_z -= n_steps; do_z = true; }

        /* Pulse the axes that step this tick; simultaneous when both true */
        if (do_x) { step_pulse(X_STEP_PORT, X_STEP_PIN); x_steps += (sx_total>=0)?+1:-1; x_position +=  (sx_total >= 0) ? (1.0 / STEPS_PER_MM) : -(1.0 / STEPS_PER_MM);}
        if (do_y) { step_pulse(Y_STEP_PORT, Y_STEP_PIN); y_steps += (sy_total>=0)?+1:-1; y_position += (sy_total >= 0) ? (1.0 / STEPS_PER_MM) : -(1.0 / STEPS_PER_MM);}
        if (do_z) { step_pulse(Z_STEP_PORT, Z_STEP_PIN); z_steps += (sz_total>=0)?+1:-1; z_position +=  (sz_total >= 0) ? (1.0 / STEPS_PER_MM) : -(1.0 / STEPS_PER_MM);}
        if (HAL_GetTick() - lastPrintTime >= 1000)
		{
			lastPrintTime = HAL_GetTick();
			printPosition(x_position, y_position, z_position);
		}
        /* pace loop to match desired feed */
        uint32_t cycles_target = (uint32_t)((HAL_RCC_GetHCLKFreq()/1e6) * step_interval_us);
        while ((DWT->CYCCNT - t0) < cycles_target) { __NOP(); }
        delay_us(IDLE_US);
    }
}
//linear movement
void line_move_xy_mm(double x_mm, double y_mm,
                            double x1_mm, double y1_mm,
                            double feed_mm_min)
{
    double dx_mm = x1_mm - x_mm;  // distance between points in x
    double dy_mm = y1_mm - y_mm;  // distance betwen points in y
    double L = sqrt(dx_mm*dx_mm + dy_mm*dy_mm);
    if (L == 0.0) return;

    /* Convert total distance in x and y to travel into steps */
    int32_t sx_total = (int32_t) llround(dx_mm * STEPS_PER_MM);  //round to nearest integer
    int32_t sy_total = (int32_t) llround(dy_mm * STEPS_PER_MM);  //round to nearest integer


    /* Determine Direction of movement for each axis */
    if (sx_total >=0){
    	HAL_GPIO_WritePin(X_DIR_PORT,X_DIR_PIN, RESET);
    }
    else
    {
    	HAL_GPIO_WritePin(X_DIR_PORT,X_DIR_PIN, SET);
    }

    if (sy_total >=0){
    	HAL_GPIO_WritePin(Y_DIR_PORT,Y_DIR_PIN, SET);
	}
	else
	{
		HAL_GPIO_WritePin(Y_DIR_PORT,Y_DIR_PIN, RESET);
	}

    int32_t ax = llabs(sx_total); //abs of long integer
    int32_t ay = llabs(sy_total);
    // Determine the dominant axis based on which has the larger number of steps
    int32_t n_steps = (ax > ay) ? ax : ay;

    if (n_steps == 0) return;

    /* Feed control: total time to traverse length L at feed F */
    double feed_mm_s = feed_mm_min / 60.0;
    double total_s = L / feed_mm_s;
    double step_interval_us = (total_s * 1e6) / n_steps;

    /* DDA accumulators */
    int32_t err_x = 0, err_y = 0;
    int32_t x_steps = 0, y_steps = 0;

    for (int32_t i = 0; i < n_steps; ++i) {
        uint32_t t0 = DWT->CYCCNT;

        /* Decide stepping this tick */
        err_x += ax;
        err_y += ay;

        bool do_x = false, do_y = false;
        if (err_x >= n_steps) { err_x -= n_steps; do_x = true; }
        if (err_y >= n_steps) { err_y -= n_steps; do_y = true; }

        /* Pulse the axes that step this tick; simultaneous when both true */
        if (do_x) { step_pulse(X_STEP_PORT, X_STEP_PIN); x_steps += (sx_total>=0)?+1:-1; x_position +=  (sx_total >= 0) ? (1.0 / STEPS_PER_MM) : -(1.0 / STEPS_PER_MM);}
        if (do_y) { step_pulse(Y_STEP_PORT, Y_STEP_PIN); y_steps += (sy_total>=0)?+1:-1; y_position += (sy_total >= 0) ? (1.0 / STEPS_PER_MM) : -(1.0 / STEPS_PER_MM);}

        if (HAL_GetTick() - lastPrintTime >= 1000)
		{
			lastPrintTime = HAL_GetTick();
			printPosition(x_position, y_position, z_position);
		}
        /* pace loop to match desired feed */
        uint32_t cycles_target = (uint32_t)((HAL_RCC_GetHCLKFreq()/1e6) * step_interval_us);
        while ((DWT->CYCCNT - t0) < cycles_target) { __NOP(); }
        delay_us(IDLE_US);
    }
}

void draw_circle(double center_x, double center_y, double radius,double feed_mm_min)
{
    const int segments = 120;

    for (int i = 1; i <= segments; i++)
    {
        // Start at 180 degrees (left sude)

        double theta = M_PI + (2.0 * M_PI * i) / segments;

        double next_x = center_x + radius * cos(theta);

        double next_y = center_y + radius * sin(theta);

        line_move_xy_mm(x_position,y_position,next_x,next_y,feed_mm_min);
    }
}

void move_z_mm(double distance_mm)
{
    // Convert requested distance into number of step pulses
    int32_t steps =
        (int32_t)llround(fabs(distance_mm) * STEPS_PER_MM);

    if (steps == 0)
        return;

    // Set Z direction
    if (distance_mm >= 0)
    {
        // Positive Z = up
        HAL_GPIO_WritePin(Z_DIR_PORT, Z_DIR_PIN, GPIO_PIN_SET);
    }
    else
    {
        // Negative Z = down
        HAL_GPIO_WritePin(Z_DIR_PORT, Z_DIR_PIN, GPIO_PIN_RESET);
    }

    // Initialize motion
    zPulseCount = 0;
    zTargetPulses = steps;
    zStepState = false;

    // Make sure STEP starts LOW
    HAL_GPIO_WritePin(Z_STEP_PORT, Z_STEP_PIN, GPIO_PIN_RESET);

    // Tell timer interrupt to start generating Z pulses
    zMotorRunning = true;

    // Wait for interrupt to finish movement
    while (zMotorRunning)
    {

    }


    z_position += distance_mm;
}

static void move_x_mm(double distance_mm)
{
    // Convert distance into number of step pulses
    int32_t steps = (int32_t)llround(fabs(distance_mm) * STEPS_PER_MM);

    if (steps == 0)
        return;

    // Set x direction
    if (distance_mm >= 0)
    {
        // Positive X = right
        HAL_GPIO_WritePin(X_DIR_PORT, X_DIR_PIN, GPIO_PIN_RESET);
    }
    else
    {
        // Negative X = left
        HAL_GPIO_WritePin(X_DIR_PORT, X_DIR_PIN, GPIO_PIN_SET);
    }

    // Initialize motion
    xPulseCount = 0;
    xTargetPulses = steps;
    xStepState = false;

    // Make sure step starts LOW
    HAL_GPIO_WritePin(X_STEP_PORT, X_STEP_PIN, GPIO_PIN_RESET);

    // tells timer interrupt to start generating x pulses
    xMotorRunning = true;

    // Wait for interrupt to finish movement
    while (xMotorRunning)
    {

    }

    // Update position after movement finishes
    x_position += distance_mm;
}

static void move_y_mm(double distance_mm)
{
    // Convert requested distance into number of step pulses
    int32_t steps = (int32_t)llround(fabs(distance_mm) * STEPS_PER_MM);

    if (steps == 0)
        return;

    // Set Y direction
    if (distance_mm >= 0)
    {
        // Positive Y = backward?
        HAL_GPIO_WritePin(Y_DIR_PORT, Y_DIR_PIN, GPIO_PIN_SET);
    }
    else
    {
        // Negative Y = forward
        HAL_GPIO_WritePin(Y_DIR_PORT, Y_DIR_PIN, GPIO_PIN_RESET);
    }

    // Initialize motion
    yPulseCount = 0;
    yTargetPulses = steps;
    yStepState = false;

    // Make sure step starts LOW
    HAL_GPIO_WritePin(Y_STEP_PORT, Y_STEP_PIN, GPIO_PIN_RESET);


    yMotorRunning = true;

    // Wait for interrupt to finish movement
    while (yMotorRunning)
    {

    }

    // Update position after movement finishes
    y_position += distance_mm;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the System Power */
  SystemPower_Config();

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ICACHE_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_TIM6_Init();
  MX_TIM5_Init();
  MX_TIM15_Init();
  /* USER CODE BEGIN 2 */

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  DWT->CYCCNT = 0;

  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  //Start encoder timer
//  if (HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL) != HAL_OK)
//  {
//	  Error_Handler();
//  }
  // Initialize end-effector PWM and encoder
  if (EndEffector_Init() != HAL_OK)
  {
      Error_Handler();
  }

  __HAL_TIM_SET_COUNTER(&htim5, 0);

  //Start position timer
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
  {
      Error_Handler();
  }



  // Electromagnet inactive initially
  HAL_GPIO_WritePin(EAIN1_GPIO_Port, EAIN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(EAIN2_GPIO_Port, EAIN2_Pin, GPIO_PIN_RESET);

  //Set PWM to 0% duty cycle
  __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, 0);

  //PWM Generation

  if (HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1) != HAL_OK)
  {
	  Error_Handler();
  }


//
//  EndEffector_ResetEncoder();
//
//  EndEffector_MotorRun(true, 20);
//  HAL_Delay(200);
//  EndEffector_MotorStop();
//
//  int32_t forwardCount = EndEffector_GetEncoderCount();
//
//  HAL_Delay(1000);
//
//  EndEffector_ResetEncoder();
//
//  EndEffector_MotorRun(false, 20);
//  HAL_Delay(200);
//  EndEffector_MotorStop();
//
//  int32_t reverseCount = EndEffector_GetEncoderCount();
//
//  char message[];


  //Test serial output
//  while (1)
//  {
//      char message[] = "STM32 is running!\r\n";
//
//      HAL_UART_Transmit(&huart1,
//                        (uint8_t *)message,
//                        strlen(message),
//                        1000);
//
//      HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port,
//                         LED_GREEN_Pin);
//
//      HAL_Delay(1000);
//  }

  while (HAL_GPIO_ReadPin(A1_GPIO_Port, A1_Pin) == GPIO_PIN_SET)
  {
      leftButtonState =
          HAL_GPIO_ReadPin(A2_GPIO_Port, A2_Pin);

      forwardButtonState =
          HAL_GPIO_ReadPin(A4_GPIO_Port, A4_Pin);

      if (leftButtonState == GPIO_PIN_RESET)
      {
          HAL_GPIO_WritePin(X_DIR_PORT, X_DIR_PIN, GPIO_PIN_SET);
          xMotorRunning = 1;
      }
      else
      {
          xMotorRunning = 0;
      }
      //Moves bed backward (forward in assignment)
      if (forwardButtonState == GPIO_PIN_RESET)
      {
          HAL_GPIO_WritePin(Y_DIR_PORT, Y_DIR_PIN, GPIO_PIN_SET);
          yMotorRunning = 1;
      }
      else
      {
          yMotorRunning = 0;
      }

  // Stop both axes when RIGHT is pressed

  }
xMotorRunning = 0;
yMotorRunning = 0;



  while (calibrated == 0)
  {
	  //break;
	  Calibrate();

  }


  GCodeCommand command;
  GCodeArcPlan plan;

  GCodePosition current = {
      x_position,
      y_position,
      z_position
  };

  // Parse G-code
  GCodeStatus status =
      GCode_Parse("G02 X-2 Y-2 I-2 J0 F300", &command);

  // Plan the arc
  if (status == GCODE_OK)
  {
      status = GCode_PlanArc(
          &command,
          &current,
          &plan);
  }

  if (status == GCODE_OK)
  {
      // Keep disabled until points have been verified
      const bool enableMotionTest = true;

      for (uint32_t i = 1; i <= plan.segments; i++)
      {
          GCodePosition nextPoint;

          // Calculate the next point along the arc
          status = GCode_ArcPoint(
              &plan,
              i,
              &nextPoint);

          if (status != GCODE_OK)
              break;

          // Print the planned destination
          printPosition(nextPoint.x,
                        nextPoint.y,
                        nextPoint.z);

          if (enableMotionTest)
          {
              // Prevent TIM6 and the DWT step generator
              // from commanding X/Y simultaneously
              if (xMotorRunning || yMotorRunning)
                  break;

              // Move from the actual recorded position
              // to the next point on the arc
              line_move_xy_mm(
                  x_position,
                  y_position,
                  nextPoint.x,
                  nextPoint.y,
                  plan.feedRate);
          }
      }

      if (enableMotionTest)
      {
          // Print final recorded machine position
          printPosition(x_position,
                        y_position,
                        z_position);
      }
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
xMotorRunning = 0;
yMotorRunning = 0;



  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_0;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLMBOOST = RCC_PLLMBOOST_DIV4;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 1;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLLVCIRANGE_1;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Power Configuration
  * @retval None
  */
static void SystemPower_Config(void)
{
  HAL_PWREx_EnableVddIO2();

  /*
   * Disable the internal Pull-Up in Dead Battery pins of UCPD peripheral
   */
  HAL_PWREx_DisableUCPDDeadBattery();

  /*
   * Switch to SMPS regulator instead of LDO
   */
  if (HAL_PWREx_ConfigSupply(PWR_SMPS_SUPPLY) != HAL_OK)
  {
    Error_Handler();
  }
/* USER CODE BEGIN PWR */
/* USER CODE END PWR */
}

/**
  * @brief ICACHE Initialization Function
  * @param None
  * @retval None
  */
static void MX_ICACHE_Init(void)
{

  /* USER CODE BEGIN ICACHE_Init 0 */

  /* USER CODE END ICACHE_Init 0 */

  /* USER CODE BEGIN ICACHE_Init 1 */

  /* USER CODE END ICACHE_Init 1 */

  /** Enable instruction cache in 1-way (direct mapped cache)
  */
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ICACHE_Enable() != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ICACHE_Init 2 */

  /* USER CODE END ICACHE_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 64-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 499;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 63;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 499;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM15 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM15_Init(void)
{

  /* USER CODE BEGIN TIM15_Init 0 */

  /* USER CODE END TIM15_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM15_Init 1 */

  /* USER CODE END TIM15_Init 1 */
  htim15.Instance = TIM15;
  htim15.Init.Prescaler = 0;
  htim15.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim15.Init.Period = 3199;
  htim15.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim15.Init.RepetitionCounter = 0;
  htim15.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim15) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim15, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim15) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim15, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim15, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim15, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM15_Init 2 */

  /* USER CODE END TIM15_Init 2 */
  HAL_TIM_MspPostInit(&htim15);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, EAIN2_Pin|EAIN1_Pin|D4_Pin|D2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, D5_Pin|D3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, LED_RED_Pin|D1_Pin|D0_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, AIN1_Pin|AIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_BUTTON_Pin */
  GPIO_InitStruct.Pin = USER_BUTTON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_BUTTON_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : EAIN2_Pin EAIN1_Pin D4_Pin D2_Pin */
  GPIO_InitStruct.Pin = EAIN2_Pin|EAIN1_Pin|D4_Pin|D2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : A4_Pin A2_Pin */
  GPIO_InitStruct.Pin = A4_Pin|A2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : A1_Pin */
  GPIO_InitStruct.Pin = A1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(A1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : A3_Pin */
  GPIO_InitStruct.Pin = A3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(A3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : D8_Pin */
  GPIO_InitStruct.Pin = D8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(D8_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : D5_Pin D3_Pin */
  GPIO_InitStruct.Pin = D5_Pin|D3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : D10_Pin D9_Pin */
  GPIO_InitStruct.Pin = D10_Pin|D9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_RED_Pin D1_Pin D0_Pin */
  GPIO_InitStruct.Pin = LED_RED_Pin|D1_Pin|D0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_GREEN_Pin */
  GPIO_InitStruct.Pin = LED_GREEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GREEN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : AIN1_Pin AIN2_Pin */
  GPIO_InitStruct.Pin = AIN1_Pin|AIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_BLUE_Pin */
  GPIO_InitStruct.Pin = LED_BLUE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_BLUE_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  HAL_NVIC_SetPriority(EXTI12_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI12_IRQn);

  HAL_NVIC_SetPriority(EXTI13_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI13_IRQn);

  HAL_NVIC_SetPriority(EXTI14_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI14_IRQn);

  HAL_NVIC_SetPriority(EXTI15_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void Calibrate()
{
	switch(calState)
	{
	case CAL_Z_UP:
		move_z_mm(0.0);
		calState = CAL_X_RIGHT;
		break;

	case CAL_X_RIGHT:
		HAL_GPIO_WritePin(X_DIR_PORT, X_DIR_PIN, GPIO_PIN_RESET);
	    xTargetPulses = 0;
		xMotorRunning = 1;

		if (rightOK == false)
		{
			xMotorRunning = 0;
			calState = CAL_X_LEFT;
		}
		break;

	case CAL_X_LEFT:
		move_x_mm(-110.0);
		calState = CAL_Y_FORWARD;
		break;

	case CAL_Y_FORWARD:
		HAL_GPIO_WritePin(Y_DIR_PORT, Y_DIR_PIN, GPIO_PIN_RESET);
		yTargetPulses = 0;
		yMotorRunning = 1;
		if (backOK == false)
		{
			yMotorRunning = 0;
			calState = CAL_Y_BACKWARD;
			//HAL_Delay(5000);
		}
		break;
	case CAL_Y_BACKWARD:

		move_y_mm(195.0);
		calState = CAL_Z_DOWN;
		break;

	case CAL_Z_DOWN:
		HAL_GPIO_WritePin(Z_DIR_PORT, Z_DIR_PIN, GPIO_PIN_RESET);
	    zTargetPulses = 0;
		zMotorRunning = 1;
		if (downOK == false)
		{
			zMotorRunning = 0;
			calState = CAL_POSITIONING;

		}
		break;

	case CAL_POSITIONING:
		move_z_mm(3.0);
		move_x_mm(30);
		z_position = 0;
		y_position = 0;
		x_position = 0;
		calState = CAL_WAIT;
		break;

	case CAL_WAIT:
		HAL_Delay(5000);
		calState = CAL_DONE;
		break;
	case CAL_DONE:
		calibrated = 1;
		break;
	}
}

bool GCode_ExecuteLine(const char *line)
{
	GCodeCommand command;
	GCodeStatus status = GCode_Parse(line, &command);
	if (status != GCODE_OK)
	{
		return false;
	}
	GCodePosition current = {x_position, y_position, z_position};
	//Handles all cases for this project
    switch (command.number)
    {
        case 0:
            // Rapid positioning (implement separately)
            return false;

        case 1:
        {
            GCodeLinearPlan plan;

            status = GCode_PlanLinear(
                &command,
                &current,
                &plan);

            if (status != GCODE_OK)
                return false;

            if (xMotorRunning || yMotorRunning || zMotorRunning)
                return false;

            // Validate travel limits before moving.

            if (command.has_z)
                return false;

            line_move_xy_mm(
                current.x,
                current.y,
                plan.target.x,
                plan.target.y,
                plan.feedRate);

            return true;
        }

        case 2:
        {
            // G02 clockwise circular movement
            GCodeArcPlan plan;

            status = GCode_PlanArc(
                &command,
                &current,
                &plan);

            if (status != GCODE_OK)
                return false;

            if (xMotorRunning || yMotorRunning || zMotorRunning)
                return false;

            // Before automatic execution, validate every
            // interpolation point against the machine's limits.

            for (uint32_t i = 1; i <= plan.segments; i++)
            {
                GCodePosition nextPoint;

                status = GCode_ArcPoint(
                    &plan,
                    i,
                    &nextPoint);

                if (status != GCODE_OK)
                    return false;

                // Movement starts from the recorded
                // position reached by the previous segment.

                line_move_xy_mm(
                    x_position,
                    y_position,
                    nextPoint.x,
                    nextPoint.y,
                    plan.feedRate);
            }

            return true;
            break;
        }

        case 94:
            // Request camera position from myRIO
        {
            double offsetX;
            double offsetY;

            if (!G94_RequestPosition(&offsetX, &offsetY))
            {
                // Communication or parsing failed
                return false;
            }

            char buffer[100];

            int len = snprintf(buffer, sizeof(buffer),
                "Camera Offset: X%.2f Y%.2f\r\n",
                offsetX,
                offsetY);

            if (len > 0 && len < (int)sizeof(buffer))
            {
                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)buffer,
                    (uint16_t)len,
                    1000);
            }

            // Communication successful, but alignment
            // has not yet been verified or corrected.
            return false;
            break;
        }



        case 95:
            // Bolt insertion
            break;

        case 96:
            // Electromagnet OFF
            break;

        case 97:
            // Electromagnet ON
            break;

        case 98:
            // Rotate and descend
            break;

        case 99:
            // Lower Z to proximity sensor
            break;

        default:
            return false;
    }
    return false;

}

static bool G94_RequestPosition(double *offsetX,
                         double *offsetY)
{

    if (offsetX == NULL || offsetY == NULL)
        return false;

    const char request[] = "SEND POSITION";

    // Send request to myRIO
    if (HAL_UART_Transmit(
            &huart2,
            (uint8_t *)request,
            sizeof(request) - 1,
            1000) != HAL_OK)
    {
        return false;
    }

    char response[40];
    uint32_t index = 0;

    uint32_t startTime = HAL_GetTick();
    bool started = false;

    // Wait for response, with an overall timeout
    while (HAL_GetTick() - startTime < 12000)
    {
        uint8_t received;

        HAL_StatusTypeDef result = HAL_UART_Receive(&huart2, &received, 1, 100);
        if (result != HAL_OK)
            continue;

        // Ignore anything before the start of a packet
        if (!started)
        {
            if (received != 'X')
                continue;

            started = true;
        }

        // Newline marks end of response
        if (received == '\n')
        {
            response[index] = '\0';

            return G94_ParsePosition(response, offsetX, offsetY);
        }

        // Ignore carriage returns
        if (received == '\r')
            continue;

        // Prevent buffer overflow
        if (index >= sizeof(response) - 1)
            return false;

        response[index++] = (char)received;
    }

    return false;  // Response timed out
}


//Parses the relative position and returns the results
static bool G94_ParsePosition(const char *response,
                              double *offsetX,
                              double *offsetY)
{
    if (response == NULL ||
        offsetX == NULL ||
        offsetY == NULL)
    {
        return false;
    }

    // Response must begin with X
    if (*response != 'X')
        return false;

    char *end;

    // Convert X portion to double
    double x = strtod(response+1, &end);

    if (end == response + 1 || *end != 'Y' || !isfinite(x))
    {
        return false;
    }

    // Convert Y portion to double
    const char *yStart = end + 1;

    double y = strtod(yStart, &end);

    if (end == yStart ||*end != '\0' || !isfinite(y))
    {
        return false;
    }

    *offsetX = x;
    *offsetY = y;

    return true;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        dataReady = 1;
    }
}

void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(GPIO_Pin);

  if (GPIO_Pin == D8_Pin){ //Vertical slide sensor
	  downOK = false;
	  zMotorRunning = 0;
	  HAL_GPIO_WritePin(Z_STEP_PORT, Z_STEP_PIN, GPIO_PIN_RESET);
  }
  else if (GPIO_Pin == D9_Pin){ //Back slide sensor
	  backOK = false;
	  yMotorRunning = 0;
	  HAL_GPIO_WritePin(Y_STEP_PORT, Y_STEP_PIN, GPIO_PIN_RESET);
  }
  else if (GPIO_Pin == D10_Pin){ //Horizontal slide sensor
	  rightOK = false;
	  xMotorRunning = 0;
	  HAL_GPIO_WritePin(X_STEP_PORT, X_STEP_PIN, GPIO_PIN_RESET);
  }
//  else if (GPIO_Pin == A1_Pin) //Process interrupt to pause movement on right button
//  {
//	  if (calibrated)
//	  {
//		  while (!resumed && !cancelled)
//		  {
//
//		  }
//	  }
//  }
  else if (GPIO_Pin == A2_Pin)
  {
	  if (calibrated)
	  {
		  resumed = 1;
	  }
  }
  else if (GPIO_Pin == A4_Pin)
  {
	  if (calibrated)
	  {
		  cancelled = 1;
	  }
  }

}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM17 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
	if (htim->Instance == TIM6)
	{
        // X motor
        if (xMotorRunning)
        {
            xStepState = !xStepState;

            HAL_GPIO_WritePin(X_STEP_PORT, X_STEP_PIN, xStepState ? GPIO_PIN_SET : GPIO_PIN_RESET
            );

            if (xStepState)
            {
            	xPulseCount++;
            }
            else if (xPulseCount >= xTargetPulses && xTargetPulses > 0)
            {
                xMotorRunning = 0;
            }
        }
        else
        {
            xStepState = 0;
            HAL_GPIO_WritePin(X_STEP_PORT, X_STEP_PIN, GPIO_PIN_RESET);
        }

        // Y motor
        if (yMotorRunning)
        {
            yStepState = !yStepState;

            HAL_GPIO_WritePin(Y_STEP_PORT, Y_STEP_PIN,yStepState ? GPIO_PIN_SET : GPIO_PIN_RESET);

            if (yStepState)
            {
                yPulseCount++;
            }
            else if (yPulseCount >= yTargetPulses && yTargetPulses > 0)
            {
                yMotorRunning = 0;
            }
        }
        else
        {
            yStepState = 0;
            HAL_GPIO_WritePin(Y_STEP_PORT, Y_STEP_PIN, GPIO_PIN_RESET);
        }

        // Z motor
        if (zMotorRunning)
        {
            zStepState = !zStepState;

            HAL_GPIO_WritePin(
                Z_STEP_PORT, Z_STEP_PIN,zStepState ? GPIO_PIN_SET : GPIO_PIN_RESET);

            if (zStepState)
            {
                zPulseCount++;
            }
            else if (zPulseCount >= zTargetPulses && zTargetPulses > 0)
            {
                zMotorRunning = 0;
            }
        }
        else
        {
            zStepState = 0;
            HAL_GPIO_WritePin(Z_STEP_PORT, Z_STEP_PIN, GPIO_PIN_RESET);
        }
    }
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM17)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
