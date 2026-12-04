/*
▪  * Team Id:           CB#3486 / eYRC#3486
▪  * Author List:        Sumair Izhaan, Mohammad Shakib,  Sami Nawab
▪  * Filename:          main.c
▪  * Theme:             CropDrop Bot

▪  * Functions:
						●      isempty, isfull, peek, pop, push,
						●      Left_Motor_Stop, Left_Motor_Forward, Left_Motor_Reverse,
						●      Right_Motor_Stop, Right_Motor_Forward, Right_Motor_Reverse,
						●      NormalizeReflectance,
						●      get_line_error, get_line_errorblack,
						●      drive_motors,
						●      HAL_TIM_PeriodElapsedCallback,
						●      Electromagnet_On, Electromagnet_Off,
						●      HAL_GPIO_EXTI_Callback,
						●      HAL_TIM_IC_CaptureCallback,
						●      Read_Color_Frequency,
						●      ShowBoxColor,
						●      reset_pid,
						●      BlinkWhiteLED,
						●      box_detect,
						●      dropBox
▪  * Global Variables:
						●      float kpb, kib, kdb
						●      float kpw, kiw, kdw
						●      int MAX_SPEED, MIN_SPEED
						●      volatile float derivative_error
						●      volatile int pid_on
						●      volatile float last_error
						●      volatile float integral
						●      volatile float pid_correction
						●      volatile float current_error
						●      float last_pid_error
						●      static uint32_t turn_start_time
						●      volatile uint16_t sensor_values[5]
						●      float outer_left, left, center, right, outer_right
						●      float outer_leftb, leftb, centerb, rightb, outer_rightb
						●      uint16_t white_maxW[5], black_minW[5]
						●      uint16_t white_maxB[5], black_minB[5]
						●      uint32_t capture1, capture2
						●      uint8_t captureDone
						●      uint32_t frequency
						●      uint8_t led_active
						●      volatile uint8_t box_detected
						●      volatile uint8_t boxpicked
						●      uint8_t drop
						●      uint8_t junction
						●      uint8_t end
						●      uint8_t box_count
						●      uint8_t box_color
						●      uint32_t r, g, b
						●      RobotState current_state
						●      int MAXSIZE
						●      int stack[3]
						●      int top
 */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include<stdio.h>
#include <stdlib.h>
#include<math.h>
#include<string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
float kpb = 75.0f;
float kib = 0.0f;
float kdb = 120.0f;
float kpw = 80.0f;
float kiw = 0.0f;
float kdw = 100.0f;

int MAX_SPEED = 240;
int MIN_SPEED = 60;
volatile float derivative_error= 0.0f;
volatile int pid_on=1;
volatile float last_error;
volatile uint8_t reverse =0;
int TURNR=0;
uint8_t turn_end=0;
uint8_t IN_TURN_90=0;
int  go_forward=200;
int skipbox=0;
volatile float integral;
static uint32_t turn_start_time = 0;
float last_pid_error = 0.0f;
//for IR sensor
volatile uint16_t sensor_values[5];
float outer_left, left, center, right, outer_right;
float outer_leftb, leftb, centerb, rightb, outer_rightb;
//Turn speed
#define TURN_SPEED 190

// FOR WHITE LINE
uint16_t white_maxW[5] = {3900, 3900, 3950, 3600, 3900};
uint16_t black_minW[5] = {2000, 2500, 2400, 2100, 2300};
// FOR BLACK LINE
uint16_t white_maxB[5] = {3950, 3950, 3950, 3950, 3950};
uint16_t black_minB[5] = {2200, 2900, 2900, 2350, 2800};

uint32_t capture1 = 0, capture2 = 0;
uint8_t  captureDone = 0;
uint32_t frequency = 0;
uint8_t led_active=0;
uint8_t volatile box_detected=0;
uint8_t volatile boxpicked=0;
uint8_t drop=0;
uint8_t junction=0;
uint8_t junctionW=0;
uint8_t end=0;
uint8_t no_180=0;
uint8_t box_count=0;
int timer=0;
uint8_t box_color=0;
uint32_t r, g, b;
int box_picking_time=0;
int total_time_spent_during_box_pickup=0;
uint32_t reverse_start_tick=0;
#define REVERSE_BLIND_MS  400

typedef enum {

	STATE_LINE_FOLLOW,
	STATE_TURN_R,
	STATE_TURN_L,
	STATE_TURN_LB,
	STATE_TURN_RB,
	STATE_FOLLOWB,
	STATE_JUNCTION,
	STATE_TURN_180W,
	STATE_TURN_180B,
	STATE_RECOVERING_90,
	STATE_TURN_180W_RED,
	STATE_JUNCTIONW,
} RobotState;

typedef enum {
	BOX_UNKNOWN,
	BOX_RED,
	BOX_GREEN,
	BOX_CLEAR,
	BOX_BLUE
} BoxColor;

//Creating Stack for priority color pick up logic
/*
▪ Function Name: Stack Functions (isempty, isfull, push, pop, peek)

▪ Logic:
    These functions together manage a stack using an array
    and a variable called "top".

    - isempty() checks if nothing is stored.
    - isfull() checks if no more space is available.
    - push() adds a new element at the top.
    - pop() removes the top element.
    - peek() only looks at the top element without removing it.

    The top variable increases when pushing
    and decreases when popping.
    the stack is used to store
    the box color order and compare it
    with detected box color.

▪ Example Call:
    push(4);
   peek();
    pop();
 */
int MAXSIZE = 3;
int stack[3];
int top = -1;

int isempty(){
	if(top == -1)
		return 1;
	else
		return 0;
}

int isfull(){
	if(top == MAXSIZE)
		return 1;
	else
		return 0;
}

int peek(){
	return stack[top];
}


void pop(){
	if(!isempty()) {
		top = top - 1;
	}
}


void push(int data){
	if(!isfull()) {
		top = top + 1;
		stack[top] = data;
	}
}

void ShowBoxColor(BoxColor c);
RobotState current_state = STATE_LINE_FOLLOW;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
//Motor Direction
/*
▪ Function Name: Left_Motor_Stop, Left_Motor_Forward, Left_Motor_Reverse,
                 Right_Motor_Stop, Right_Motor_Forward, Right_Motor_Reverse

▪ Input:
    speed – PWM value (0–255), used only in Forward and Reverse functions

▪ Output:
    No return value

▪ Logic:
    These functions are used to control the movement of the robot's motors
    using PWM signals from Timer 2.

    There are two motors:
    → Left motor uses TIM_CHANNEL_1 and TIM_CHANNEL_2
    → Right motor uses TIM_CHANNEL_3 and TIM_CHANNEL_4

    For each motor:

    1. Stop:
       Both PWM channels are set to 0.
       This removes power from the motor and stops it immediately.

    2. Forward:
       One channel receives the PWM speed value,
       and the other channel is set to 0.
       This makes current flow in one direction,
       causing the motor to rotate forward.

    3. Reverse:
       The opposite channel receives the PWM speed value,
       while the first channel is set to 0.
       This reverses current flow,
       making the motor rotate backward.

    The speed parameter controls how fast the motor rotates.
    Higher PWM value → Higher speed.
    Lower PWM value → Slower speed.

    These functions are essential for:
    → Robot movement
    → Line following
    → Turning
    → Stopping at junctions

▪ Example Call:
    Left_Motor_Forward(255);
    Right_Motor_Reverse(150);
    Left_Motor_Stop();
 */
void Left_Motor_Stop(void)
{
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
}

void Left_Motor_Forward(uint8_t speed)
{
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, speed);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
}

void Left_Motor_Reverse(uint8_t speed)
{
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, speed);
}
void Right_Motor_Stop(void)
{
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
}

void Right_Motor_Forward(uint8_t speed)
{
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, speed);
}

void Right_Motor_Reverse(uint8_t speed)
{
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, speed);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
}

//IR sensor Reflectance

/*
▪ Function Name: NormalizeReflectance
▪ Input:     adc_value (raw ADC reading from IR sensor), black_min (minimum ADC value for black surface), white_max (maximum ADC value for white surface)
▪ Output:    Normalized reflectance value (0-100 float) where 0=black, 100=white
▪ Logic:     Clamps ADC value between black_min and white_max, then applies linear normalization formula:
            (adc_value - black_min) / (white_max - black_min) * 100
            This converts raw ADC readings to consistent 0-100 reflectance scale across all sensors
▪ Example Call:   NormalizeReflectance(sensor_values[i], black_minW[i], white_maxW[i]);
 */
float NormalizeReflectance(uint16_t adc_value, uint16_t black_min, uint16_t white_max)
{
	if (adc_value < black_min) {
		adc_value = black_min;
	}
	if (adc_value > white_max) {
		adc_value = white_max;
	}
	return ((float)(adc_value - black_min) / (white_max - black_min)) * 100.0f;
}

// ERROR CALCULATION FOR WHITE LINE


/*
▪ Function Name: get_line_error
▪ Input:      No direct input parameters.
▪ Output:     Returns a float value representing the line position error.
▪ Logic:

    This function calculates how far the robot is from the center of the line.
   working ;
    1. It initializes:
       - weighted_sum to calculate line position
       - total_weight to normalize readings
       - active_sensors to check if any sensor sees the line

    2. It loops through all 5 sensors:
       - Each sensor reading is normalized between black and white values.
       - The normalized value is treated as a "weight".
       - If weight is greater than 50, that sensor is considered active.
       - The position of each sensor is represented by (i - 2):
             Leftmost sensor → -2
             Center sensor   → 0
             Rightmost sensor → +2

       - weighted_sum += weight × sensor_position
       - total_weight += weight

    3. If no sensors detect the line:
       - It checks the previous error (last_error).
       - If robot was moving right → return +3 (force right correction)
       - If robot was moving left  → return -3 (force left correction)
       - Otherwise → return 0
       This prevents the robot from losing the line completely.

    4. If sensors detect the line:
       - It calculates current position:
             current_pos = weighted_sum / total_weight
       - This gives a continuous error value.
       - The value is stored in last_error.
       - Then it returns current_pos.

    Interpretation of returned value:
       0     → Line is centered
       +ve   → Line is towards right
       -ve   → Line is towards left

    This error value is later used in the PID
    to adjust motor speeds.

▪ Example Call:
    float error = get_line_error();
 */
float get_line_error() {
	float weighted_sum = 0.0f;
	float total_weight = 0.0f;
	int active_sensors = 0;



	for (int i = 0; i < 5; i++) {
		float reading = NormalizeReflectance(sensor_values[i], black_minW[i], white_maxW[i]);
		float weight = reading;
		if (weight > 50.0f) {
			active_sensors++;
		}
		weighted_sum += weight * (i - 2);
		total_weight += weight;
	}



	if (active_sensors == 0) {
		if (last_error > 1.2f) return 3.0f;
		else if (last_error <-1.2f) return -3.0f;
		else return 0.0 ;
	}

	float current_pos = weighted_sum / total_weight;
	last_error = current_pos;

	return current_pos;
}

// ERROR CALCULATION FOR BLACK LINE

/*
▪ Function Name: get_line_errorblack
▪ Input:     No direct input parameters.
▪ Output:    Returns a float value representing the line position error.
▪ Logic:

    This function calculates the position error when the robot
    is following a BLACK line.

    working:

    1. It initializes:
       - weighted_sum used to calculate line position
       - total_weight used to normalize the result
       - active_sensors counts how many sensors detect the line

    2. It loops through all 5 sensors:
       - Each sensor value is normalized using black and white calibration values.
       - Since this is black line detection, the logic is inverted:
             weight = 100 - reading
         This makes darker values (black line) produce higher weights.
       - If weight is greater than 60, that sensor is considered active.
       - Each sensor has a position value (i - 2):
             Leftmost sensor  → -2
             Center sensor    → 0
             Rightmost sensor → +2

       - weighted_sum += weight × sensor_position
       - total_weight += weight

    3. After looping:
       - It calculates the current line position using:
             current_pos = weighted_sum / (total_weight + 0.01)

       - 0.01 is added to prevent division by zero
         in case total_weight becomes 0.

    4. The calculated position is stored in last_error
       and then returned.

    Meaning of returned value:
       0     → Line is centered
       +ve   → Line is towards right
       -ve   → Line is towards left

    This error value is used in the PID
    to adjust motor speed and keep the robot on the line.

▪ Example Call:
    float error = get_line_errorblack();
 */
float get_line_errorblack() {


	float weighted_sum = 0.0f;
	float total_weight = 0.0f;
	int active_sensors = 0;
	for (int i = 0; i < 5; i++) {
		float reading = NormalizeReflectance(sensor_values[i], black_minB[i], white_maxB[i]);
		float weight = 100.0f - reading;
		if (weight > 60.0f) {
			active_sensors++;
		}
		weighted_sum += weight * (i - 2);
		total_weight += weight;
	}
	float current_pos = weighted_sum / (total_weight+0.01);
	last_error = current_pos;
	return current_pos;
}


/*
▪ Function Name: drive_motors
▪ Input:     pid_output (PID controller output), error (current line error from get_line_error())
▪ Output:    None (void) - Directly drives left/right motors via PWM
▪ Logic:     1. Calculate dynamic base speed: MAX_SPEED - |error| * 150 (slows on curves)
             2. Apply differential drive: left = base + pid_output, right = base - pid_output
             3. Clamp motor values to [-255, +255] PWM range
             4. Convert to motor direction + speed: Forward/Reverse calls based on sign
             5. Adaptive speed ensures stability during sharp turns while maintaining speed on straights path
▪ Example Call:   drive_motors(pid_correction, current_error); // Called after PID calculation
 */
void drive_motors(float pid_output, float error)
{
	int dynamic_speed = MAX_SPEED;

	dynamic_speed = MAX_SPEED - (int)(fabsf(error) * 150);
	if(current_state==STATE_FOLLOWB){
		dynamic_speed = MAX_SPEED;
	}
	if (dynamic_speed < MIN_SPEED)
		dynamic_speed = MIN_SPEED;

	float left  = dynamic_speed + pid_output;
	float right = dynamic_speed - pid_output;

	if (left > 255) left = 255;
	if (left < -255) left = -255;

	if (right > 255) right = 255;
	if (right < -255) right = -255;


	if (left >= 0)
		Left_Motor_Forward((uint8_t)left);
	else
		Left_Motor_Reverse((uint8_t)(-left));

	if (right >= 0)
		Right_Motor_Forward((uint8_t)right);
	else
		Right_Motor_Reverse((uint8_t)(-right));
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile float pid_correction = 0.0f;
volatile float current_error = 0.0f;
/*
▪ Function Name: HAL_TIM_PeriodElapsedCallback
▪ Input:     htim (TIM4 timer handle pointer)
▪ Output:    None
▪ Logic:    TIM4 interrupt handler for PID control :
            1. State based line error calculation (black/white line following)
            2. PID computation with fixed dt=0.01125s:
               - P = Kp * current_error
               - I = Ki * integral
               - D = Kd * (current_error - last_pid_error) / dt
            3. Immediately applies pid_correction to motors via drive_motors()
            4. Updates all PID state variables for next cycle
▪ Example Call:   Automatically triggered by TIM4 period elapsed
 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	// Check if TIM4 triggered the interrupt
	if (htim->Instance == TIM4)
	{ float KP=0;
	float KD=0;
	float KI=0;
	if(pid_on==1)

	{	// 1. Calculate Error from IR sensors
		if(current_state == STATE_FOLLOWB) {
			KP=kpb;
			KD=kdb;
			KI=kib;
			current_error = get_line_errorblack();
		}
		else { KP=kpw;
		KD=kdw;
		KI=kiw;
		current_error = get_line_error();
		}



		// 2. PID Calculation (dt = 0.01s)
		float dt = 0.01125f;
		float P = KP * current_error;

		integral += current_error * dt;
		if(integral > 50) integral = 50;
		if(integral < -50) integral = -50;
		derivative_error=(current_error - last_error) / dt;
		float D = KD * derivative_error;
		last_error = current_error;

		pid_correction = P + (KI * integral) + D;

		// 3. Update PWM Outputs
		drive_motors(pid_correction, current_error);
	}
	}


}
//ELECTROMAGNET+IR SENSOR OBJECT DETECTION

/*
▪ Function Name: Electromagnet_On
▪ Input:     None
▪ Output:    None
▪ Logic:    Sets PA4 GPIO pin HIGH (GPIO_PIN_SET) to activate electromagnet
            Used in box picking
▪ Example Call:   Electromagnet_On();
 */
void Electromagnet_On() {
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
}
/*
▪ Function Name: Electromagnet_Off
▪ Input:     None
▪ Output:    None
▪ Logic:    Sets PA4 GPIO pin LOW (GPIO_PIN_SET) to de-activate electromagnet
            Used in box dropping
▪ Example Call:   Electromagnet_Off();
 */
void Electromagnet_Off() {
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
}

/*
▪ Function Name: HAL_GPIO_EXTI_Callback
▪ Input:     GPIO_Pin (interrupt pin identifier)
▪ Output:    None (void)
▪ Logic:    External interrupt handler for PA15 (box detect):
            - Triggers only on FALLING edge (GPIO_PIN_RESET)
            - If box not already picked (boxpicked == 0), sets box_detected = 1
            - Activates status LED (led_active = 1)
            - Used for box detection and pick up through electromagnet,
            Instead of checking again and again in while loop whether the box is detected or not we make a interrupt
            based logic so that electromagnet and color sensor will only ON when box is detected
▪ Example Call:   Automatically triggered by PA15 falling edge interrupt
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if (GPIO_Pin == GPIO_PIN_15)
	{
		if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET)
		{	if (boxpicked==0)
			box_detected=1;
		led_active = 1;

		HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
		}
	}
}
// Color sensor ON
/*
▪ Function Name: HAL_TIM_IC_CaptureCallback
▪ Input:     htim (timer handle pointer)
▪ Output:    None (void)
▪ Logic:    Input capture interrupt for frequency measurement:
            1st capture (captureDone==0): Stores first timer value (capture1)
            2nd capture (captureDone==1): Calculates period = |capture2 - capture1|
            Frequency = 1MHz / period (handles timer overflow with 0xFFFF wraparound)
            Sets captureDone=2 to complete measurement cycle
▪ Example Call:   Automatically triggered by timer input capture events
 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
	{
		if (captureDone == 0)
		{
			capture1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
			captureDone = 1;
		}
		else if (captureDone == 1)
		{
			capture2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

			if (capture2 > capture1)
				frequency = 1000000 / (capture2 - capture1);
			else
				frequency = 1000000 / ((0xFFFF - capture1) + capture2);

			captureDone = 2;
		}
	}
}
/*
▪ Function Name: Read_Color_Frequency
▪ Input:     s2, s3 (TCS3200 color sensor pins: 0=LOW, 1=HIGH)
▪ Output:    Color frequency
▪ Logic:    TCS3200 color sensor frequency reader:
            1. Sets S2/S3 pins (PB14/PB15) to select color filter (R,G,B,Clear)
            2. Resets captureDone flag for input capture measurement
            3. Waits max 50ms for 2 input capture events (frequency measurement)
            4. Returns measured frequency from global 'frequency' variable
            S2/S3 combinations: 00=Red, 01=Blue, 11=Green
▪ Example Call:   r = Read_Color_Frequency(GPIO_PIN_RESET, GPIO_PIN_RESET);
 */
uint32_t Read_Color_Frequency(uint8_t s2, uint8_t s3)
{

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, s2);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, s3);
	frequency=0;
	captureDone = 0;

	uint32_t start_wait = HAL_GetTick();


	while (captureDone < 2) {
		if ((HAL_GetTick() - start_wait) > 50) {
			return 0;
		}
	}
	return frequency;
}
/*
▪ Function Name: ShowBoxColor
▪ Input:     c (BoxColor enum: BOX_RED, BOX_GREEN, BOX_BLUE)
▪ Output:    None (void)
▪ Logic:    RGB LED indicator for detected box color:
            1. All LEDs ON initially (PC6, PC8, PC9 = HIGH)
            2. Switch turns OFF specific LED for color indication:
               - BOX_RED:   PC6 OFF (Red LED)
               - BOX_GREEN: PC8 OFF (Green LED)
               - BOX_BLUE:  PC9 OFF (Blue LED)
            3. Sets global box_color variable (1=Red, 2=Green, 3=Blue)
▪ Example Call:   ShowBoxColor(BOX_RED);
 */
void ShowBoxColor(BoxColor c)
{
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);

	switch (c) {
	case BOX_RED:
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
		box_color=1;
		break;
	case BOX_GREEN:
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
		box_color=2;
		break;
	case BOX_BLUE:
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
		box_color=3;
		break;
	case BOX_CLEAR:
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
		break;
	default:
		break;
	}
}

/*
▪ Function Name: reset_pid
▪ Input:     None
▪ Output:    None (void)
▪ Logic:    Resets all PID controller state variables to initial values:
            - last_pid_error = 0 (clears previous error memory)
            - integral = 0 (clears accumulated integral term to prevent windup)
            Used before starting new line following session or after major track changes
▪ Example Call:   reset_pid();
 */
void reset_pid(void) {
	last_pid_error = 0;
	integral = 0;
}
/*
▪ Function Name: BlinkWhiteLED
▪ Input:     None
▪ Output:    None (void)
▪ Logic:    Blinks all 3 RGB LEDs (PC6, PC8, PC9) twice for white light:
            1. All LEDs ON (SET): White light, 1000ms delay
            2. All LEDs OFF (RESET): 1000ms delay
            3. Repeats 2 times
            Used as completion indicator
▪ Example Call:   BlinkWhiteLED();
 */
void BlinkWhiteLED(void) {
	for (int i = 0; i < 10; i++) {

		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);
		HAL_Delay(1000);

		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
		HAL_Delay(1000);
	}
}
int box_detect(){
	box_picking_time=HAL_GetTick();

	if(end!=3)
		HAL_Delay(30); //  To stabilize robot
	pid_on = 0;
	Left_Motor_Stop();
	Right_Motor_Stop();
	int red_votes=0, green_votes=0, blue_votes=0;
	for(int i=0; i<5; i++){
		// Red color frequency
		r = Read_Color_Frequency(GPIO_PIN_RESET, GPIO_PIN_RESET);
		HAL_Delay(20); // Delay for sensor filter stabilization

		// Blue color frequency
		b = Read_Color_Frequency(GPIO_PIN_RESET, GPIO_PIN_SET);
		HAL_Delay(20);

		// Green color frequency
		g = Read_Color_Frequency(GPIO_PIN_SET, GPIO_PIN_SET);
		HAL_Delay(20);
		if(r > g && r > b) red_votes++;
		else if(g > r && g > b) green_votes++;
		else if(b > r && b > g) blue_votes++;

	}

	if(red_votes >= 3) {
		ShowBoxColor(BOX_RED);
	}
	else if(green_votes >= 1) {
		ShowBoxColor(BOX_GREEN);
	}
	else if (blue_votes >= 3) {
		ShowBoxColor(BOX_BLUE);
		box_color=3;
	}else{
		ShowBoxColor(BOX_CLEAR);
	}
	box_count++;
	HAL_Delay(500);
	// Checking if the detected box matches the top of stack for box pick up
	if(box_color != 0 && stack[top] == box_color) {
		Electromagnet_On();
		HAL_Delay(500);
		boxpicked = 1;
		box_detected = 0;
		junction = 0;
		junctionW=0;
		pid_on = 1;
		reset_pid();
		total_time_spent_during_box_pickup=HAL_GetTick()-box_picking_time;
		if(no_180==0){
			if(end==5){
				pid_on = 0;
				Left_Motor_Reverse(200);
				Right_Motor_Reverse(200);
				HAL_Delay(200);
				pid_on = 1;
			}
			current_state = STATE_TURN_180W;
		}
		else if(IN_TURN_90==1){
			return 0;
		}

		else {
			current_state= STATE_LINE_FOLLOW;
		}

	}
	else{
		ShowBoxColor(BOX_CLEAR);
		led_active = 0;
		box_detected = 0;
		pid_on = 1;
		skipbox=HAL_GetTick();

		__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_15);
	}

return 0;
}
//DROPBOX CONDITIONS

/*
▪ Function Name: dropBox
▪ Input:     None
▪ Output:    None (void)
▪ Logic:    Box delivery sequence for task completion:
            1. Disables PID control (pid_on = 0)
            2. Stops both motors immediately
            3. Disables EXTI15_10 interrupt (box detection)
            4. Turns OFF electromagnet to release box
            5. Increments completion counter (end++) for task5b condition for dropping box only for 2 times
            6. Blinks white LEDs for visual confirmation
            7. Resets task state flags (drop, boxpicked, led_active)
            8. Transitions to 180° turn state for next action
▪ Example Call:   dropBox(); // Called when box delivery zone reached
 */
void dropBox(void) {
	pid_on=0;
	Left_Motor_Stop();
	Right_Motor_Stop();
	HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
	Electromagnet_Off();
	HAL_Delay(500);
	end++;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
	drop = 0;
	skipbox=0;
	total_time_spent_during_box_pickup=0;
	junctionW=0;
	box_count=0;
	boxpicked = 0;
	led_active =0;
	no_180=0;
	pop();
	if(end==3 || end==6){
		push(2);
		push(3);
		push(1);
	}
	current_state = STATE_TURN_180B;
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

	/* Configure the system clock */
	SystemClock_Config();

	/* USER CODE BEGIN SysInit */

	/* USER CODE END SysInit */

	/* Initialize all configured peripherals */
	MX_GPIO_Init();
	MX_DMA_Init();
	MX_USART2_UART_Init();
	MX_ADC1_Init();
	MX_TIM2_Init();
	MX_TIM3_Init();
	MX_TIM4_Init();
	/* USER CODE BEGIN 2 */

	//Motor Start
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

	HAL_TIM_Base_Start_IT(&htim4);
	//IR sensor
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)sensor_values, 5);
	//Color sensor
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
	HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);

	//priority logic for color pick up
	/*
	  	  Priority:
	  	  1. red
	  	  2. blue
	  	  3. green

	  	  we use box_color variable to check whether that box color matches with our priority color for pick up
	 */
	push(2);
	push(3);
	push(1);
	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1)
	{

		outer_left  = NormalizeReflectance(sensor_values[0], black_minW[0], white_maxW[0]);
		left        = NormalizeReflectance(sensor_values[1], black_minW[1], white_maxW[1]);
		center      = NormalizeReflectance(sensor_values[2], black_minW[2], white_maxW[2]);
		right       = NormalizeReflectance(sensor_values[3], black_minW[3], white_maxW[3]);
		outer_right = NormalizeReflectance(sensor_values[4], black_minW[4], white_maxW[4]);
		outer_leftb  = NormalizeReflectance(sensor_values[0], black_minB[0], white_maxB[0]);
		leftb        = NormalizeReflectance(sensor_values[1], black_minB[1], white_maxB[1]);
		centerb      = NormalizeReflectance(sensor_values[2], black_minB[2], white_maxB[2]);
		rightb       = NormalizeReflectance(sensor_values[3], black_minB[3], white_maxB[3]);
		outer_rightb = NormalizeReflectance(sensor_values[4], black_minB[4], white_maxB[4]);

		switch (current_state) {


		case STATE_LINE_FOLLOW: {
			if(HAL_GetTick() - skipbox >= 800){
				HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
			}
			//Line switching from white to black
			if (outer_leftb > 85 && outer_rightb > 85 &&(centerb < 20 || rightb < 20 || leftb < 20))  {
				reset_pid();
				current_state = STATE_FOLLOWB;
				break;
			}

			//when box is detected, calling box_detect() function to determine box color
			if(box_detected == 1 && boxpicked == 0) {
				if(end==3){
					pid_on=0;
						Left_Motor_Reverse(200);
							Right_Motor_Reverse(200);
							HAL_Delay(80);
				}
				box_detect();
				}
			else {

				if( outer_left>90 && left>90 && center>70 && right<50 && current_state != STATE_TURN_L) //left turn detection
				{
					pid_on=0;


					current_state = STATE_TURN_L;
					break;


				}
				if( outer_left<20  && center>70 && right>70 && outer_right>90&& current_state != STATE_TURN_R) //right turn detection
				{

					current_state = STATE_TURN_R;
					break;

				}
				if(end==9&&(HAL_GetTick() - timer > 6500)&&(center>90 &&right>60 && left>60 && outer_left<30 && outer_right<30))
								{
									pid_on=0;
									Left_Motor_Stop();
									Right_Motor_Stop();
									BlinkWhiteLED();
									HAL_Delay(30000);
									break;
								}
				//As the  red box is at the corner of turn we need special state for picking it up
				if( ((center>90 &&right>60 && left>60 && outer_left<30 && outer_right<30)
						))
				{
					current_state = STATE_JUNCTIONW;
					break;

				}
				// condition for end of the run
//				if((HAL_GetTick() - timer > 6500)&& (center>90 &&right>70 && left>70 && outer_left<20 && outer_right<20))
//				{
//					pid_on=0;
//					Left_Motor_Stop();
//					Right_Motor_Stop();
//					BlinkWhiteLED();
//					HAL_Delay(30000);
//					break;
//				}

				if((HAL_GetTick() - timer == 6500)){
					junctionW=0;

				}
			}
			if(pid_on==0){
				pid_on=1;
			}

			break;
		}


		case STATE_FOLLOWB: {
			pid_on=1;

			//Switching condition from black to white line following
			if(outer_left<40 && outer_right<40&&(center>70 || right >70 || left> 70)) {
				pid_on = 1;
				reset_pid();
				timer= HAL_GetTick();
				HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);//enabling box detect interrupt
				current_state =  STATE_LINE_FOLLOW ;
				break;

			}
			//checking for junction
			if(((leftb<20.0f && centerb<10.0f) || (centerb<10.0f && rightb<20.0f )) && (outer_leftb >60 || outer_rightb > 60)&&junction<3  &&drop==0)
			{
				current_state =STATE_JUNCTION;
				break;
			}
			//checking for drop point
			if(((leftb<30.0f && centerb<30.0f&& outer_leftb>80 && outer_rightb>80)||(centerb<30.0f&& rightb<30.0f && outer_leftb>80&& outer_rightb>80)) && drop ==1&& boxpicked==1){
				Left_Motor_Forward(200);
				Right_Motor_Forward(200);
				HAL_Delay(150);
				dropBox();
				break;
			}
			break;


		}
		//
		case STATE_RECOVERING_90:
		{


			if (turn_start_time == 0){
				IN_TURN_90=1;
				total_time_spent_during_box_pickup=0;
				turn_start_time = HAL_GetTick();
			}
			if (HAL_GetTick() - turn_start_time >= 140)
				HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
//			if(end==6){
//				go_forward=1800;
//			}
//			else go_forward=450;
			//taking turn
			if (turn_end==0 && ((HAL_GetTick() - turn_start_time)-total_time_spent_during_box_pickup) >= 340)// pid stabalizes the bot after 180 turn for 300ms
			{	pid_on = 0;

			Right_Motor_Forward(200);
		    Left_Motor_Reverse(50);
			}
			else if(turn_end==0) {
				pid_on=1;

			}
			// box detection
			if(box_detected == 1 && boxpicked == 0){
				reverse=0;
//				Left_Motor_Stop();
//				Right_Motor_Stop();
				Left_Motor_Forward(200);
				Right_Motor_Forward(200);
				HAL_Delay(20);
				box_detect();

				TURNR=1;


			}
			//reverse
		    if (reverse==1 &&( HAL_GetTick() - reverse_start_tick) < 600) {
		    	pid_on=0;
							        Left_Motor_Reverse(200);
							        Right_Motor_Reverse(195);

							    }

		    if(TURNR==1){
		   							        	reverse_start_tick = 0;
		   							        	turn_end=0;
		   							        	current_state = STATE_LINE_FOLLOW;
		   							        	break;
		   							        }

				if(reverse==0 &&((HAL_GetTick() - turn_start_time)-total_time_spent_during_box_pickup) >= 500){
				if((center>90 && left<20&& outer_right<20 )) {

					pid_on=1;

                    turn_end=1;
					if (reverse_start_tick == 0)
					reverse_start_tick=HAL_GetTick();

					 if(end==2){
						 if((HAL_GetTick()-reverse_start_tick >= 200))
							 reverse=1;
					 }
					 else{
						 Left_Motor_Forward(230);
						 Right_Motor_Forward(230);
						 turn_start_time = 0;
						 TURNR=0;
						 IN_TURN_90=0;
						 box_count=0;
					current_state = STATE_LINE_FOLLOW;
					 }
					break;

				}

				}



			break;


		}
		// Left turn for white line
		case STATE_TURN_L: {

			pid_on=0;


			if (turn_start_time == 0) {
				turn_start_time = HAL_GetTick();
			}

			// In-place rotation
			Right_Motor_Forward(200);
			Left_Motor_Reverse(100);

			// Stop after turn
			if (HAL_GetTick() - turn_start_time >= 100) {

				if((center>90 && left<20&& outer_right<20 )|| (HAL_GetTick() - turn_start_time >= 350)) {
					Left_Motor_Forward(230);
					Right_Motor_Forward(230);
					turn_start_time = 0;
					current_state = STATE_LINE_FOLLOW;
					break;


				}
			}

			break;
		}
		// Right turn for white line
		case STATE_TURN_R: {

			pid_on=0;


			if (turn_start_time == 0) {
				turn_start_time = HAL_GetTick();
			}

			// In-place rotation
			Right_Motor_Reverse(80);
			Left_Motor_Forward(240);

			// Stop after turn
			if (HAL_GetTick() - turn_start_time >= 100) {

				if((center>90 && left<20&& outer_right<20 )|| (HAL_GetTick() - turn_start_time >= 350)) {
					Left_Motor_Forward(230);
					Right_Motor_Forward(230);
					turn_start_time = 0;
					current_state = STATE_LINE_FOLLOW;
					break;


				}
			}

			break;
		}
		//right turn for black line
		case STATE_TURN_RB:{

			pid_on=0;


			if (turn_start_time == 0) {
				turn_start_time = HAL_GetTick();
			}

			// In-place rotation
			Right_Motor_Reverse(100);
			Left_Motor_Forward(200);

			// Stop after turn
			if (HAL_GetTick() - turn_start_time >= 100) {

				if((centerb<20 && leftb>80&& outer_rightb>80 )|| (HAL_GetTick() - turn_start_time >= 350)) {
					Left_Motor_Forward(230);
					Right_Motor_Forward(230);
					turn_start_time = 0;
					pid_on = 1;
					current_state = STATE_FOLLOWB;
					break;


				}
			}

			break;
		}
		//left turn for black line
		case STATE_TURN_LB:{

			pid_on=0;


			if (turn_start_time == 0) {
				turn_start_time = HAL_GetTick();
			}

			// In-place rotation
			Left_Motor_Reverse(100);
			Right_Motor_Forward(200);

			// Stop after turn
			if (HAL_GetTick() - turn_start_time >= 300) {

				if((centerb<20 && leftb>80&& outer_rightb>80 )|| (HAL_GetTick() - turn_start_time >= 350)) {
//					Left_Motor_Forward(230);
//					Right_Motor_Forward(230);
					pid_on = 1;
					turn_start_time = 0;
					current_state = STATE_FOLLOWB;
					break;


				}
			}

			break;
		}
		// Determines turn according to box color and junction number
		case STATE_JUNCTION: {
			pid_on=0;
			if(boxpicked==1 ) {
				if(junction==0 && box_color==1) {

					drop=1;
					current_state=STATE_TURN_RB;
					break;
				}
				if(junction==1 && box_color==3) {
					drop=1;
					current_state=STATE_TURN_LB;
					break;
				}
				if(junction==2 && box_color==2) {
					drop=1;
					current_state=STATE_TURN_RB;
					break;
				}
			}
			// determines returning turns after dropbox
			if(boxpicked==0) {
				if(junction==0) {
					current_state=STATE_TURN_LB;
					break;
				}
				if(junction==1 ) {
					current_state=STATE_TURN_RB;
					junction=3;
					break;
				}
				if(junction==2 ) {
					current_state=STATE_TURN_LB;
					junction=3;
					break;
				}
			}
			Left_Motor_Forward(240);
			Right_Motor_Forward(240);
			HAL_Delay(200);
			junction++;       // junction is incremented after crossing it.
			reset_pid();
			current_state=STATE_FOLLOWB;
			break;
		}
		// for 180 turn on whiteline
		case STATE_TURN_180W: {

			if (turn_start_time == 0) {
				pid_on = 0;
				turn_start_time = HAL_GetTick();
			}
			Left_Motor_Forward(TURN_SPEED);
			Right_Motor_Reverse(TURN_SPEED);
			if (HAL_GetTick() - turn_start_time >= 300) {
				center= NormalizeReflectance(sensor_values[2], black_minW[2], white_maxW[2]);
				left = NormalizeReflectance(sensor_values[1], black_minW[1], white_maxW[1]);
				outer_right = NormalizeReflectance(sensor_values[4], black_minW[4], white_maxW[4]);
				if((center>90 && left<20&& outer_right<20) ||(center>90 &&right>70 && left>70 && outer_left<30 && outer_right<30)|| (HAL_GetTick() - turn_start_time >= 580)) {
					Right_Motor_Forward(TURN_SPEED);
					Left_Motor_Reverse(TURN_SPEED);
					HAL_Delay(20);
					turn_start_time = 0;
					reset_pid();
					pid_on = 1;
					current_state = STATE_LINE_FOLLOW;
					break;


				}
			}
			break;
		}
		// special case for red box at supply zone
		case STATE_TURN_180W_RED:{

			if (turn_start_time == 0) {
				pid_on = 0;
				turn_start_time = HAL_GetTick();
			}

			Left_Motor_Forward(TURN_SPEED);
			Right_Motor_Reverse(TURN_SPEED);
			if (HAL_GetTick() - turn_start_time >= 300) {
				center= NormalizeReflectance(sensor_values[2], black_minW[2], white_maxW[2]);
				left = NormalizeReflectance(sensor_values[1], black_minW[1], white_maxW[1]);
				outer_right = NormalizeReflectance(sensor_values[4], black_minW[4], white_maxW[4]);
				if((center>90 && left<20&& outer_right<20)|| (HAL_GetTick() - turn_start_time >= 680)) {
					Right_Motor_Forward(TURN_SPEED);
					Left_Motor_Reverse(TURN_SPEED);
					HAL_Delay(20);
					turn_start_time = 0;
					reset_pid();
					pid_on = 1;
					current_state = STATE_RECOVERING_90;
					break;
				}
			}
			break;
		}
		// 180 turn for blackline
		case STATE_TURN_180B: {

			if (turn_start_time == 0) {
				pid_on = 0;
				turn_start_time = HAL_GetTick();
			}
			Right_Motor_Forward(TURN_SPEED);
			Left_Motor_Reverse(TURN_SPEED);
			if (HAL_GetTick() - turn_start_time >= 300) {
				int centerb= NormalizeReflectance(sensor_values[2], black_minB[2], white_maxB[2]);
				int leftb = NormalizeReflectance(sensor_values[1], black_minB[1], white_maxB[1]);
				int outer_rightb = NormalizeReflectance(sensor_values[4], black_minB[4], white_maxB[4]);
				if((centerb<50&& leftb>70 && outer_rightb>70)|| (HAL_GetTick() - turn_start_time >= 550)) {
					Left_Motor_Forward(TURN_SPEED);
					Right_Motor_Reverse(TURN_SPEED);
					HAL_Delay(20);
					turn_start_time = 0;
					reset_pid();
					pid_on = 1;
					current_state = STATE_FOLLOWB;
					break;
				}
			}
			break;
		}
		case STATE_JUNCTIONW: {
					// determines returning turns after dropbox
					if(boxpicked==0) {

						if(junctionW==1) {
							pid_on=0;
							Right_Motor_Forward(240);
							Left_Motor_Forward(240);
							HAL_Delay(160);
							no_180=1;

							current_state = STATE_TURN_180W_RED;
							break;
						}

					}

					Left_Motor_Forward(255);
					Right_Motor_Forward(255);
					HAL_Delay(200);
					junctionW=1;       // junction is incremented after crossing it.
					reset_pid();
					current_state=STATE_LINE_FOLLOW;
					break;
				}
		}

	}


	/* USER CODE END WHILE */

	/* USER CODE BEGIN 3 */
}
/* USER CODE END 3 */
/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
	RCC_OscInitTypeDef RCC_OscInitStruct = {0};
	RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
	RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
	RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
	RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
			|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
	{
		Error_Handler();
	}
	PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
	PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
	if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void)
{

	/* USER CODE BEGIN ADC1_Init 0 */

	/* USER CODE END ADC1_Init 0 */

	ADC_ChannelConfTypeDef sConfig = {0};

	/* USER CODE BEGIN ADC1_Init 1 */

	/* USER CODE END ADC1_Init 1 */

	/** Common config
	 */
	hadc1.Instance = ADC1;
	hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
	hadc1.Init.ContinuousConvMode = ENABLE;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.NbrOfConversion = 5;
	if (HAL_ADC_Init(&hadc1) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_10;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_11;
	sConfig.Rank = ADC_REGULAR_RANK_2;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_12;
	sConfig.Rank = ADC_REGULAR_RANK_3;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_8;
	sConfig.Rank = ADC_REGULAR_RANK_4;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_9;
	sConfig.Rank = ADC_REGULAR_RANK_5;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN ADC1_Init 2 */

	/* USER CODE END ADC1_Init 2 */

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

	TIM_MasterConfigTypeDef sMasterConfig = {0};
	TIM_OC_InitTypeDef sConfigOC = {0};

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 72-1;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 255;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */
	HAL_TIM_MspPostInit(&htim2);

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

	TIM_MasterConfigTypeDef sMasterConfig = {0};
	TIM_IC_InitTypeDef sConfigIC = {0};

	/* USER CODE BEGIN TIM3_Init 1 */

	/* USER CODE END TIM3_Init 1 */
	htim3.Instance = TIM3;
	htim3.Init.Prescaler = 0;
	htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim3.Init.Period = 65535;
	htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
	sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
	sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
	sConfigIC.ICFilter = 0;
	if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM3_Init 2 */

	/* USER CODE END TIM3_Init 2 */

}

/**
 * @brief TIM4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM4_Init(void)
{

	/* USER CODE BEGIN TIM4_Init 0 */

	/* USER CODE END TIM4_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	/* USER CODE BEGIN TIM4_Init 1 */

	/* USER CODE END TIM4_Init 1 */
	htim4.Instance = TIM4;
	htim4.Init.Prescaler = 7199;
	htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim4.Init.Period = 49;
	htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
	{
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM4_Init 2 */

	/* USER CODE END TIM4_Init 2 */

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
	if (HAL_UART_Init(&huart2) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN USART2_Init 2 */

	/* USER CODE END USART2_Init 2 */

}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void)
{

	/* DMA controller clock enable */
	__HAL_RCC_DMA1_CLK_ENABLE();

	/* DMA interrupt init */
	/* DMA1_Channel1_IRQn interrupt configuration */
	HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOA, Electromagnet_Pin|LD2_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOB, S0_Pin|S1_Pin|S2_Pin|S3_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOC, RED_Pin|GREEN_Pin|BLUE_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin : B1_Pin */
	GPIO_InitStruct.Pin = B1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : Electromagnet_Pin LD2_Pin */
	GPIO_InitStruct.Pin = Electromagnet_Pin|LD2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pins : S0_Pin S1_Pin S2_Pin S3_Pin */
	GPIO_InitStruct.Pin = S0_Pin|S1_Pin|S2_Pin|S3_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/*Configure GPIO pins : RED_Pin GREEN_Pin BLUE_Pin */
	GPIO_InitStruct.Pin = RED_Pin|GREEN_Pin|BLUE_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pin : Box_detect_Pin */
	GPIO_InitStruct.Pin = Box_detect_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(Box_detect_GPIO_Port, &GPIO_InitStruct);

	/* EXTI interrupt init*/
	HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

	/* USER CODE BEGIN MX_GPIO_Init_2 */

	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
