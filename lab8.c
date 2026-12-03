/*
 * Arty A7-100 Robot Lab -- Student Starter
 * Vivado / Vitis 2025.2, MicroBlaze, standalone BSP
 *
 * Hardware:
 *   JA: Pmod MAXSONAR (AXI UART Lite, 9600 baud)
 *   JC: Pmod DHB1 (AXI GPIO, 8 bits)
 *   JD: PmodLS1 (AXI GPIO, 4 inputs; S1 and S4 used)
 *   USB: AXI UART Lite (115200 baud)
 *
 * STUDENT TASKS:
 *   1. Confirm hardware addresses in the Vivado Address Editor.
 *   X 2. Implement read_light_sensors().
 *   3. Implement poll_sonar() to parse MAXSONAR messages.
 *   4. Implement motor_set() and motor_stop().
 *   5. Implement line_follow_step() and obstacle detection.
 *
 * SAFETY: Test with the wheels raised. The starter never enables motors.
 */

#include "xil_types.h"
#include "xil_io.h"
#include "xuartlite_l.h"
#include "sleep.h"

/* Replace EACH example address with its assigned address in Vivado.
 * MOTOR_GPIO_BASE was previously 0x40000000 in the lab prototype.
 * Check all values after rebuilding/exporting your XSA.
 */
#define USB_UART_BASE    ((UINTPTR)0x40600000U) /* VERIFY */
#define SONAR_UART_BASE  ((UINTPTR)0x40610000U) /* VERIFY */
#define LS1_GPIO_BASE    ((UINTPTR)0x41200000U) /* VERIFY */
#define MOTOR_GPIO_BASE  ((UINTPTR)0x40000000U) /* VERIFY */

/* AXI GPIO channel 1 register offsets */
#define GPIO_DATA_OFFSET 0x00U
#define GPIO_TRI_OFFSET  0x04U

/* PmodLS1 on JD: S1 -> GPIO[0], S4 -> GPIO[3] */
#define LS1_S1_BIT 0U //Front left wheel
#define LS1_S4_BIT 3U //Front right wheel

/* Pmod DHB1 on JC -- check these against your XDC */
#define MOTOR1_EN_BIT  0U
#define MOTOR1_DIR_BIT 1U
#define MOTOR2_EN_BIT  4U
#define MOTOR2_DIR_BIT 5U
#define MOTOR_GPIO_INPUT_MASK 0xCCU /* Encoder signals are inputs */

/* Verify these on the robot with the wheels raised */
#define LINE_LEVEL   1U   /* value a sensor reads when it is over the line */
#define M1_FORWARD   1U   /* DIR value that drives motor 1 forward */
#define M2_FORWARD   1U   /* DIR value that drives motor 2 forward */

typedef struct {
    u8 s1;
    u8 s4;
} LightSensors;

typedef struct {
    u32 distance_inches;
    u8 valid;
} SonarReading;

/* Provided: simple UART console output, no printf configuration needed. */
static void serial_char(char c)
{
    if (c == '\n') {
        XUartLite_SendByte(USB_UART_BASE, (u8)'\r');
    }
    XUartLite_SendByte(USB_UART_BASE, (u8)c);
}

static void serial_text(const char *message)
{
    while (*message != '\0') {
        serial_char(*message++);
    }
}

/* TODO 1: Read the PmodLS1 AXI GPIO DATA register.
 * Extract the bits for S1 and S4, and return them in the structure.
 * Use Xil_In32() and the LS1 definitions above.
 */
//LightSensors function completed by Micah Livingston
static LightSensors read_light_sensors(void) 
{
    LightSensors result = {0U, 0U};

    /* TODO: Read real sensor values here. */
    //Read gpio data register
    //STILL NEED TO VERIFY IN VIVADO
    u32 data = Xil_In32(LS1_GPIO_BASE + GPIO_DATA_OFFSET);

    //extract s1 and s4
    result.s1 = (u8)((data >> LS1_S1_BIT) & 0x1U);
    result.s4 = (u8)((data >> LS1_S4_BIT) & 0x1U);

    return result;
}

/* TODO 2: Nonblocking MAXSONAR receiver.
 * The sonar streams messages of the form 'R' + 3 digits + '\r'.
 * Parse bytes from the sonar UART receiver and return a new reading
 * with valid=1 only after a complete, well-formed message arrives.
 * Returning valid=0 means no complete new reading yet.
 */
 //completed by Micah Livingston
static SonarReading poll_sonar(void) 
{
    SonarReading result = {0U, 0U};

    /* TODO: Read incoming UART bytes and parse a complete record.
    * You will likely need static parser state across calls. */
    
    static u32 inches = 0U;
    static u8 digit_count = 0U;
    static u8 receiving = 0U;

    //while loop for receiving sonar
    while (!XUartLite_IsReceiveEmpty(SONAR_UART_BASE)) {

        //receive character by character
        u8 byte = XUartLite_RecvByte(SONAR_UART_BASE);

        //if first byte valid -> receiving
        if (byte == 'R'){
            inches = 0U;
            digit_count = 0U;
            receiving = 1U;
        } 
        else if (receiving && byte >= '0' && byte <= '9' && digit_count < 3u) //if receiving & digit value 
        {
            //shift last input left and add new bytes inches
            inches = (inches * 10U) + (byte - '0');
            digit_count++;
        }
        else if (receiving && byte == '\r' && digit_count == 3) //if message is over
        {
            //message over -> update values
            result.distance_inches = inches;
            result.valid = 1U;

            //reset receiving value
            receiving = 0;
            return result;
        } 
        else 
        {
            receiving = 0U;
        }
    }

    return result;
}

/* TODO 3: Implement motor control with AXI GPIO.
 * Inputs: direction and enable for each motor (each 0 or 1).
 * The DHB1 EN and DIR controls are on MOTOR1_EN_BIT etc.
 * Stop motors BEFORE changing directions. Do not write encoder bits.
 */
static void motor_stop();
static void motor_set(u8 motor1_enable, u8 motor1_direction, u8 motor2_enable, u8 motor2_direction) // Collin Kierce
{
    
    /* Force each argument to a single bit (0 or 1) */
    u32 m1_en  = motor1_enable    & 1U;
    u32 m1_dir = motor1_direction & 1U;
    u32 m2_en  = motor2_enable    & 1U;
    u32 m2_dir = motor2_direction & 1U;

    /* Read current output state, ignoring encoder input bits */
    u32 current = Xil_In32(MOTOR_GPIO_BASE + GPIO_DATA_OFFSET)
                  & ~(u32)MOTOR_GPIO_INPUT_MASK;

    u32 cur_m1_dir = (current >> MOTOR1_DIR_BIT) & 1U;
    u32 cur_m2_dir = (current >> MOTOR2_DIR_BIT) & 1U;

    /* Safety: if either direction is changing, stop BEFORE changing it */
    if ((m1_dir != cur_m1_dir) || (m2_dir != cur_m2_dir)) {
        motor_stop();
        usleep(1000U);  /* brief pause so the H-bridge settles */
    }

    /* Build the new output word from scratch (only output bits) */
    u32 data = (m1_en  << MOTOR1_EN_BIT)  |
               (m1_dir << MOTOR1_DIR_BIT) |
               (m2_en  << MOTOR2_EN_BIT)  |
               (m2_dir << MOTOR2_DIR_BIT);

    Xil_Out32(MOTOR_GPIO_BASE + GPIO_DATA_OFFSET, data);

    /* TODO: Compose the output word and write GPIO DATA. */
}

/* TODO 4: Implement a proper motor stop. */
static void motor_stop(void) // Collin Kierce
{
    u32 data = Xil_In32(MOTOR_GPIO_BASE + GPIO_DATA_OFFSET);

    /* Clear only the enable bits; leave DIR bits and encoder bits alone */
    data &= ~((1U << MOTOR1_EN_BIT) | (1U << MOTOR2_EN_BIT));

    Xil_Out32(MOTOR_GPIO_BASE + GPIO_DATA_OFFSET, data);
    /* TODO: Disable both motors through the MOTOR GPIO DATA register. */
}

/* TODO 5: Implement the decision-making logic.
 * - Determine which light-sensor state means 'on the line'.
 * - Decide how to steer based on S1 and S4.
 * - If a valid sonar distance indicates an obstacle, stop.
 * - Use motor_set() and motor_stop() when implemented.
 */
static void line_follow_step(LightSensors light, SonarReading sonar) // Collin Kierce
{

    //obstacle-avoidance alg
    if(sonar.valid && (sonar.distance_inches <= 12U)){
        motor_stop();
        return;
    }

    // Line following alg
    u8 left_on_line  = (light.s1 == LINE_LEVEL);
    u8 right_on_line = (light.s4 == LINE_LEVEL);

    if (!left_on_line && !right_on_line) {
        /* Line is between the sensors: drive straight */
        motor_set(1U, M1_FORWARD, 1U, M2_FORWARD);
    }
    else if (left_on_line && !right_on_line) {
        /* Line drifting under the left sensor: steer left */
        motor_set(0U, M1_FORWARD, 1U, M2_FORWARD);
    }
    else if (!left_on_line && right_on_line) {
        /* Line drifting under the right sensor: steer right */
        motor_set(1U, M1_FORWARD, 0U, M2_FORWARD);
    }
    else {
        /* Both sensors on the line: intersection or end marker */
        motor_stop();
    }
}

int main(void)
{
    SonarReading latest_sonar = {0U, 0U};
    LightSensors light;

    /* Motor safety: write disabled outputs before changing direction.
     * Verify MOTOR_GPIO_BASE and physical wiring before running.
     */
    Xil_Out32(MOTOR_GPIO_BASE + GPIO_DATA_OFFSET, 0U);
    Xil_Out32(MOTOR_GPIO_BASE + GPIO_TRI_OFFSET,
              MOTOR_GPIO_INPUT_MASK);

    //LS1 pins configured as inputs
    Xil_Out32(LS1_GPIO_BASE + GPIO_TRI_OFFSET, 0xFU);

    serial_text("\n=== Arty Robot Lab Starter ===\n");
    serial_text("Complete the TODO functions to enable robot behavior.\n");
    

    while (1) {
        SonarReading new_sonar = poll_sonar();
        if (new_sonar.valid != 0U) {
            latest_sonar = new_sonar;
        }

        light = read_light_sensors();
        line_follow_step(light, latest_sonar);

        /* Starting control-loop interval; students may tune this. */
        usleep(10000U);
    }
}
