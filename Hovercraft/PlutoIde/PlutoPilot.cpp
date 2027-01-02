// Do not remove the include below
#include "PlutoPilot.h"

/**
 * Configures Pluto's receiver mode.
 * AUX channel configurations for ELRS:
 * ARM mode      : Rx_AUX1, range 1300 to 2100 (2-pos switch)
 * ANGLE mode    : Rx_AUX2, range 1300 to 2100 (3-pos switch: mid+high = ANGLE, low = ACRO)
 * MAG mode      : Rx_AUX3, range 1500 to 2100
 * DEV mode      : Rx_AUX4, range 1500 to 2100
 * ALT HOLD / THROTTLE mode : Rx_AUX5, range 1500 to 2100
 *                            (2-pos switch: low = THROTTLE mode, high = ALT HOLD mode)
 */
void plutoRxConfig ( void ) {
  // Receiver mode: Uncomment one line matching your setup.
  Receiver_Mode ( Rx_ESP );    // Onboard ESP
  // Receiver_Mode ( Rx_CAM );    // WiFi CAMERA
  // Receiver_Mode ( Rx_PPM );    // PPM based
  // Receiver_Mode ( Rx_ELRS );      // ExpressLRS (CRSF) on USART1
}

// Hovercraft: M5 and M8 lift it, M6 and M7 push and steer it.
//
// Developer Mode ON  : lift fans at full power.
// Developer Mode OFF : all four fans stop.
// Pitch forward      : both thrust fans, forward.
// Pitch back         : no thrust, the craft coasts. There is no reverse.
// Roll right / left  : left / right thrust fan faster, turns right / left.
//
// Keep ARM off. While armed, the drone code drives these four motors.
#define LIFT_1       M5
#define LIFT_2       M8
#define THRUST_LEFT  M6    // counter-clockwise
#define THRUST_RIGHT M7    // clockwise

#define LIFT_ON   2000    // lift power in Developer Mode, 1000 to 2000
#define MOTOR_OFF 1000

#define CENTRE_ZONE 20    // stick movement ignored on each side of 1500
#define LOOP_MS     20    // how often plutoLoop runs, in milliseconds

// If roll feels reversed (stick right turns left), set to -1
#define ROLL_SIGN ( +1 )    // or -1
// If pitch feels reversed (stick back goes forward), set to -1
#define PITCH_SIGN ( +1 )    // or -1

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // M5 to M8 are set up by the firmware
  setUserLoopFrequency ( LOOP_MS );
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  Motor_Set ( THRUST_LEFT, MOTOR_OFF );
  Motor_Set ( THRUST_RIGHT, MOTOR_OFF );
  Motor_Set ( LIFT_1, LIFT_ON );
  Motor_Set ( LIFT_2, LIFT_ON );
}

/**
 * @brief Converts an RC stick value (1000 to 2000) to a signed command (-1000 to +1000).
 *
 * Values within CENTRE_ZONE of 1500 give 0. Outside it, the rest of the travel on each side is
 * scaled to 0..1000, so 1000 gives -1000 and 2000 gives +1000.
 *
 * @param v The RC stick value.
 * @return The signed command, from -1000 to +1000.
 */
static int16_t rc_to_signed ( int16_t v ) {
  const int16_t LO = 1000, HI = 2000, DB_LO = 1500 - CENTRE_ZONE, DB_HI = 1500 + CENTRE_ZONE;

  if ( v <= LO ) return -1000;
  if ( v >= HI ) return 1000;
  if ( v > DB_HI ) return ( int16_t ) ( ( v - DB_HI ) * 1000 / ( HI - DB_HI ) );
  if ( v < DB_LO ) return ( int16_t ) ( ( v - DB_LO ) * 1000 / ( DB_LO - LO ) );
  return 0;    // inside the dead band
}

/**
 * @brief Converts a thrust command to a motor value.
 *
 * @param power The thrust command. Below 0 gives no thrust, above 1000 gives full power.
 * @return The motor value, from 1000 (stopped) to 2000 (full power).
 */
static int16_t thrust_to_pwm ( int16_t power ) {
  if ( power < 0 ) power = 0;
  if ( power > 1000 ) power = 1000;
  return ( int16_t ) ( MOTOR_OFF + power );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  int16_t forward = ( int16_t ) ( rc_to_signed ( RcData_Get ( RC_PITCH ) ) * PITCH_SIGN );
  int16_t turn    = ( int16_t ) ( rc_to_signed ( RcData_Get ( RC_ROLL ) ) * ROLL_SIGN );

  if ( forward < 0 ) forward = 0;    // no reverse thrust, but roll still steers

  Motor_Set ( THRUST_LEFT, thrust_to_pwm ( ( int16_t ) ( forward + turn ) ) );
  Motor_Set ( THRUST_RIGHT, thrust_to_pwm ( ( int16_t ) ( forward - turn ) ) );

  // Set again every time, so the lift returns if ARM was switched on and off by mistake
  Motor_Set ( LIFT_1, LIFT_ON );
  Motor_Set ( LIFT_2, LIFT_ON );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  Motor_Set ( LIFT_1, MOTOR_OFF );
  Motor_Set ( LIFT_2, MOTOR_OFF );
  Motor_Set ( THRUST_LEFT, MOTOR_OFF );
  Motor_Set ( THRUST_RIGHT, MOTOR_OFF );
}
