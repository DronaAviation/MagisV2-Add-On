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

// X-Hybrid: drives two wheel motors from the pitch, roll and throttle sticks.

// Set these to match YOUR wiring so that "forward" (pitch > 1600) drives both wheels forward.
#define M1_FWD ANTICLOCK_WISE
#define M1_REV CLOCK_WISE
#define M2_FWD CLOCK_WISE
#define M2_REV ANTICLOCK_WISE

// If roll feels reversed (stick right turns left), set to -1
#define ROLL_SIGN ( +1 )    // or -1
// If pitch feels reversed (stick forward goes backward), set to -1
#define PITCH_SIGN ( +1 )    // or -1

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  Motor_Init ( M1 );
  Motor_Init ( M2 );
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  Motor_Set ( M1, 1000 );    // minimum speed
  Motor_Set ( M2, 1000 );
}

/**
 * @brief Clamps a value to the range [lo, hi].
 *
 * @param x The value to clamp.
 * @param lo The lower bound.
 * @param hi The upper bound.
 * @return lo if x is below it, hi if x is above it, otherwise x.
 */
static inline int16_t clamp16 ( int16_t x, int16_t lo, int16_t hi ) {
  if ( x < lo ) return lo;
  if ( x > hi ) return hi;
  return x;
}

/**
 * @brief Converts an RC stick value (1000 to 2000) to a signed command (-1000 to +1000).
 *
 * Values from 1400 to 1600 are a dead band around the center and give 0. Outside it, the
 * remaining 400 on each side is scaled to 0..1000, so 1000 gives -1000 and 2000 gives +1000.
 *
 * @param v The RC stick value.
 * @return The signed command, from -1000 to +1000.
 */
static int16_t rc_to_signed ( uint16_t v ) {
  const uint16_t LO = 1000, HI = 2000, DB_LO = 1400, DB_HI = 1600;

  if ( v <= LO ) return -1000;
  if ( v >= HI ) return 1000;
  if ( v >= DB_LO && v <= DB_HI ) return 0;    // inside the dead band

  if ( v > DB_HI ) {
    uint16_t num = v - DB_HI;
    return ( int16_t ) ( ( num * 1000 + 200 ) / 400 );    // scale 0..400 to 0..1000, rounded
  } else {
    uint16_t num = DB_LO - v;
    int16_t m    = ( int16_t ) ( ( num * 1000 + 200 ) / 400 );    // scale 0..400 to 0..1000, rounded
    return ( int16_t ) ( -m );
  }
}

/**
 * @brief Converts an RC throttle value (1000 to 2000) to 0..1000.
 *
 * @param v The RC throttle value.
 * @return 0 at or below 1000, 1000 at or above 2000, otherwise v - 1000.
 */
static inline uint16_t rc_thr_0_1000 ( uint16_t v ) {
  if ( v <= 1000 ) return 0;
  if ( v >= 2000 ) return 1000;
  return ( uint16_t ) ( v - 1000 );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  uint16_t throttle_raw = ( uint16_t ) RcData_Get ( RC_THROTTLE );
  uint16_t pitch_raw    = ( uint16_t ) RcData_Get ( RC_PITCH );
  uint16_t roll_raw     = ( uint16_t ) RcData_Get ( RC_ROLL );

  int16_t forward   = rc_to_signed ( pitch_raw );        // -1000 (backward) to +1000 (forward)
  int16_t turn      = rc_to_signed ( roll_raw );         // -1000 (left) to +1000 (right)
  uint16_t throttle = rc_thr_0_1000 ( throttle_raw );    // 0 to 1000

  // Apply the axis polarity
  forward = ( int16_t ) ( forward * PITCH_SIGN );
  turn    = ( int16_t ) ( turn * ROLL_SIGN );

  // No stick input or zero throttle: stop both motors ( 1000 is the minimum value )
  if ( ( forward == 0 && turn == 0 ) || throttle == 0 ) {
    Motor_SetDir ( M1, M1_FWD );
    Motor_Set ( M1, 1000 );
    Motor_SetDir ( M2, M2_FWD );
    Motor_Set ( M2, 1000 );
    return;
  }

  // Differential mix, with 32-bit intermediates
  int32_t left_cmd  = ( int32_t ) clamp16 ( ( int16_t ) ( forward + turn ), -1000, 1000 );
  int32_t right_cmd = ( int32_t ) clamp16 ( ( int16_t ) ( forward - turn ), -1000, 1000 );

  // Scale by the throttle, rounded
  left_cmd  = ( left_cmd * ( int32_t ) throttle + 500 ) / 1000;
  right_cmd = ( right_cmd * ( int32_t ) throttle + 500 ) / 1000;

  left_cmd  = clamp16 ( ( int16_t ) left_cmd, -1000, 1000 );
  right_cmd = clamp16 ( ( int16_t ) right_cmd, -1000, 1000 );

  // Left motor: the sign gives the direction, the magnitude the speed
  if ( left_cmd >= 0 ) {
    Motor_SetDir ( M1, M1_FWD );
    Motor_Set ( M1, ( int16_t ) ( 1000 + left_cmd ) );
  } else {
    Motor_SetDir ( M1, M1_REV );
    Motor_Set ( M1, ( int16_t ) ( 1000 + ( -left_cmd ) ) );
  }

  // Right motor
  if ( right_cmd >= 0 ) {
    Motor_SetDir ( M2, M2_FWD );
    Motor_Set ( M2, ( int16_t ) ( 1000 + right_cmd ) );
  } else {
    Motor_SetDir ( M2, M2_REV );
    Motor_Set ( M2, ( int16_t ) ( 1000 + ( -right_cmd ) ) );
  }
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  Motor_Set ( M1, 1000 );    // minimum speed
  Motor_Set ( M2, 1000 );
}
