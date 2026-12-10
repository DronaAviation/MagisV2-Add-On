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

// MiniClaw 2.0: moves the claw servo on PWM_1 to CLAW_ON_PWM in Developer Mode, and back to CLAW_OFF_PWM after.
#define CLAW_ON_PWM  1600    // servo value while Developer Mode is on
#define CLAW_OFF_PWM 1000    // servo value after Developer Mode is turned off

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 100 );    // run plutoLoop every 100 ms
  Peripheral_Init ( PWM_1 );       // claw servo
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  Servo_Write ( PWM_1, CLAW_ON_PWM );
  Monitor_Println ( "ON" );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  // Nothing to do here: the claw moves in onLoopStart and onLoopFinish
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  Servo_Write ( PWM_1, CLAW_OFF_PWM );
  Monitor_Println ( "OFF" );
}
