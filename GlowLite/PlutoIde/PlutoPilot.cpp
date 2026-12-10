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

// GlowLite: blinks the light on GPIO_1: on for BLINK_INTERVAL ms, then off for BLINK_INTERVAL ms.
#define BLINK_INTERVAL 500    // time on, and time off, in ms

static bool light_on;
static Interval blink_timer;

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 100 );          // run plutoLoop every 100 ms
  Peripheral_Init ( GPIO_1, OUTPUT );    // GlowLite light
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  Set_LED ( STATUS, OFF );
  blink_timer.reset ( );
  blink_timer.set ( BLINK_INTERVAL, true );    // repeat every BLINK_INTERVAL ms
  light_on = true;
  Peripheral_Write ( GPIO_1, STATE_HIGH );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  // Each time BLINK_INTERVAL passes, switch the light over
  if ( blink_timer.check ( ) ) {
    light_on = ! light_on;
    Peripheral_Write ( GPIO_1, light_on ? STATE_HIGH : STATE_LOW );
  }

  Set_LED ( RED, ON );
  Set_LED ( GREEN, ON );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  blink_timer.reset ( );
  Peripheral_Write ( GPIO_1, STATE_LOW );    // light off
  Set_LED ( STATUS, ON );
}
