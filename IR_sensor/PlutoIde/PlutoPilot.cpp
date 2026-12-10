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

// IRShield: while the IR sensor sees an object, sends AVOID_PITCH for one loop every CHECK_INTERVAL ms.
#define AVOID_PITCH    1350    // pitch while an object is detected (below 1500: backward)
#define CHECK_INTERVAL 1000    // time between avoid pitches in ms

static Interval avoid_timer;

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 100 );         // run plutoLoop every 100 ms
  Peripheral_Init ( GPIO_1, INPUT );    // IR sensor output
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  avoid_timer.reset ( );
  avoid_timer.set ( CHECK_INTERVAL, true );    // repeat every CHECK_INTERVAL ms
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  // The IR sensor pulls GPIO_1 LOW when it detects an object
  if ( Peripheral_Read ( GPIO_1 ) == false && avoid_timer.check ( ) ) {
    RcCommand_Set ( RC_PITCH, AVOID_PITCH );
  } else {
    RcCommand_Set ( RC_PITCH, RcData_Get ( RC_PITCH ) );    // pass the pilot's pitch through
  }
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  avoid_timer.reset ( );
}
