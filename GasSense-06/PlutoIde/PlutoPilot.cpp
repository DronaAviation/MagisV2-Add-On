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

// GasSense-06: turns the buzzer on GPIO_1 on while the gas sensor on GPIO_2 detects gas.

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 100 );          // run plutoLoop every 100 ms
  Peripheral_Init ( GPIO_2, INPUT );     // gas sensor output
  Peripheral_Init ( GPIO_1, OUTPUT );    // buzzer
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  Set_LED ( STATUS, OFF );
  Set_LED ( BLUE, ON );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  // The gas sensor pulls GPIO_2 LOW when it detects gas
  if ( Peripheral_Read ( GPIO_2 ) == false ) {
    Peripheral_Write ( GPIO_1, STATE_HIGH );
  } else {
    Peripheral_Write ( GPIO_1, STATE_LOW );
  }

  Set_LED ( RED, ON );
  Set_LED ( GREEN, ON );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  Set_LED ( GREEN, ON );
  Set_LED ( STATUS, ON );
}
