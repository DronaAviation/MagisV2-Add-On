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

// AudioSense: takes off when the sound sensor reading goes above SOUND_THRESHOLD.
#define SOUND_THRESHOLD 800    // ADC_1 reading above which Pluto takes off
#define TAKEOFF_HEIGHT  150    // take-off height in cm

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 100 );    // run plutoLoop every 100 ms
  Peripheral_Init ( ADC_1 );       // sound sensor
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  Set_LED ( STATUS, OFF );
  Set_LED ( BLUE, ON );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  uint16_t sound_value = Peripheral_Read ( ADC_1 );

  if ( sound_value > SOUND_THRESHOLD ) {
    Command_TakeOff ( TAKEOFF_HEIGHT );
  }

  Monitor_Println ( "Sound", sound_value );
  Set_LED ( RED, ON );
  Set_LED ( GREEN, ON );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  Set_LED ( GREEN, ON );
  Set_LED ( STATUS, ON );
}
