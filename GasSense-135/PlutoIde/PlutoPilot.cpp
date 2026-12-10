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

// GasSense-135: shows the air quality on the LEDs, by the band the ADC_1 reading falls in:
//   LEVEL_1 to LEVEL_2 : GREEN
//   LEVEL_2 to LEVEL_3 : RED + GREEN
//   LEVEL_3 to LEVEL_4 : RED + BLUE
//   LEVEL_4 to LEVEL_5 : RED
#define LEVEL_1 80
#define LEVEL_2 800
#define LEVEL_3 2000
#define LEVEL_4 3700
#define LEVEL_5 4500

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 100 );    // run plutoLoop every 100 ms
  Peripheral_Init ( ADC_1 );       // air quality sensor
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  Set_LED ( STATUS, OFF );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  uint16_t air_value = Peripheral_Read ( ADC_1 );

  if ( air_value > LEVEL_1 && air_value < LEVEL_2 ) {
    Set_LED ( RED, OFF );
    Set_LED ( GREEN, ON );
    Set_LED ( BLUE, OFF );
  } else if ( air_value > LEVEL_2 && air_value < LEVEL_3 ) {
    Set_LED ( RED, ON );
    Set_LED ( GREEN, ON );
    Set_LED ( BLUE, OFF );
  } else if ( air_value > LEVEL_3 && air_value < LEVEL_4 ) {
    Set_LED ( RED, ON );
    Set_LED ( GREEN, OFF );
    Set_LED ( BLUE, ON );
  } else if ( air_value > LEVEL_4 && air_value < LEVEL_5 ) {
    Set_LED ( RED, ON );
    Set_LED ( GREEN, OFF );
    Set_LED ( BLUE, OFF );
  }
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  Set_LED ( STATUS, ON );
}
