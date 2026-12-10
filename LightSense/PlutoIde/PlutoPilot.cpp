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

// LightSense: lands when the light sensor reading reaches LDR_THRESHOLD, checked once every CHECK_INTERVAL ms.
#define LDR_THRESHOLD  2500    // ADC_1 reading at which Pluto lands
#define LAND_SPEED     105     // landing speed, see Command_Land
#define CHECK_INTERVAL 5000    // time between checks in ms

static Interval check_timer;

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 100 );    // run plutoLoop every 100 ms
  Peripheral_Init ( ADC_1 );       // light sensor (LDR)
}

// The function is called once before plutoLoop when you activate Developer Mode
void onLoopStart ( void ) {
  // do your one time stuffs here
  Set_LED ( STATUS, OFF );
  check_timer.reset ( );
  check_timer.set ( CHECK_INTERVAL, true );    // repeat every CHECK_INTERVAL ms
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  uint16_t ldr_value = Peripheral_Read ( ADC_1 );
  Monitor_Println ( "LDR_value", ldr_value );

  if ( ldr_value >= LDR_THRESHOLD && check_timer.check ( ) ) {
    Command_Land ( LAND_SPEED );
    Monitor_Println ( "Landed" );
  }

  Set_LED ( RED, ON );
  Set_LED ( GREEN, ON );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  check_timer.reset ( );
  Set_LED ( STATUS, ON );
}
