// Do not remove the include below
#include "PlutoPilot.h"
// Firmware header for the OLED frame-buffer API ( Oled_DrawText, Oled_display_Update )
#include "src/main/io/oled_display.h"

#include <math.h>
#include <string.h>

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

// =====================================================================
//  SkyBanner: Pluto living face on the OLED, driven by real flight data (MagisV2 4.0.0)
//
//  Arm, disarm and sleep
//    * ARM    -> wink for 0.5 s, goggles for 0.5 s, then ARMING... / READY!
//    * DISARM -> sad X eyes if no flight; after takeoff and landing, GOOD JOB
//               followed by star eyes, then DISARMING... / MOTORS OFF.
//    * SLEEP  -> 15 s without movement: eyes droop, then deep sleep with
//               floating "z Z" at the top, a snoring NOSE between the eyes and a
//               snot BUBBLE hanging from it that breathes in and out.
//               Move the drone: the bubble POPS and the face jumps awake.
//
//  Faces (in priority order):
//    CRASH      X eyes + shake, then dizzy spiral + orbiting stars
//    CRITICAL   panic: flashing border, sweat drops, shaking eyes
//    CALIB      eyes shut, "STAY STILL"
//    LOST       eyes scanning, "SEARCHING..."
//    DIZZY      spiral eyes (flipped, or shaken hard on the bench)
//    ERROR      X eyes, "CALIBRATE ME"
//    BOOT/HELLO/DEV  Developer Mode pressed: "LINKING..." -> HELLO! -> DEV MODE
//    EMOJI      wink -> goggles on arm; sad X eyes or post-flight star eyes on disarm
//    READY      "ARMING..." bar + padlock + props spin up, then happy "READY!"
//    DISARM     props wind down, bar drains, "DISARMING..." then "MOTORS OFF"
//    GOODJOB    heart eyes after a real flight
//    TIRED      disarmed + low battery: yawns, sighs, peeks at battery
//    IDLE       disarmed, Dev Mode on: eyes FOLLOW THE GYRO, SHAKE when moved,
//               random antics (look around, wink, cross-eyed, roll eyes,
//               whistle, sneeze, heart eyes, head tilt)
//    SLEEP      drowsy, then Zz + nose + bubble (see above)
//    ARMED      armed on the ground: alert, determined, props spinning
//    TAKEOFF    climbing: wide eyes looking up, "TAKE OFF!", dust, rising arrows
//    FLY        eyes tilt with roll, look into yaw / pitch
//    LAND       sinking: sleepy eyes looking down, falling arrows
//    Low battery while armed = normal flight face + worried eyes,
//    blinking battery, percentage and a sweat drop.
//
//  Set SIM_MODE 1 to cycle fake drone states on the bench instead.
// =====================================================================

// =====================================================================
//  CONFIG
// =====================================================================
#ifndef SIM_MODE
  #define SIM_MODE 0    // 0 = real drone sensors, 1 = fake states cycle (bench test)
#endif

static const uint32_t FRAME_MS    = 40U;    // 25 FPS render cap
static const int16_t CHAR_W       = 6;      // font width px (OLED wiki: 6x7)
static const uint32_t SIM_STEP_MS = 3500U;
static const uint32_t SIM_PHASES  = 24U;

// Sleep timing: 15 s unused -> drowsy (eyes droop) -> deep sleep (Zz + nose + bubble)
static const uint32_t IDLE_AWAKE_MS = SIM_MODE ? 1000U : 15000U;    // no movement this long -> sleepy
static const uint32_t DEEP_SLEEP_MS = SIM_MODE ? 800U : 2500U;      // drowsy this long -> Zz + nose + bubble

// Arm / disarm emoji
static const uint32_t EMOJI_MS        = 1000U;    // each emoji is shown for 1 second
static const uint32_t DISARM_GRACE_MS = 300U;     // wait this long after disarm so a crash flag can arrive

// Flight thresholds (tune on your drone)
static const float GROUND_ALT_CM         = 12.0f;     // below this and not moving = sitting on the ground
static const float FLOWN_ALT_CM          = 30.0f;     // above this = it has taken off
static const float TAKEOFF_VZ_CMS        = 15.0f;     // climbing faster than this ...
static const float TAKEOFF_ALT_CM        = 120.0f;    // ... and still below this = take-off face
static const float LAND_ALT_CM           = 100.0f;    // landing face only below this ...
static const float LAND_VZ_CMS           = -15.0f;    // ... while sinking faster than this
static const float TILT_DIZZY_DEG        = 70.0f;     // roll/pitch beyond this = "WHOA!"
static const float ROLL_MAX_DEG          = 30.0f;     // eye tilt saturates here
static const float ROLL_SWING            = 0.5f;      // vertical eye travel vs. true roll
static const uint32_t FRESH_START_GAP_MS = 3000U;     // see onLoopStart()

// Bench gyro behaviour (Developer Mode on, drone disarmed)
static const float MOVE_THRESH_DPS = 12.0f;      // motion above this counts as "moved" (wakes the face)
static const float SHAKE_FULL_DPS  = 160.0f;     // motion above threshold+this = full shake
static const float SHAKE_MAX_PX    = 4.0f;       // max eye shake in pixels
static const float SHAKE_DIZZY_DPS = 260.0f;     // violent shaking ...
static const float SHAKE_DIZZY_MS  = 1200.0f;    // ... for this long = dizzy

// Snoring nose + snot bubble (deep sleep). Nose sits between the eyes, bubble hangs from it.
static const int16_t BUBBLE_X          = 64;       // centre between the eyes
static const int16_t NOSE_Y            = 37;       // nose centre
static const int16_t BUBBLE_Y          = 40;       // top of the bubble = bottom of the nose
static const float BUBBLE_MIN_R        = 2.0f;     // radius when smallest
static const float BUBBLE_MAX_R        = 8.0f;     // radius when fully blown
static const uint32_t BUBBLE_PERIOD_MS = 3600U;    // one full breath
static const uint32_t POP_MS           = 450U;     // pop animation length
static const uint32_t STARTLE_MS       = 900U;     // wide-eyed "!" after the pop

// Layout
static const int16_t EYE_A = 16, EYE_B = 14;      // eye radii
static const int16_t EYE_LX = 34, EYE_RX = 94;    // eye centres for the symbol faces
static const int16_t EY_TXT  = 26;                // eye centre y when a caption is shown below
static const int16_t EY_FREE = 32;                // eye centre y when the face has no caption (screen centre)

// =====================================================================
//  DRONE STATE ADAPTER  (the only place that touches Pluto APIs)
// =====================================================================
struct Drone {
  bool armed;
  bool armSwitchOn;
  bool signalLoss;     // FS_SIGNAL_LOSS
  bool crashed;        // FS_CRASHED (active ~0.3 s only, latched below)
  bool calibrating;    // gyro / accel calibration running
  bool needCompass;    // magnetometer not calibrated (arming refused)
  uint8_t batLevel;    // 0 = OK, 1 = low, 2 = critical
  uint8_t soc;         // battery state of charge, 0..100 % (>100 = unknown)
  float roll;          // deg, + = right side down   (firmware sign)
  float pitch;         // deg, + = nose down         (firmware sign)
  float yawRateCw;     // deg/s, + = turning right
  float altCm;         // estimated altitude, cm
  float vzCms;         // vertical speed, cm/s, + = climbing
};

#if ! SIM_MODE
static void readReal ( Drone &d ) {
  d.armed       = FlightStatus_Check ( FS_ARMED );
  d.armSwitchOn = App_isArmSwitchOn ( );
  d.signalLoss  = FlightStatus_Check ( FS_SIGNAL_LOSS );
  d.crashed     = FlightStatus_Check ( FS_CRASHED );
  d.calibrating = FlightStatus_Check ( FS_ACCEL_GYRO_CALIBRATION );
  d.needCompass = FlightStatus_Check ( FS_MAG_CALIBARATION );    // (sic) spelling in the API

  d.batLevel = static_cast< uint8_t > ( Bms_Get ( Warning_Level ) );
  d.soc      = static_cast< uint8_t > ( Bms_Get ( SoC ) );

  // Angles: deci-degrees. Roll + = right side down, pitch + = nose down.
  d.roll  = static_cast< float > ( Estimate_Get ( Angle, AG_ROLL ) ) / 10.0f;
  d.pitch = static_cast< float > ( Estimate_Get ( Angle, AG_PITCH ) ) / 10.0f;

  // Rate Z is deg/s x10 and positive when turning LEFT: negate for clockwise-positive.
  d.yawRateCw = -static_cast< float > ( Estimate_Get ( Rate, Z ) ) / 10.0f;

  d.altCm = static_cast< float > ( Estimate_Get ( Position, Z ) );
  d.vzCms = static_cast< float > ( Estimate_Get ( Velocity, Z ) );
}
#else
static void readSim ( uint32_t t, Drone &d ) {
  memset ( &d, 0, sizeof ( d ) );
  d.batLevel           = 0U;
  d.soc                = 80U;
  const uint32_t phase = ( t / SIM_STEP_MS ) % SIM_PHASES;
  const float tt       = static_cast< float > ( t ) / 1000.0f;
  switch ( phase ) {
    case 2:
      d.roll  = 25.0f * sinf ( tt * 1.5f );
      d.pitch = 15.0f * sinf ( tt * 1.1f );
      break;          // bench: eyes follow gyro
    case 3: break;    // still -> sleepy -> Zz + nose + bubble
    case 4:
      d.roll  = 6.0f * sinf ( tt * 28.0f );
      d.pitch = 5.0f * sinf ( tt * 23.0f );
      break;    // shaken -> bubble pops
    case 5: d.calibrating = true; break;
    case 6: d.needCompass = true; break;
    case 7: d.armed = true; break;    // arm: emoji + READY
    case 8:
      d.armed = true;
      d.altCm = 60.0f;
      d.vzCms = 40.0f;
      break;    // take-off
    case 9:
      d.armed     = true;
      d.altCm     = 120.0f;
      d.roll      = 30.0f * sinf ( tt * 2.0f );
      d.pitch     = 15.0f * sinf ( tt );
      d.yawRateCw = 90.0f * sinf ( tt * 1.5f );
      break;
    case 10:
      d.armed = true;
      d.altCm = 120.0f;
      d.roll  = -30.0f * sinf ( tt * 2.0f );
      d.pitch = -12.0f * sinf ( tt );
      break;
    case 11:
      d.armed = true;
      d.altCm = 60.0f;
      d.vzCms = -30.0f;
      break;    // landing
    case 13:
      d.batLevel = 1U;
      d.soc      = 14U;
      break;    // tired (disarmed, low)
    case 14:
      d.armed    = true;
      d.altCm    = 120.0f;
      d.batLevel = 1U;
      d.soc      = 14U;
      break;    // low while flying
    case 15:
      d.armed    = true;
      d.altCm    = 120.0f;
      d.batLevel = 2U;
      d.soc      = 5U;
      break;    // critical flying
    case 16:
      d.batLevel = 2U;
      d.soc      = 4U;
      break;    // critical on bench
    case 17:
      d.armed      = true;
      d.altCm      = 120.0f;
      d.signalLoss = true;
      break;
    case 18:
      d.armed = true;
      d.altCm = 120.0f;
      d.roll  = 90.0f;
      break;
    case 19: d.crashed = ( ( t % SIM_STEP_MS ) < 300U ); break;    // crash flag is a short pulse
    case 20: break;                                                // quiet: crash face fades
    case 21: d.armed = true; break;                                // arm on the bench: emoji + READY
    case 22: break;                                                // disarm on the bench: emoji + DISARM
    case 23: d.roll = 5.0f * sinf ( tt * 5.0f ); break;            // awake on the bench: antics
    default: break;                                                // 0 hello, 1 dev finishing, 12 disarmed after flight (GOOD JOB + emoji + DISARM)
  }
  d.armSwitchOn = d.armed;
}
#endif

// =====================================================================
//  PUBLIC API  (call these from the rest of your code)
// =====================================================================
enum ScreenMode : uint8_t { SCREEN_FACE,
                            SCREEN_INFO };

static uint8_t fb [ 1024 ];    // static: the OLED flush reads it after Update()
static ScreenMode screenMode = SCREEN_FACE;
static char infoLine1 [ 22 ] = "";
static char infoLine2 [ 22 ] = "";

void oledShowInfo ( const char *line1, const char *line2 ) {
  strncpy ( infoLine1, line1 ? line1 : "", sizeof ( infoLine1 ) - 1U );
  strncpy ( infoLine2, line2 ? line2 : "", sizeof ( infoLine2 ) - 1U );
  infoLine1 [ sizeof ( infoLine1 ) - 1U ] = '\0';
  infoLine2 [ sizeof ( infoLine2 ) - 1U ] = '\0';
  screenMode                              = SCREEN_INFO;
}

void oledShowFace ( void ) {
  screenMode = SCREEN_FACE;
}

// =====================================================================
//  PIXEL PRIMITIVES  (span based: much cheaper than per-pixel loops)
// =====================================================================
static uint32_t rngState = 12345U;
static uint32_t rnd ( void ) {
  rngState = rngState * 1664525U + 1013904223U;
  return rngState >> 16;
}

static float clampf ( float v, float lo, float hi ) {
  return v < lo ? lo : ( v > hi ? hi : v );
}

static inline int16_t i16 ( int32_t v ) {
  return static_cast< int16_t > ( v );
}
static inline int16_t u16 ( uint32_t v ) {
  return static_cast< int16_t > ( v );
}
static inline int16_t f2i ( float v ) {
  return static_cast< int16_t > ( v );
}

// per-frame shake offset applied to the eyes (set in renderFace)
static int16_t gShX = 0, gShY = 0;
static int16_t gWinkR = 0;    // extra lid on the right eye only (wink), 0..100
static int16_t gCross = 0;    // pupils pulled towards the nose (cross-eyed), px

static inline void setPx ( int16_t x, int16_t y, bool on ) {
  if ( x < 0 || x >= 128 || y < 0 || y >= 64 ) {
    return;
  }
  const uint16_t idx = static_cast< uint16_t > ( x + ( y / 8 ) * 128 );
  const uint8_t bit  = static_cast< uint8_t > ( 1U << ( y & 7 ) );
  if ( on ) {
    fb [ idx ] |= bit;
  } else {
    fb [ idx ] &= static_cast< uint8_t > ( ~bit );
  }
}

// horizontal run, clipped once, written straight into one display page
static void hspan ( int16_t x0, int16_t x1, int16_t y, bool on ) {
  if ( y < 0 || y >= 64 ) return;
  if ( x0 < 0 ) x0 = 0;
  if ( x1 > 127 ) x1 = 127;
  if ( x0 > x1 ) return;
  uint8_t *row      = &fb [ ( y >> 3 ) * 128 ];
  const uint8_t bit = static_cast< uint8_t > ( 1U << ( y & 7 ) );
  if ( on ) {
    for ( ; x0 <= x1; x0++ ) row [ x0 ] |= bit;
  } else {
    const uint8_t m = static_cast< uint8_t > ( ~bit );
    for ( ; x0 <= x1; x0++ ) row [ x0 ] &= m;
  }
}

static int16_t isqrt ( int32_t n ) {
  if ( n <= 0 ) return 0;
  int32_t x = n, y = ( x + 1 ) / 2;
  while ( y < x ) {
    x = y;
    y = ( x + n / x ) / 2;
  }
  return i16 ( x );
}

// one hspan per row instead of testing every pixel of the bounding box
static void fillEllipse ( int16_t cx, int16_t cy, int16_t a, int16_t b, bool on ) {
  if ( a <= 0 || b <= 0 ) return;
  const int32_t a2 = static_cast< int32_t > ( a ) * a;
  const int32_t b2 = static_cast< int32_t > ( b ) * b;
  for ( int16_t y = i16 ( -b ); y <= b; y++ ) {
    const int32_t t  = ( a2 * ( b2 - static_cast< int32_t > ( y ) * y ) ) / b2;
    const int16_t hw = isqrt ( t );
    hspan ( i16 ( cx - hw ), i16 ( cx + hw ), i16 ( cy + y ), on );
  }
}

static void thickPx ( int16_t x, int16_t y ) {
  setPx ( x, y, true );
  setPx ( i16 ( x + 1 ), y, true );
  setPx ( x, i16 ( y + 1 ), true );
  setPx ( i16 ( x + 1 ), i16 ( y + 1 ), true );
}

static void drawLine ( int16_t x0, int16_t y0, int16_t x1, int16_t y1 ) {
  const int16_t dx = i16 ( ( x1 > x0 ) ? ( x1 - x0 ) : ( x0 - x1 ) );
  const int16_t dy = i16 ( ( y1 > y0 ) ? ( y0 - y1 ) : ( y1 - y0 ) );    // negative abs
  const int16_t sx = ( x0 < x1 ) ? 1 : -1;
  const int16_t sy = ( y0 < y1 ) ? 1 : -1;
  int16_t err      = i16 ( dx + dy );
  for ( ;; ) {
    thickPx ( x0, y0 );
    if ( x0 == x1 && y0 == y1 ) break;
    const int16_t e2 = i16 ( 2 * err );
    if ( e2 >= dy ) {
      err = i16 ( err + dy );
      x0  = i16 ( x0 + sx );
    }
    if ( e2 <= dx ) {
      err = i16 ( err + dx );
      y0  = i16 ( y0 + sy );
    }
  }
}

static void drawRect ( int16_t x, int16_t y, int16_t w, int16_t h ) {
  hspan ( x, i16 ( x + w - 1 ), y, true );
  hspan ( x, i16 ( x + w - 1 ), i16 ( y + h - 1 ), true );
  for ( int16_t j = 0; j < h; j++ ) {
    setPx ( x, i16 ( y + j ), true );
    setPx ( i16 ( x + w - 1 ), i16 ( y + j ), true );
  }
}

// =====================================================================
//  FACE PARTS
// =====================================================================
static void drawSmile ( int16_t cx, int16_t cy ) {
  for ( int16_t dx = -9; dx <= 9; dx++ ) {
    const int16_t y = i16 ( cy + ( dx * dx ) / 14 );
    setPx ( i16 ( cx + dx ), y, true );
    setPx ( i16 ( cx + dx ), i16 ( y + 1 ), true );
  }
}

static void drawMouth ( int16_t cx, int16_t cy, int16_t rx, int16_t ry ) {    // open mouth (yawn)
  fillEllipse ( cx, cy, rx, ry, true );
}

static void drawHappyEye ( int16_t cx, int16_t cy ) {    // thick "^"
  for ( int16_t dx = -13; dx <= 13; dx++ ) {
    const int16_t adx = i16 ( ( dx < 0 ) ? -dx : dx );
    const int16_t y   = i16 ( cy + ( adx * 2 ) / 3 );
    for ( int16_t th = 0; th < 5; th++ ) {
      setPx ( i16 ( cx + dx ), i16 ( y + th ), true );
    }
  }
}

static void drawXEye ( int16_t cx, int16_t cy ) {
  cx = i16 ( cx + gShX );
  cy = i16 ( cy + gShY );
  drawLine ( i16 ( cx - 9 ), i16 ( cy - 9 ), i16 ( cx + 9 ), i16 ( cy + 9 ) );
  drawLine ( i16 ( cx - 9 ), i16 ( cy + 9 ), i16 ( cx + 9 ), i16 ( cy - 9 ) );
}

// spiral built by rotating a vector step by step: 2 trig calls instead of 120
static void drawSpiralEye ( int16_t cx, int16_t cy, uint32_t now ) {
  const float phase = static_cast< float > ( now % 1200U ) * ( 6.2832f / 1200.0f );
  float c = cosf ( phase ), s = sinf ( phase );
  const float dc = 0.96106f, ds = 0.27636f;    // cos / sin of 0.28 rad
  const float ox = static_cast< float > ( cx + gShX ), oy = static_cast< float > ( cy + gShY );
  float r = 0.0f;
  for ( int16_t i = 0; i < 60; i++ ) {
    thickPx ( f2i ( ox + r * c ), f2i ( oy + r * s ) );
    const float nc = c * dc - s * ds;
    s              = s * dc + c * ds;
    c              = nc;
    r += 14.0f / 60.0f;
  }
}

// Eye with pupil, sparkle, lid. lid 0 = open, 100 = closed
static void drawEye ( int16_t cx, int16_t cy, int16_t a, int16_t b, int16_t lx, int16_t ly, int16_t pr, int16_t lid ) {
  fillEllipse ( cx, cy, a, b, true );
  const int16_t px = i16 ( cx + lx ), py = i16 ( cy + ly );
  fillEllipse ( px, py, pr, pr, false );
  hspan ( i16 ( px - 2 ), i16 ( px - 1 ), i16 ( py - 2 ), true );    // sparkle
  hspan ( i16 ( px - 2 ), i16 ( px - 1 ), i16 ( py - 1 ), true );

  if ( lid > 0 ) {
    const int16_t cover = i16 ( ( static_cast< int32_t > ( b ) * lid ) / 100 );
    for ( int16_t y = i16 ( cy - b ); y <= cy + b; y++ ) {
      if ( y < cy - b + cover || y > cy + b - cover ) {
        hspan ( i16 ( cx - a ), i16 ( cx + a ), y, false );
      }
    }
    if ( lid >= 95 ) {
      hspan ( i16 ( cx - a + 2 ), i16 ( cx + a - 2 ), cy, true );
      hspan ( i16 ( cx - a + 2 ), i16 ( cx + a - 2 ), i16 ( cy + 1 ), true );
    }
  }
}

// Slanted lid: slope 0 = no cut.
static void tiltLid ( int16_t ex, int16_t ey, int16_t a, int16_t b, float slope ) {
  if ( slope > -0.02f && slope < 0.02f ) return;
  const float absS = ( slope < 0.0f ) ? -slope : slope;
  for ( int16_t x = i16 ( ex - a ); x <= ex + a; x++ ) {
    const int16_t cutY = f2i ( static_cast< float > ( ey - b ) + slope * static_cast< float > ( x - ex ) + absS * static_cast< float > ( a ) );
    for ( int16_t y = i16 ( ey - b ); y < cutY; y++ ) setPx ( x, y, false );
  }
}

// Both eyes at height cy, optionally rolled as a pair and lid-slanted, plus the shake offset.
// slant > 0: determined look, slant < 0: droopy / sad look
static void drawEyes ( float rollDeg, int16_t cy, int16_t ea, int16_t eb, int16_t lx, int16_t ly, int16_t pr, int16_t lid, float slant ) {
  const float rad = rollDeg * 0.0174533f;
  const float s = sinf ( rad ), c = cosf ( rad );
  const float off   = 30.0f;
  const float cyf   = static_cast< float > ( cy );
  const int16_t lex = i16 ( f2i ( 64.0f - off * c ) + gShX );
  const int16_t ley = i16 ( f2i ( cyf - off * s * ROLL_SWING ) + gShY );
  const int16_t rex = i16 ( f2i ( 64.0f + off * c ) + gShX );
  const int16_t rey = i16 ( f2i ( cyf + off * s * ROLL_SWING ) + gShY );

  drawEye ( lex, ley, ea, eb, i16 ( lx + gCross ), ly, pr, lid );
  drawEye ( rex, rey, ea, eb, i16 ( lx - gCross ), ly, pr, ( gWinkR > lid ) ? gWinkR : lid );

  const float rs = ( c > 0.1f ) ? ( s / c ) : 0.0f;
  tiltLid ( lex, ley, ea, eb, rs + slant );
  tiltLid ( rex, rey, ea, eb, rs - slant );
}

static void drawBattery ( int16_t x, int16_t y, int16_t pct ) {
  drawRect ( x, y, 16, 8 );
  for ( int16_t j = 2; j < 6; j++ ) {
    hspan ( i16 ( x + 16 ), i16 ( x + 17 ), i16 ( y + j ), true );
  }
  const int16_t fill = i16 ( ( 12 * pct ) / 100 );
  if ( fill > 0 ) {
    for ( int16_t j = 2; j < 6; j++ ) hspan ( i16 ( x + 2 ), i16 ( x + 1 + fill ), i16 ( y + j ), true );
  }
}

static void fmtPercent ( char *buf, int16_t v ) {    // buf >= 5 bytes
  int16_t i = 0;
  if ( v >= 100 ) {
    buf [ i++ ] = '1';
    buf [ i++ ] = '0';
    buf [ i++ ] = '0';
  } else {
    if ( v >= 10 ) buf [ i++ ] = static_cast< char > ( '0' + v / 10 );
    buf [ i++ ] = static_cast< char > ( '0' + v % 10 );
  }
  buf [ i++ ] = '%';
  buf [ i ]   = '\0';
}

// battery icon (blinks) + percentage, top right. soc < 0 = unknown (shows "?")
static void drawBatteryInfo ( int16_t soc, bool iconOn, int16_t y ) {
  char buf [ 6 ];
  if ( soc < 0 ) {
    buf [ 0 ] = '?';
    buf [ 1 ] = '\0';
  } else {
    fmtPercent ( buf, soc );
  }
  const int16_t len = i16 ( static_cast< int32_t > ( strlen ( buf ) ) );
  Oled_DrawText ( fb, i16 ( 104 - len * CHAR_W ), y, buf );
  if ( iconOn ) drawBattery ( 108, y, soc < 0 ? 0 : soc );
}

static void drawBorder ( void ) {
  drawRect ( 0, 0, 128, 64 );
  drawRect ( 1, 1, 126, 62 );
}

static void drawDrop ( int16_t x, int16_t y ) {    // sweat drop
  setPx ( x, y, true );
  hspan ( i16 ( x - 1 ), i16 ( x + 1 ), i16 ( y + 1 ), true );
  hspan ( i16 ( x - 2 ), i16 ( x + 2 ), i16 ( y + 2 ), true );
  hspan ( i16 ( x - 2 ), i16 ( x + 2 ), i16 ( y + 3 ), true );
  hspan ( i16 ( x - 1 ), i16 ( x + 1 ), i16 ( y + 4 ), true );
}

static void drawStars ( uint32_t now ) {    // three dots orbiting above the head
  for ( int16_t k = 0; k < 3; k++ ) {
    const float ang = static_cast< float > ( now ) / 200.0f + static_cast< float > ( k ) * 2.0944f;
    thickPx ( i16 ( 64 + f2i ( 26.0f * cosf ( ang ) ) ), i16 ( 6 + f2i ( 4.0f * sinf ( ang ) ) ) );
  }
}

static void drawProp ( int16_t cx, int16_t cy, uint32_t now, uint32_t divMs ) {    // alternating + / x = spinning blur
  if ( ( now / divMs ) & 1U ) {
    drawLine ( i16 ( cx - 5 ), cy, i16 ( cx + 5 ), cy );
    drawLine ( cx, i16 ( cy - 5 ), cx, i16 ( cy + 5 ) );
  } else {
    drawLine ( i16 ( cx - 4 ), i16 ( cy - 4 ), i16 ( cx + 4 ), i16 ( cy + 4 ) );
    drawLine ( i16 ( cx - 4 ), i16 ( cy + 4 ), i16 ( cx + 4 ), i16 ( cy - 4 ) );
  }
}

static void drawChevron ( int16_t x, int16_t y, bool up ) {
  const int16_t d = up ? 3 : -3;
  drawLine ( i16 ( x - 4 ), i16 ( y + d ), x, y );
  drawLine ( x, y, i16 ( x + 4 ), i16 ( y + d ) );
}

static void drawSparkle ( int16_t x, int16_t y, int16_t r ) {    // little "+" twinkle
  hspan ( i16 ( x - r ), i16 ( x + r ), y, true );
  for ( int16_t j = i16 ( -r ); j <= r; j++ ) setPx ( x, i16 ( y + j ), true );
}

static void drawProgress ( int16_t x, int16_t y, int16_t w, int16_t h, int16_t pct ) {
  drawRect ( x, y, w, h );
  const int16_t fill = i16 ( ( ( w - 2 ) * pct ) / 100 );
  if ( fill > 0 ) {
    for ( int16_t j = 1; j < h - 1; j++ ) hspan ( i16 ( x + 1 ), i16 ( x + fill ), i16 ( y + j ), true );
  }
}

// Wi-Fi style signal bars; bottomY is the baseline, level 0..4 bars filled
static void drawSignal ( int16_t x, int16_t bottomY, int16_t level ) {
  for ( int16_t i = 0; i < 4; i++ ) {
    const int16_t bx = i16 ( x + i * 4 );
    if ( i < level ) {
      for ( int16_t j = 0; j < 2 + 2 * i; j++ ) hspan ( bx, i16 ( bx + 2 ), i16 ( bottomY - j ), true );
    } else {
      setPx ( i16 ( bx + 1 ), bottomY, true );
    }
  }
}

// padlock 12 x 15 with its top-left at (x, y). open: shackle lifted with the right leg free
static void drawLock ( int16_t x, int16_t y, bool open ) {
  for ( int16_t j = 7; j < 15; j++ ) hspan ( x, i16 ( x + 11 ), i16 ( y + j ), true );    // body
  for ( int16_t j = 9; j < 13; j++ ) {                                                    // keyhole
    hspan ( i16 ( x + 5 ), i16 ( x + 6 ), i16 ( y + j ), false );
  }
  const int16_t up = open ? -3 : 0;
  hspan ( i16 ( x + 2 ), i16 ( x + 9 ), i16 ( y + 1 + up ), true );    // shackle top
  hspan ( i16 ( x + 2 ), i16 ( x + 9 ), i16 ( y + 2 + up ), true );
  for ( int16_t j = i16 ( 1 + up ); j < 7; j++ ) {    // left leg
    setPx ( i16 ( x + 2 ), i16 ( y + j ), true );
    setPx ( i16 ( x + 3 ), i16 ( y + j ), true );
  }
  const int16_t rightEnd = open ? i16 ( 4 + up ) : 7;    // right leg
  for ( int16_t j = i16 ( 1 + up ); j < rightEnd; j++ ) {
    setPx ( i16 ( x + 8 ), i16 ( y + j ), true );
    setPx ( i16 ( x + 9 ), i16 ( y + j ), true );
  }
}

// 11 x 10 heart, one row per entry, MSB = leftmost column
static const uint16_t HEART [ 10 ] = { 0x18CU, 0x3DEU, 0x7FFU, 0x7FFU, 0x7FFU, 0x3FEU, 0x1FCU, 0x0F8U, 0x070U, 0x020U };

static void drawHeart ( int16_t cx, int16_t cy, int16_t sc ) {    // filled heart, centred, sc = pixel scale
  const int16_t x0 = i16 ( cx - ( 11 * sc ) / 2 );
  const int16_t y0 = i16 ( cy - ( 10 * sc ) / 2 );
  for ( int16_t r = 0; r < 10; r++ ) {
    int16_t c = 0;
    while ( c < 11 ) {
      if ( HEART [ r ] & ( 1U << ( 10 - c ) ) ) {
        int16_t e = c;
        while ( e + 1 < 11 && ( HEART [ r ] & ( 1U << ( 10 - ( e + 1 ) ) ) ) ) e = i16 ( e + 1 );
        for ( int16_t k = 0; k < sc; k++ ) {
          hspan ( i16 ( x0 + c * sc ), i16 ( x0 + ( e + 1 ) * sc - 1 ), i16 ( y0 + r * sc + k ), true );
        }
        c = i16 ( e + 1 );
      } else {
        c = i16 ( c + 1 );
      }
    }
  }
}

static void drawBlush ( int16_t x, int16_t y ) {    // three little slanted cheek lines
  for ( int16_t i = 0; i < 3; i++ ) {
    const int16_t bx = i16 ( x + i * 4 );
    setPx ( bx, i16 ( y + 2 ), true );
    setPx ( i16 ( bx + 1 ), i16 ( y + 1 ), true );
    setPx ( i16 ( bx + 2 ), y, true );
  }
}

static void drawNote ( int16_t x, int16_t y ) {    // music note
  fillEllipse ( x, y, 2, 2, true );
  for ( int16_t j = 1; j < 9; j++ ) setPx ( i16 ( x + 2 ), i16 ( y - j ), true );
  setPx ( i16 ( x + 3 ), i16 ( y - 8 ), true );
  setPx ( i16 ( x + 4 ), i16 ( y - 7 ), true );
  setPx ( i16 ( x + 4 ), i16 ( y - 6 ), true );
}

// horizontal wind streaks above and below the eyes: faster tilt = more and faster streaks
static void drawSpeedLines ( uint32_t now, float speed, bool toRight ) {
  static const int16_t Y [ 6 ] = { 6, 58, 11, 53, 3, 61 };
  const int16_t n              = f2i ( clampf ( ( speed - 8.0f ) / 6.0f, 0.0f, 6.0f ) );
  const uint32_t v             = 20U + static_cast< uint32_t > ( speed );
  for ( int16_t k = 0; k < n; k++ ) {
    const int16_t pos = u16 ( ( ( now * v ) / 100U + static_cast< uint32_t > ( k ) * 41U ) % 160U );
    const int16_t len = i16 ( 10 + k * 3 );
    const int16_t x   = toRight ? i16 ( pos - 16 ) : i16 ( 144 - pos - len );
    hspan ( x, i16 ( x + len ), Y [ k ], true );
  }
}

// rows of arrows streaming up (take-off) or down (landing) along both screen edges
static void drawFlow ( uint32_t now, bool up, uint32_t divMs ) {
  for ( uint32_t k = 0U; k < 3U; k++ ) {
    const int16_t pos = u16 ( ( ( now / divMs ) + k * 20U ) % 60U );
    const int16_t y   = up ? i16 ( 60 - pos ) : pos;
    drawChevron ( 6, y, up );
    drawChevron ( 122, y, up );
  }
}

// =====================================================================
//  CUTE EMOJI
// =====================================================================
enum EmojiKind : uint8_t { EMOJI_POSTFLIGHT_STAR,
                           EMOJI_ARM_WINK,
                           EMOJI_DISARM_SAD };

static bool emojiIsArm     = true;
static EmojiKind emojiKind = EMOJI_ARM_WINK;

static void pickEmoji ( bool arm, bool afterFlight ) {
  if ( arm ) {
    emojiKind = EMOJI_ARM_WINK;
  } else {
    emojiKind = afterFlight ? EMOJI_POSTFLIGHT_STAR : EMOJI_DISARM_SAD;
  }
  emojiIsArm = arm;
}

// open "D" mouth: flat top at cy, round bottom. tongue = dark cut-out at the bottom
static void drawGrinD ( int16_t cx, int16_t cy, int16_t a, int16_t b, bool tongue ) {
  const int32_t a2 = static_cast< int32_t > ( a ) * a;
  const int32_t b2 = static_cast< int32_t > ( b ) * b;
  for ( int16_t y = 0; y <= b; y++ ) {
    const int32_t t  = ( a2 * ( b2 - static_cast< int32_t > ( y ) * y ) ) / b2;
    const int16_t hw = isqrt ( t );
    hspan ( i16 ( cx - hw ), i16 ( cx + hw ), i16 ( cy + y ), true );
  }
  if ( tongue ) fillEllipse ( cx, i16 ( cy + b - 1 ), i16 ( a / 2 ), 3, false );
}

// sparkly star eye: + and x combined
static void drawStarEye ( int16_t cx, int16_t cy, int16_t r ) {
  const int16_t d = i16 ( ( r * 7 ) / 10 );
  drawLine ( i16 ( cx - r ), cy, i16 ( cx + r ), cy );
  drawLine ( cx, i16 ( cy - r ), cx, i16 ( cy + r ) );
  drawLine ( i16 ( cx - d ), i16 ( cy - d ), i16 ( cx + d ), i16 ( cy + d ) );
  drawLine ( i16 ( cx - d ), i16 ( cy + d ), i16 ( cx + d ), i16 ( cy - d ) );
}

// sunglasses lens with rounded corners
static void drawLens ( int16_t x, int16_t y, int16_t w, int16_t h ) {
  for ( int16_t j = 0; j < h; j++ ) {
    int16_t inset = 0;
    if ( j == 0 || j == h - 1 )
      inset = 2;
    else if ( j == 1 || j == h - 2 )
      inset = 1;
    hspan ( i16 ( x + inset ), i16 ( x + w - 1 - inset ), i16 ( y + j ), true );
  }
}

// s = ms since the emoji started
static void drawEmoji ( uint32_t s, uint32_t now ) {
  const int16_t by  = ( ( s / 130U ) & 1U ) ? 1 : 0;      // tiny happy bounce
  const int16_t tw  = ( ( now / 150U ) & 1U ) ? 3 : 2;    // sparkle twinkle
  const int16_t tw2 = i16 ( 5 - tw );
  const int16_t ey  = i16 ( 24 + by );

  if ( emojiIsArm ) {
    if ( s < EMOJI_MS / 2U ) {
      drawEye ( EYE_LX, ey, 11, 10, 0, 0, 4, 0 );
      drawHappyEye ( EYE_RX, i16 ( 18 + by ) );
      drawSmile ( 64, 40 );
      fillEllipse ( 71, 47, 3, 4, true );
      for ( int16_t j = 45; j < 51; j++ ) setPx ( 71, j, false );
      drawBlush ( 18, 38 );
      drawSparkle ( 120, 34, tw );
    } else {
      const int16_t ly = i16 ( 14 + by );
      drawLens ( 18, ly, 34, 14 );
      drawLens ( 76, ly, 34, 14 );
      hspan ( 52, 75, i16 ( ly + 2 ), true );
      hspan ( 52, 75, i16 ( ly + 3 ), true );
      hspan ( 10, 17, i16 ( ly + 2 ), true );
      hspan ( 110, 117, i16 ( ly + 2 ), true );
      for ( int16_t l = 0; l <= 58; l = i16 ( l + 58 ) ) {
        for ( int16_t i = 0; i < 5; i++ ) {
          setPx ( i16 ( 24 + l + i ), i16 ( ly + 11 - i ), false );
          setPx ( i16 ( 31 + l + i ), i16 ( ly + 11 - i ), false );
        }
      }
      drawSmile ( 68, 40 );
      drawSparkle ( 8, 34, tw );
      drawSparkle ( 120, 34, tw2 );
    }

  } else if ( emojiKind == EMOJI_POSTFLIGHT_STAR ) {
    drawStarEye ( EYE_LX, ey, 10 );
    drawStarEye ( EYE_RX, ey, 10 );
    drawGrinD ( 64, 40, 14, 9, false );
    drawSparkle ( 8, 34, tw );
    drawSparkle ( 120, 34, tw2 );
    drawSparkle ( 64, 6, tw );
  } else {
    drawXEye ( EYE_LX, ey );
    drawXEye ( EYE_RX, ey );
    for ( int16_t dx = -8; dx <= 8; dx++ ) {
      const int16_t y = i16 ( 45 - ( ( 64 - dx * dx ) / 16 ) );
      setPx ( i16 ( 64 + dx ), y, true );
    }
  }

  // Props in the corners spin up on arm and wind down on disarm.
  const uint32_t div = emojiIsArm ? 40U : ( 60U + ( s * 240U ) / 1000U );
  drawProp ( 9, 8, now, div );
  drawProp ( 119, 8, now, div );
  drawProp ( 9, 55, now, div );
  drawProp ( 119, 55, now, div );
}

// =====================================================================
//  TEXT
// =====================================================================
// visibleChars < 0 shows the whole string (typewriter effect otherwise)
static void drawCentered ( int16_t y, const char *text, int16_t visibleChars ) {
  const int16_t fullLen = i16 ( static_cast< int32_t > ( strlen ( text ) ) );
  const int16_t x       = i16 ( ( 128 - fullLen * CHAR_W ) / 2 );
  char buf [ 24 ];
  int16_t n = fullLen;
  if ( visibleChars >= 0 && visibleChars < n ) n = visibleChars;
  if ( n > 22 ) n = 22;
  memcpy ( buf, text, static_cast< size_t > ( n ) );
  buf [ n ] = '\0';
  Oled_DrawText ( fb, x < 0 ? 0 : x, y, buf );
}

// =====================================================================
//  LIFE: blink + gaze
// =====================================================================
static float lookX = 0.0f, lookY = 0.0f, lidCur = 100.0f, rollSm = 0.0f;
static int16_t jitterX = 0, jitterY = 0;
static uint32_t nextJitterMs = 0, nextBlinkMs = 0, blinkStartMs = 0;

static int16_t updateBlink ( uint32_t now ) {
  if ( now >= nextBlinkMs ) {
    blinkStartMs = now;
    nextBlinkMs  = now + 2500U + ( rnd ( ) % 2500U );
  }
  const uint32_t t = now - blinkStartMs;
  if ( t >= 160U ) return 0;
  return u16 ( ( t < 80U ) ? ( t * 100U / 80U ) : ( ( 160U - t ) * 100U / 80U ) );
}

static void updateLook ( uint32_t now, float tx, float ty, bool jitter ) {
  if ( now >= nextJitterMs ) {
    jitterX      = i16 ( static_cast< int16_t > ( rnd ( ) % 5U ) - 2 );
    jitterY      = i16 ( static_cast< int16_t > ( rnd ( ) % 3U ) - 1 );
    nextJitterMs = now + 500U + ( rnd ( ) % 900U );
  }
  const float jx = jitter ? static_cast< float > ( jitterX ) : 0.0f;
  const float jy = jitter ? static_cast< float > ( jitterY ) : 0.0f;
  lookX += ( ( tx + jx ) - lookX ) * 0.45f;
  lookY += ( ( ty + jy ) - lookY ) * 0.45f;
}

static int16_t clampLook ( float v ) {
  return f2i ( clampf ( v, -8.0f, 8.0f ) );
}

// =====================================================================
//  SLEEP: floating Zz at the top, snoring nose between the eyes,
//  snot bubble hanging from the nose (pops when the drone is moved)
// =====================================================================
static float bubbleR       = 0.0f;    // radius drawn last frame (0 = none showing)
static uint32_t popStartMs = 0, popUntil = 0, startleUntil = 0;
static int16_t popR = 0, popX = 0, popY = 0;

static void drawRing ( int16_t cx, int16_t cy, int16_t r ) {
  fillEllipse ( cx, cy, r, r, true );
  if ( r > 1 ) fillEllipse ( cx, cy, i16 ( r - 1 ), i16 ( r - 1 ), false );
}

// t = ms since deep sleep began, so the bubble always starts small
static void drawBubble ( uint32_t t ) {
  const float ph   = static_cast< float > ( t % BUBBLE_PERIOD_MS ) * ( 6.2832f / static_cast< float > ( BUBBLE_PERIOD_MS ) );
  const float k    = 0.5f - 0.5f * cosf ( ph );    // 0 -> 1 -> 0
  bubbleR          = BUBBLE_MIN_R + ( BUBBLE_MAX_R - BUBBLE_MIN_R ) * k;
  const int16_t r  = f2i ( bubbleR + 0.5f );
  const int16_t cy = i16 ( BUBBLE_Y + r );    // hangs from the nose
  drawRing ( BUBBLE_X, cy, r );
  if ( r >= 4 ) {    // shine
    setPx ( i16 ( BUBBLE_X - r / 2 ), i16 ( cy - r / 2 ), true );
    setPx ( i16 ( BUBBLE_X - r / 2 + 1 ), i16 ( cy - r / 2 ), true );
  }
}

// small nose between the eyes with two nostrils: flares and twitches when the bubble starts to grow
static void drawSnoreNose ( uint32_t t ) {
  const uint32_t ph    = t % BUBBLE_PERIOD_MS;
  const bool blowing   = ph < BUBBLE_PERIOD_MS / 2U;                        // bubble is growing
  const int16_t twitch = ( ph < 240U && ( ( ph / 80U ) & 1U ) ) ? 1 : 0;    // little snore twitch
  const int16_t cx     = i16 ( BUBBLE_X + twitch );
  const int16_t hw     = blowing ? 6 : 5;
  fillEllipse ( cx, NOSE_Y, hw, 4, true );
  setPx ( i16 ( cx - 2 ), i16 ( NOSE_Y + 1 ), false );    // nostrils
  setPx ( i16 ( cx + 2 ), i16 ( NOSE_Y + 1 ), false );
}

// three letters drift up and to the right: small z first, bigger Z later
static void drawSnoreZ ( uint32_t t ) {
  for ( uint32_t k = 0U; k < 3U; k++ ) {
    const uint32_t ph = ( t + k * 700U ) % 2100U;
    const int16_t x   = u16 ( 84U + ( ph * 32U ) / 2100U );
    const int16_t y   = u16 ( 14U - ( ph * 14U ) / 2100U );
    Oled_DrawText ( fb, x, y, ( ph < 1000U ) ? "z" : "Z" );
  }
}

static void startPop ( uint32_t now ) {
  if ( bubbleR < 1.5f ) {
    bubbleR = 0.0f;
    return;
  }
  popR         = f2i ( bubbleR + 0.5f );
  popX         = BUBBLE_X;
  popY         = i16 ( BUBBLE_Y + popR );
  popStartMs   = now;
  popUntil     = now + POP_MS;
  startleUntil = now + STARTLE_MS;
  bubbleR      = 0.0f;
}

static void drawPop ( uint32_t now ) {
  if ( now >= popUntil ) return;
  static const float PC [ 8 ] = { 1.0f, 0.7071f, 0.0f, -0.7071f, -1.0f, -0.7071f, 0.0f, 0.7071f };
  static const float PS [ 8 ] = { 0.0f, 0.7071f, 1.0f, 0.7071f, 0.0f, -0.7071f, -1.0f, -0.7071f };
  const uint32_t t            = now - popStartMs;
  const float rad             = static_cast< float > ( popR ) + static_cast< float > ( t ) * 0.05f;    // fragments fly out
  if ( t < 100U ) drawRing ( popX, popY, i16 ( popR + 1 ) );                                           // flash
  for ( int16_t k = 0; k < 8; k++ ) {
    thickPx ( i16 ( popX + f2i ( rad * PC [ k ] ) ), i16 ( popY + f2i ( rad * PS [ k ] ) ) );
    if ( t < 250U ) {
      setPx ( i16 ( popX + f2i ( rad * 0.55f * PC [ k ] ) ), i16 ( popY + f2i ( rad * 0.55f * PS [ k ] ) ), true );
    }
  }
}

// =====================================================================
//  GYRO MOTION  (bench: eyes shake when you move the drone)
//  Uses only angle changes + yaw rate, so no extra sensor API is needed.
// =====================================================================
static bool motionInit       = false;
static uint32_t prevSampleMs = 0, lastMoveMs = 0;
static float prevRoll = 0.0f, prevPitch = 0.0f;
static float motionSm      = 0.0f;    // smoothed angular activity, deg/s
static float benchShake    = 0.0f;    // eye shake in px for the disarmed face
static float shakeLoad     = 0.0f;    // how long the drone has been shaken hard (ms)
static uint32_t dizzyUntil = 0, crashUntil = 0;

static void updateMotion ( uint32_t now, const Drone &d ) {
  if ( ! motionInit ) {
    prevRoll     = d.roll;
    prevPitch    = d.pitch;
    prevSampleMs = now;
    motionInit   = true;
    return;
  }
  const uint32_t dtMs = now - prevSampleMs;
  if ( dtMs == 0U ) return;
  prevSampleMs   = now;
  const float dt = static_cast< float > ( dtMs ) / 1000.0f;

  const float raw = ( fabsf ( d.roll - prevRoll ) + fabsf ( d.pitch - prevPitch ) ) / dt
                    + fabsf ( d.yawRateCw );
  prevRoll        = d.roll;
  prevPitch       = d.pitch;
  motionSm += ( raw - motionSm ) * 0.35f;

  if ( motionSm > MOVE_THRESH_DPS ) lastMoveMs = now;

  const float target = clampf ( ( motionSm - MOVE_THRESH_DPS ) / SHAKE_FULL_DPS, 0.0f, 1.0f ) * SHAKE_MAX_PX;
  benchShake += ( target - benchShake ) * 0.5f;

  // shaken violently for a while on the bench -> gets dizzy
  if ( ! d.armed && motionSm > SHAKE_DIZZY_DPS ) {
    shakeLoad += static_cast< float > ( dtMs );
  } else {
    shakeLoad = ( shakeLoad > static_cast< float > ( dtMs ) ) ? ( shakeLoad - static_cast< float > ( dtMs ) * 0.5f ) : 0.0f;
  }
  if ( shakeLoad > SHAKE_DIZZY_MS ) {
    dizzyUntil = now + 2000U;
    shakeLoad  = 0.0f;
  }
}

// =====================================================================
//  MOOD ENGINE  (real activity -> mood)
// =====================================================================
enum Mood : uint8_t {
  MOOD_SLEEP,
  MOOD_IDLE,
  MOOD_HELLO,
  MOOD_DEV,
  MOOD_READY,
  MOOD_ARMED,
  MOOD_TAKEOFF,
  MOOD_FLY,
  MOOD_LAND,
  MOOD_GOODJOB,
  MOOD_TIRED,
  MOOD_CRITICAL,
  MOOD_LOST,
  MOOD_DIZZY,
  MOOD_CRASH,
  MOOD_CALIB,
  MOOD_ERROR,
  MOOD_BOOT,
  MOOD_DISARM,
  MOOD_EMOJI
};

static Mood curMood       = MOOD_SLEEP;
static uint32_t moodSince = 0;

// timed one-shot moods, with up to two follow-ups (e.g. emoji -> ready, goodjob -> emoji -> disarm)
static Mood oneShotMood = MOOD_SLEEP, chainMood = MOOD_SLEEP, chain2Mood = MOOD_SLEEP;
static uint32_t oneShotUntil = 0, chainMs = 0, chain2Ms = 0;
static uint32_t oneShotEpoch = 0, seenEpoch = 0;    // bumps on every new one-shot step so the animation restarts

static bool hasFlown = false, landing = false, takingOff = false;
static bool hasLandedAfterFlight = false;
static bool prevInit = false, prevArmed = false, prevArmSwitchOn = false;
static uint32_t pendingDisarmAt = 0;    // disarm reaction waits a moment for a crash flag
static bool disarmAfterFlight   = false;

static void triggerOneShot ( Mood m, uint32_t durMs, uint32_t now ) {
  oneShotMood  = m;
  oneShotUntil = now + durMs;
  chainMs      = 0U;
  chain2Ms     = 0U;
  oneShotEpoch++;
}

static void startHello ( uint32_t now ) {
  triggerOneShot ( MOOD_BOOT, 1400U, now );    // LINKING... then HELLO! then DEV MODE
  chainMood  = MOOD_HELLO;
  chainMs    = 2800U;
  chain2Mood = MOOD_DEV;
  chain2Ms   = 2200U;
}

static void startArmSequence ( uint32_t now ) {
  pickEmoji ( true, false );    // wink, goggles, then ARMING... / READY!
  triggerOneShot ( MOOD_EMOJI, EMOJI_MS, now );
  chainMood = MOOD_READY;
  chainMs   = 2400U;
}

static void startDisarmSequence ( uint32_t now, bool afterFlight ) {
  pickEmoji ( false, afterFlight );
  if ( afterFlight ) {    // GOOD JOB -> cute emoji -> power down
    triggerOneShot ( MOOD_GOODJOB, 2500U, now );
    chainMood  = MOOD_EMOJI;
    chainMs    = EMOJI_MS;
    chain2Mood = MOOD_DISARM;
    chain2Ms   = 2000U;
  } else {    // cute emoji -> power down
    triggerOneShot ( MOOD_EMOJI, EMOJI_MS, now );
    chainMood = MOOD_DISARM;
    chainMs   = 2000U;
  }
}

static void updateEvents ( uint32_t now, const Drone &d ) {
  // advance a one-shot chain
  if ( oneShotUntil != 0U && now >= oneShotUntil ) {
    if ( chainMs != 0U ) {
      oneShotMood  = chainMood;
      oneShotUntil = now + chainMs;
      oneShotEpoch++;
      chainMood = chain2Mood;    // shift the chain along
      chainMs   = chain2Ms;
      chain2Ms  = 0U;
    } else {
      oneShotUntil = 0U;
    }
  }

  // crash flag is only active ~0.3 s: keep the crash face for 4 s
  if ( d.crashed ) crashUntil = now + 4000U;

  // arm / disarm events
  if ( prevInit ) {
    const bool armSwitchPressed  = d.armSwitchOn && ! prevArmSwitchOn;
    const bool armSwitchReleased = ! d.armSwitchOn && prevArmSwitchOn;

    if ( armSwitchPressed ) {
      startArmSequence ( now );
    }

    if ( armSwitchReleased && ( d.armed || prevArmed ) ) {
      disarmAfterFlight = hasFlown && hasLandedAfterFlight;
      pendingDisarmAt   = now + DISARM_GRACE_MS;
    }

    if ( d.armed && ! prevArmed ) {
      pendingDisarmAt              = 0U;
      hasLandedAfterFlight         = false;
      const bool armSequenceActive = now < oneShotUntil
                                     && ( ( oneShotMood == MOOD_EMOJI && emojiIsArm ) || oneShotMood == MOOD_READY );
      if ( ! armSequenceActive ) startArmSequence ( now );
    } else if ( ! d.armed && prevArmed ) {
      if ( pendingDisarmAt == 0U ) {
        disarmAfterFlight = hasFlown && hasLandedAfterFlight;
        pendingDisarmAt   = now + DISARM_GRACE_MS;
      }
    }
  }
  prevInit        = true;
  prevArmed       = d.armed;
  prevArmSwitchOn = d.armSwitchOn;

  // disarm reaction after the grace time (GOOD JOB only after a real flight, never after a crash)
  if ( pendingDisarmAt != 0U && now >= pendingDisarmAt ) {
    pendingDisarmAt = 0U;
    if ( now >= crashUntil ) startDisarmSequence ( now, disarmAfterFlight );
  }

  // flight phase tracking
  if ( ! d.armed ) {
    hasFlown             = false;
    hasLandedAfterFlight = false;
    landing              = false;
    takingOff            = false;
  } else {
    if ( d.altCm > FLOWN_ALT_CM ) hasFlown = true;
    if ( hasLandedAfterFlight && ( d.vzCms > TAKEOFF_VZ_CMS || d.altCm >= LAND_ALT_CM ) ) {
      hasLandedAfterFlight = false;
    }
    if ( hasFlown && d.altCm < GROUND_ALT_CM && fabsf ( d.vzCms ) < 8.0f ) {
      hasLandedAfterFlight = true;
    }

    // landing: sinking low. Ends when climbing again, high again, or touched down.
    if ( hasFlown && d.vzCms < LAND_VZ_CMS && d.altCm < LAND_ALT_CM ) {
      landing = true;
    } else if ( d.vzCms > 10.0f || d.altCm >= LAND_ALT_CM || ( d.altCm < GROUND_ALT_CM && fabsf ( d.vzCms ) < 8.0f ) ) {
      landing = false;
    }

    // take-off: climbing and still low. Latches until the climb stops or it is high enough.
    if ( ! landing && d.vzCms > TAKEOFF_VZ_CMS && d.altCm < TAKEOFF_ALT_CM ) {
      takingOff = true;
    } else if ( landing || d.altCm >= TAKEOFF_ALT_CM || d.vzCms < 2.0f ) {
      takingOff = false;
    }
  }

  if ( d.armed && ( fabsf ( d.roll ) > TILT_DIZZY_DEG || fabsf ( d.pitch ) > TILT_DIZZY_DEG ) ) {
    dizzyUntil = now + 1500U;
  }
}

static Mood pickMood ( uint32_t now, const Drone &d ) {
  if ( now < crashUntil ) return MOOD_CRASH;    // 1. emergencies
  if ( d.batLevel >= 2U ) return MOOD_CRITICAL;
  if ( d.calibrating ) return MOOD_CALIB;
  if ( d.signalLoss ) return MOOD_LOST;
  if ( now < dizzyUntil ) return MOOD_DIZZY;
  const bool disarmSequence = now < oneShotUntil && ! emojiIsArm
                              && ( oneShotMood == MOOD_GOODJOB || oneShotMood == MOOD_EMOJI || oneShotMood == MOOD_DISARM );
  if ( disarmSequence ) return oneShotMood;
  if ( d.needCompass && ! d.armed ) return MOOD_ERROR;
  // 2. timed events (the arming sequence gives way once the drone is actually lifting off)
  const bool armSeq = ( oneShotMood == MOOD_READY ) || ( oneShotMood == MOOD_EMOJI && emojiIsArm );
  if ( now < oneShotUntil && ! ( armSeq && d.armed && ( takingOff || landing ) ) ) {
    return oneShotMood;
  }
  if ( ! d.armed ) {    // 3. on the bench
    if ( d.batLevel == 1U ) return MOOD_TIRED;
    return ( ( now - lastMoveMs ) < IDLE_AWAKE_MS ) ? MOOD_IDLE : MOOD_SLEEP;
  }
  if ( landing ) return MOOD_LAND;    // 4. armed
  if ( takingOff ) return MOOD_TAKEOFF;
  if ( ! hasFlown || ( d.altCm < GROUND_ALT_CM && fabsf ( d.vzCms ) < 8.0f ) ) return MOOD_ARMED;
  return MOOD_FLY;
}

// =====================================================================
//  FACE RENDER
// =====================================================================
// ---------- idle antics: little random performances while awake on the bench ----------
static const int8_t AN_NONE = -1, AN_LOOK = 0, AN_WINK = 1, AN_CROSS = 2, AN_ROLL = 3,
                    AN_WHISTLE = 4, AN_SNEEZE = 5, AN_LOVE = 6, AN_TILT = 7, AN_COUNT = 8;
static const uint32_t ANTIC_DUR [ 8 ] = { 1600U, 1200U, 1500U, 1500U, 2600U, 2200U, 2400U, 1800U };
static int8_t anticType = AN_NONE, lastAntic = AN_NONE;
static uint32_t anticStart = 0, anticDur = 0, nextAnticMs = 0;

static uint32_t anticGap ( void ) {    // pause before the next antic
  return SIM_MODE ? ( 600U + rnd ( ) % 600U ) : ( 4000U + rnd ( ) % 5000U );
}

static void updateAntics ( uint32_t now, bool enabled ) {
  if ( ! enabled ) {    // busy with something else: restart the timer
    anticType   = AN_NONE;
    nextAnticMs = now + anticGap ( );
    return;
  }
  if ( anticType != AN_NONE ) {
    if ( now - anticStart >= anticDur ) {
      anticType   = AN_NONE;
      nextAnticMs = now + anticGap ( );
    }
    return;
  }
  if ( now >= nextAnticMs ) {
    int8_t t = static_cast< int8_t > ( rnd ( ) % static_cast< uint32_t > ( AN_COUNT ) );
    if ( t == lastAntic ) t = static_cast< int8_t > ( ( t + 1 ) % AN_COUNT );
    anticType  = t;
    lastAntic  = t;
    anticStart = now;
    anticDur   = ANTIC_DUR [ t ];
  }
}

// battery warning drawn on top of the flight faces
static void drawLowBatOverlay ( uint32_t now, int16_t soc ) {
  drawBatteryInfo ( soc, ( ( now / 500U ) & 1U ) != 0U, 2 );
  drawDrop ( 64, u16 ( 4U + ( ( now % 1600U ) * 20U ) / 1600U ) );    // sweat drop slides down the forehead
}

static void renderFace ( uint32_t now, const Drone &d ) {
  const uint32_t s     = now - moodSince;
  const int16_t bob    = ( ( now % 3200U ) < 1600U ) ? 0 : 1;
  const uint32_t swRaw = s / 70U;
  const int16_t sw     = u16 ( swRaw > 100U ? 100U : swRaw );              // typewriter chars
  const int16_t soc    = ( d.soc > 100U ) ? i16 ( -1 ) : i16 ( d.soc );    // -1 = unknown
  const bool blinkOn   = ( ( now / 500U ) & 1U ) != 0U;
  const bool lowFlight = d.armed && d.batLevel == 1U;

  float tx = 0.0f, ty = 0.0f, lidTarget = 0.0f, slant = 0.0f, moodShake = 0.0f;
  int16_t ea = EYE_A, eb = i16 ( EYE_B + bob ), pr = 6, cy = EY_FREE;
  bool jitter = true;

  // idle antics: only while awake, undisturbed and not startled
  updateAntics ( now, curMood == MOOD_IDLE && now >= startleUntil && benchShake < 0.5f );
  const uint32_t at = now - anticStart;
  gWinkR            = 0;
  gCross            = 0;
  float rollBias    = 0.0f;
  if ( anticType == AN_TILT ) {    // curious head tilt, there and back
    rollBias = 15.0f * sinf ( 3.1416f * static_cast< float > ( at ) / static_cast< float > ( anticDur ) );
  }

  // smoothed roll: eyes tilt with the drone while it is awake and following the gyro
  const bool tilting = ( curMood == MOOD_IDLE || curMood == MOOD_ARMED || curMood == MOOD_TAKEOFF || curMood == MOOD_FLY || curMood == MOOD_LAND );
  rollSm += ( ( tilting ? clampf ( d.roll, -ROLL_MAX_DEG, ROLL_MAX_DEG ) : 0.0f ) + rollBias - rollSm ) * 0.25f;

  // ---------- per-mood parameters ----------
  switch ( curMood ) {
    case MOOD_SLEEP:    // drowsy first (eyes droop), then eyes shut for deep sleep
      lidTarget = ( s > DEEP_SLEEP_MS ) ? 100.0f : 55.0f;
      ty        = 3.0f;
      break;

    case MOOD_IDLE:    // pupils slide towards the low side; tilt the drone and the eyes follow
      tx = clampf ( d.roll * 0.35f, -8.0f, 8.0f );
      ty = clampf ( d.pitch * 0.35f, -8.0f, 8.0f );
      if ( now < startleUntil ) {    // bubble just popped: wide-eyed startle
        tx        = 0.0f;
        ty        = 0.0f;
        ea        = static_cast< int16_t > ( EYE_A + 2 );
        eb        = static_cast< int16_t > ( EYE_B + 3 );
        pr        = 4;
        lidTarget = 0.0f;
        lidCur    = 0.0f;
        jitter    = false;
        moodShake = 3.0f;
      } else if ( benchShake > 0.5f ) {    // being shaken: squint, tiny pupils
        lidTarget = 25.0f;
        pr        = 5;
        jitter    = false;
      } else if ( anticType != AN_NONE ) {
        jitter = false;
        switch ( anticType ) {
          case AN_LOOK:    // darts left and right
            tx = ( ( at / 400U ) & 1U ) ? 8.0f : -8.0f;
            ty = 0.0f;
            break;
          case AN_WINK:
            gWinkR = ( at >= 200U && at < 900U ) ? 100 : 0;
            tx     = 0.0f;
            ty     = 0.0f;
            break;
          case AN_CROSS:
            gCross = ( at > 250U && at < 1250U ) ? 4 : 0;
            tx     = 0.0f;
            ty     = 0.0f;
            pr     = 5;
            break;
          case AN_ROLL: {    // rolls its eyes in a circle
            const float a = static_cast< float > ( at ) * ( 6.2832f / 1500.0f );
            tx            = 7.0f * cosf ( a );
            ty            = 5.0f * sinf ( a );
            break;
          }
          case AN_WHISTLE:
            tx        = 0.0f;
            ty        = -4.0f;
            lidTarget = 30.0f;
            break;
          case AN_SNEEZE:    // AH... AH... ACHOO!
            cy = EY_TXT;
            tx = 0.0f;
            ty = -5.0f;
            if ( at < 900U ) {
              lidTarget = 15.0f + static_cast< float > ( at ) / 30.0f;
            } else {
              lidTarget = 100.0f;
              if ( at < 1300U ) moodShake = 4.0f;
            }
            break;
          case AN_LOVE:
            tx = 0.0f;
            ty = 0.0f;
            break;
          case AN_TILT:    // curious, one eyebrow up
            tx    = 4.0f;
            ty    = -2.0f;
            slant = 0.12f;
            break;
          default:
            break;
        }
      }
      break;

    case MOOD_DEV:
      cy = EY_TXT;
      tx = 6.0f * sinf ( static_cast< float > ( now ) / 700.0f );    // reading code left-right
      ty = 1.0f;
      break;

    case MOOD_ARMED:    // motors armed, still on the ground: alert, focused, vibrating
      ea        = static_cast< int16_t > ( EYE_A + 1 );
      eb        = static_cast< int16_t > ( EYE_B + 2 );
      pr        = 5;
      ty        = -3.0f;
      slant     = 0.22f;
      jitter    = false;
      moodShake = 1.0f;
      break;

    case MOOD_TAKEOFF:    // leaving the ground: big eyes, big pupils, looking up
      ea        = static_cast< int16_t > ( EYE_A + 2 );
      eb        = static_cast< int16_t > ( EYE_B + 3 );
      pr        = 7;
      ty        = -8.0f;
      jitter    = false;
      moodShake = 1.5f;
      cy        = ( s < 1400U ) ? EY_TXT : EY_FREE;    // makes room for the caption, then re-centres
      break;

    case MOOD_FLY:
      pr     = 7;
      ea     = static_cast< int16_t > ( EYE_A + 1 );
      eb     = static_cast< int16_t > ( EYE_B + 1 );
      jitter = false;
      tx     = clampf ( d.yawRateCw * 0.05f, -8.0f, 8.0f );    // yaw -> look into the turn
      ty     = clampf ( d.pitch * 0.3f, -8.0f, 8.0f );         // nose down -> look down
      {
        const float tilt = fmaxf ( fabsf ( d.roll ), fabsf ( d.pitch ) );
        slant            = clampf ( ( tilt - 10.0f ) / 40.0f, 0.0f, 1.0f ) * 0.3f;    // determined at speed
      }
      break;

    case MOOD_LAND:    // sinking: relaxes more the closer it gets to the ground
      lidTarget = ( d.altCm < FLOWN_ALT_CM ) ? 70.0f : 45.0f;
      ty        = 5.0f;
      jitter    = false;
      break;

    case MOOD_TIRED: {    // low battery on the bench: lively and tired
      cy                 = EY_TXT;
      const uint32_t cyc = s % 9000U;
      lidTarget          = 38.0f;
      slant              = -0.3f;
      ty                 = 3.0f;
      if ( cyc >= 2500U && cyc < 3800U ) {    // peeks up at the battery icon
        tx        = 8.0f;
        ty        = -5.0f;
        lidTarget = 22.0f;
        jitter    = false;
      } else if ( cyc >= 5200U && cyc < 7600U ) {    // yawn
        lidTarget = 100.0f;
        jitter    = false;
      } else if ( cyc >= 7600U && cyc < 8300U ) {    // sigh
        ty        = 5.0f;
        lidTarget = 55.0f;
      }
      if ( cyc >= 8300U ) moodShake = 1.0f;    // shiver
      break;
    }

    case MOOD_CRITICAL:    // panic
      cy        = EY_TXT;
      ea        = static_cast< int16_t > ( EYE_A + 1 );
      eb        = static_cast< int16_t > ( EYE_B + 2 );
      pr        = 4;
      moodShake = 2.0f;
      break;

    case MOOD_LOST:
      cy = EY_TXT;
      tx = 8.0f * sinf ( static_cast< float > ( now ) / 400.0f );
      break;

    case MOOD_CALIB:
      cy        = EY_TXT;
      lidTarget = 100.0f;
      jitter    = false;
      break;

    case MOOD_CRASH:
      cy        = EY_TXT;
      moodShake = ( s < 1200U ) ? 4.0f : ( ( s < 2200U ) ? 1.5f : 0.0f );
      break;

    case MOOD_READY:    // arming: determined eyes shake while the props spin up, then happy
      cy = EY_TXT;
      if ( s < 1100U ) {
        ea        = static_cast< int16_t > ( EYE_A + 1 );
        eb        = static_cast< int16_t > ( EYE_B + 2 );
        pr        = 5;
        ty        = -3.0f;
        slant     = 0.22f;
        jitter    = false;
        moodShake = 0.5f + static_cast< float > ( s ) / 600.0f;
      }
      break;

    case MOOD_BOOT:    // Developer Mode just switched on: eyes power up
      cy        = EY_TXT;
      lidTarget = 0.0f;
      break;

    case MOOD_DISARM:    // eyes droop while props wind down, then close
      cy     = EY_TXT;
      jitter = false;
      if ( s < 1000U ) {
        lidTarget = 55.0f;
        slant     = -0.2f;
        ty        = 2.0f;
      } else {
        lidTarget = 100.0f;
      }
      break;

    default:    // HELLO, GOODJOB, DIZZY, ERROR, EMOJI: drawn by their own code
      cy = EY_TXT;
      break;
  }

  // glide between eye heights (centred <-> caption layout) instead of jumping
  static float cySm = static_cast< float > ( EY_FREE );
  cySm += ( static_cast< float > ( cy ) - cySm ) * 0.3f;
  cy = f2i ( cySm + 0.5f );

  // low battery while flying: worried eyes
  if ( lowFlight && ( curMood == MOOD_ARMED || curMood == MOOD_TAKEOFF || curMood == MOOD_FLY ) ) {
    slant -= 0.2f;
  }

  // shake: bench movement of the drone, plus whatever the mood adds
  const float shake = fmaxf ( d.armed ? 0.0f : benchShake, moodShake );
  const int16_t amp = f2i ( shake + 0.5f );
  if ( amp > 0 ) {
    gShX = i16 ( static_cast< int16_t > ( rnd ( ) % ( 2U * static_cast< uint32_t > ( amp ) + 1U ) ) - amp );
    gShY = i16 ( static_cast< int16_t > ( rnd ( ) % ( static_cast< uint32_t > ( amp ) + 1U ) ) - amp / 2 );
  } else {
    gShX = 0;
    gShY = 0;
  }

  // lid easing + blink
  lidCur += ( lidTarget - lidCur ) * 0.12f;
  const int16_t blink = updateBlink ( now );
  int16_t lid         = f2i ( lidCur );
  if ( blink > lid ) lid = blink;

  updateLook ( now, tx, ty, jitter );
  const int16_t lx = clampLook ( lookX ), ly = clampLook ( lookY );

  // ---------- draw ----------
  switch ( curMood ) {
    case MOOD_SLEEP:
      drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, 0.0f );
      if ( s > DEEP_SLEEP_MS ) {
        const uint32_t t = s - DEEP_SLEEP_MS;
        drawSnoreZ ( t );       // floating z Z at the top
        drawBubble ( t );       // bubble hangs from the nose
        drawSnoreNose ( t );    // keep the nose visible over the bubble's top edge
      } else {
        bubbleR = 0.0f;
      }
      break;

    case MOOD_IDLE:
      if ( anticType == AN_LOVE ) {    // heart eyes, hearts float up
        const int16_t beat = ( ( at / 250U ) & 1U ) ? 0 : 1;
        drawHeart ( EYE_LX, i16 ( cy - beat ), 2 );
        drawHeart ( EYE_RX, i16 ( cy - beat ), 2 );
        static const int16_t HX [ 3 ] = { 64, 9, 119 };
        for ( uint32_t k = 0U; k < 3U; k++ ) {
          const uint32_t ph = ( at + k * 400U ) % 1200U;
          drawHeart ( HX [ k ], i16 ( 54 - static_cast< int32_t > ( ph / 22U ) ), 1 );
        }
      } else {
        drawEyes ( rollSm, cy, ea, eb, lx, ly, pr, lid, slant );
      }
      if ( now < startleUntil ) Oled_DrawText ( fb, 61, 2, "!" );
      if ( anticType == AN_WHISTLE ) {    // pursed lips and floating notes
        drawMouth ( 64, 47, 2, 3 );
        for ( uint32_t k = 0U; k < 3U; k++ ) {
          const uint32_t ph = ( at + k * 800U ) % 2400U;
          drawNote ( i16 ( 112 + ( ( ( ph / 200U ) & 1U ) ? 3 : 0 ) ), i16 ( 56 - static_cast< int32_t > ( ph / 48U ) ) );
        }
      } else if ( anticType == AN_SNEEZE ) {
        if ( at < 900U ) {
          drawCentered ( 50, "AH...", -1 );
        } else {
          drawCentered ( 50, "ACHOO!", -1 );
          if ( at < 1300U ) {    // spray
            const int16_t r = u16 ( ( at - 900U ) / 12U );
            for ( int16_t k = -2; k <= 2; k++ ) thickPx ( i16 ( 64 + ( k * r ) / 2 ), i16 ( 40 + r / 2 ) );
          }
        }
      }
      break;

    case MOOD_HELLO:
      if ( s < 900U ) {    // eyes open first, then happy
        drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, 0.0f );
      } else {
        drawHappyEye ( EYE_LX, i16 ( EY_TXT + 4 - bob ) );
        drawHappyEye ( EYE_RX, i16 ( EY_TXT + 4 - bob ) );
        drawSmile ( 64, 40 );
        drawBlush ( 18, 38 );
        drawBlush ( 98, 38 );
        drawCentered ( 50, "HELLO!", u16 ( ( s - 900U ) / 70U ) );
      }
      break;

    case MOOD_EMOJI:    // 1 s cute emoji on arm / disarm
      drawEmoji ( s, now );
      break;

    case MOOD_DISARM: {
      const uint32_t div = ( s < 1000U ) ? ( 40U + ( s * 260U ) / 1000U ) : 100000U;    // props wind down, then stop
      drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, ( s < 1000U ) ? slant : 0.0f );
      if ( s < 1000U ) {
        drawCentered ( 46, "DISARMING...", sw );
        drawProgress ( 24, 57, 80, 5, u16 ( 100U - ( s * 100U ) / 1000U ) );    // bar drains
      } else {
        drawSmile ( 64, 40 );
        drawCentered ( 50, "MOTORS OFF", u16 ( ( s - 1000U ) / 70U ) );
      }
      drawProp ( 9, 8, now, div );
      drawProp ( 119, 8, now, div );
      drawProp ( 9, 55, now, div );
      drawProp ( 119, 55, now, div );
      break;
    }

    case MOOD_BOOT: {
      drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, 0.0f );
      if ( s < 700U ) hspan ( 0, 127, u16 ( ( s * 64U ) / 700U ), true );    // scanline sweeps down
      const uint32_t lvl = 1U + ( s * 4U ) / 1400U;                          // Wi-Fi bars fill up
      drawSignal ( 106, 10, u16 ( lvl > 4U ? 4U : lvl ) );
      drawCentered ( 50, "LINKING...", sw );
      break;
    }

    case MOOD_DEV:
      drawEyes ( 0.0f, EY_TXT, ea, eb, lx, ly, pr, lid, 0.0f );
      Oled_DrawText ( fb, 104, 2, "</>" );
      drawSignal ( 6, 10, 4 );    // linked
      drawCentered ( 50, "DEV MODE", sw );
      if ( sw >= 8 && ( ( now / 400U ) & 1U ) ) {    // blinking terminal cursor
        for ( int16_t j = 50; j < 57; j++ ) hspan ( 89, 93, j, true );
      }
      break;

    case MOOD_READY: {
      const uint32_t div = ( s < 1100U ) ? ( 200U - ( s * 150U ) / 1100U ) : 40U;    // props spin up
      if ( s < 1100U ) {
        drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, slant );
        drawCentered ( 46, "ARMING...", sw );
        drawProgress ( 24, 57, 80, 5, u16 ( ( s * 100U ) / 1100U ) );
        drawLock ( 58, 18, s >= 500U );    // padlock clicks open
      } else {
        drawHappyEye ( EYE_LX, i16 ( EY_TXT + 4 - bob ) );
        drawHappyEye ( EYE_RX, i16 ( EY_TXT + 4 - bob ) );
        drawSmile ( 64, 40 );
        drawBlush ( 18, 38 );
        drawBlush ( 98, 38 );
        drawCentered ( 50, "READY!", u16 ( ( s - 1100U ) / 70U ) );
      }
      drawProp ( 9, 8, now, div );
      drawProp ( 119, 8, now, div );
      drawProp ( 9, 55, now, div );
      drawProp ( 119, 55, now, div );
      if ( s < 1100U ) drawStars ( now );    // orbiting sparkles on the arm-button animation
      break;
    }

    case MOOD_ARMED:
      drawEyes ( rollSm, cy, ea, eb, lx, ly, pr, lid, slant );
      drawProp ( 9, 55, now, 50U );
      drawProp ( 119, 55, now, 50U );
      if ( lowFlight ) drawLowBatOverlay ( now, soc );
      break;

    case MOOD_TAKEOFF:
      drawEyes ( rollSm, cy, ea, eb, lx, ly, pr, lid, slant );
      drawFlow ( now, true, 18U );
      if ( s < 1400U ) {    // lift-off burst
        drawCentered ( 50, "TAKE OFF!", sw );
        const int16_t r1 = u16 ( 2U + ( s % 700U ) / 100U );    // dust puffs expand at the bottom
        const int16_t r2 = u16 ( 2U + ( ( s + 350U ) % 700U ) / 100U );
        drawRing ( 22, 61, r1 );
        drawRing ( 106, 61, r2 );
      }
      if ( lowFlight ) drawLowBatOverlay ( now, soc );
      break;

    case MOOD_FLY: {
      drawEyes ( rollSm, cy, ea, eb, lx, ly, pr, lid, slant );
      const float speed = fmaxf ( fabsf ( d.roll ), fabsf ( d.pitch ) );
      if ( speed > 10.0f ) drawSpeedLines ( now, speed, d.roll < 0.0f );    // wind streaks
      if ( lowFlight ) drawLowBatOverlay ( now, soc );
      break;
    }

    case MOOD_LAND: {
      drawEyes ( rollSm, cy, ea, eb, lx, ly, pr, lid, 0.0f );
      drawFlow ( now, false, 45U );
      const float rise = clampf ( ( LAND_ALT_CM - d.altCm ) / LAND_ALT_CM, 0.0f, 1.0f );
      const int16_t gy = i16 ( 63 - f2i ( rise * 9.0f ) );    // the ground rises to meet it
      for ( int16_t gx = 0; gx < 128; gx = i16 ( gx + 8 ) ) hspan ( gx, i16 ( gx + 4 ), gy, true );
      if ( d.altCm < 25.0f ) drawSmile ( 64, 40 );    // nearly down: smiles
      if ( lowFlight ) drawLowBatOverlay ( now, soc );
      break;
    }

    case MOOD_GOODJOB:
      if ( s < 1100U ) {
        drawHappyEye ( EYE_LX, i16 ( EY_TXT + 4 ) );
        drawEye ( EYE_RX, EY_TXT, EYE_A, EYE_B, 0, 0, 6, ( s < 400U ) ? 0 : lid );    // wink
      } else {                                                                        // then heart eyes, beating
        const int16_t hb = ( ( s / 250U ) & 1U ) ? 0 : 1;
        drawHeart ( EYE_LX, i16 ( EY_TXT - hb ), 2 );
        drawHeart ( EYE_RX, i16 ( EY_TXT - hb ), 2 );
      }
      drawBlush ( 18, 38 );
      drawBlush ( 98, 38 );
      drawSmile ( 64, 40 );
      {
        const int16_t tw = ( ( now / 150U ) & 1U ) ? 3 : 2;    // twinkle
        drawSparkle ( 8, 12, tw );
        drawSparkle ( 120, 12, i16 ( 5 - tw ) );
        drawSparkle ( 6, 36, i16 ( 5 - tw ) );
        drawSparkle ( 122, 36, tw );
      }
      drawCentered ( 50, "GOOD JOB!", sw );
      break;

    case MOOD_TIRED: {
      drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, slant );
      const uint32_t cyc = s % 9000U;
      if ( cyc >= 5200U && cyc < 7600U ) {    // mouth opens wide, then closes
        const float p    = static_cast< float > ( cyc - 5200U ) / 2400.0f;
        const float open = sinf ( p * 3.1416f );
        drawMouth ( 64, 41, f2i ( 3.0f + open * 4.0f ), f2i ( 1.0f + open * 6.0f ) );
      }
      drawBatteryInfo ( soc, blinkOn, 2 );
      if ( cyc >= 3800U && cyc < 5200U ) {    // a tear rolls down the left cheek
        drawDrop ( i16 ( EYE_LX + 6 ), u16 ( 36U + ( ( cyc - 3800U ) * 8U ) / 1400U ) );
      }
      drawCentered ( 50, "CHARGE ME", sw );
      break;
    }

    case MOOD_CRITICAL:
      drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, 0, 0.0f );
      if ( blinkOn ) drawBorder ( );
      drawBatteryInfo ( soc, blinkOn, 3 );
      drawDrop ( 7, u16 ( 6U + ( now / 45U ) % 30U ) );
      drawDrop ( 120, u16 ( 6U + ( ( now + 400U ) / 45U ) % 30U ) );
      drawCentered ( 50, d.armed ? "LAND NOW" : "CHANGE BATTERY", -1 );
      break;

    case MOOD_LOST:
      drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, 0.0f );
      if ( ( now / 400U ) & 1U )
        Oled_DrawText ( fb, 6, 4, "?" );
      else
        Oled_DrawText ( fb, 116, 4, "?" );
      drawCentered ( 50, "SEARCHING...", -1 );
      break;

    case MOOD_DIZZY:
      drawSpiralEye ( EYE_LX, EY_TXT, now );
      drawSpiralEye ( EYE_RX, EY_TXT, now );
      drawStars ( now );
      drawCentered ( 50, "WHOA!", -1 );
      break;

    case MOOD_CRASH:
      if ( s < 2200U ) {    // impact: X eyes, hard shake
        drawXEye ( EYE_LX, EY_TXT );
        drawXEye ( EYE_RX, EY_TXT );
        drawCentered ( 50, "CRASHED!", sw );
      } else {    // then seeing stars
        drawSpiralEye ( EYE_LX, EY_TXT, now );
        drawSpiralEye ( EYE_RX, EY_TXT, now );
        drawStars ( now );
        drawCentered ( 50, "OUCH...", -1 );
      }
      break;

    case MOOD_CALIB:
      drawEyes ( 0.0f, cy, ea, eb, lx, ly, pr, lid, 0.0f );
      drawCentered ( 50, "STAY STILL", -1 );
      break;

    case MOOD_ERROR:
      drawXEye ( EYE_LX, EY_TXT );
      drawXEye ( EYE_RX, EY_TXT );
      drawCentered ( 50, "CALIBRATE ME", -1 );
      break;
  }

  drawPop ( now );    // bubble fragments, drawn over whatever face is showing
}

static void renderInfo ( void ) {
  drawCentered ( 18, infoLine1, -1 );
  drawCentered ( 36, infoLine2, -1 );
}

// =====================================================================
//  FRAME + PLUTO CALLBACKS
// =====================================================================
static uint32_t seqStartMs = 0, lastFrameMs = 0;
static uint32_t lastLoopMs = 0;    // last time plutoLoop ran (tells a real start from a link hiccup)

static bool armedInit = false, armedStable = false;
static uint32_t armedSameMs = 0;

// FS_ARMED can flicker for a frame or two: only believe a change that lasts 120 ms
static void debounceArmed ( uint32_t now, Drone &d ) {
  if ( ! armedInit ) {
    armedInit   = true;
    armedStable = d.armed;
    armedSameMs = now;
  }
  if ( d.armed == armedStable ) {
    armedSameMs = now;
  } else if ( now - armedSameMs >= 120U ) {
    armedStable = d.armed;
    armedSameMs = now;
  }
  d.armed = armedStable;
}

static void renderFrame ( uint32_t now ) {
  Drone d;
#if SIM_MODE
  readSim ( now - seqStartMs, d );
  static uint32_t simPhasePrev = 0xFFFFFFFFU;
  const uint32_t simPhase      = ( ( now - seqStartMs ) / SIM_STEP_MS ) % SIM_PHASES;
  if ( simPhase != simPhasePrev ) {
    if ( simPhase == 0U ) startHello ( now );
    simPhasePrev = simPhase;
  }
#else
  readReal ( d );
#endif

  debounceArmed ( now, d );
  updateMotion ( now, d );
  updateEvents ( now, d );
  const Mood m = pickMood ( now, d );

  // restart the mood timer on a mood change, or when the same one-shot mood starts a new step
  if ( m != curMood || ( m == oneShotMood && oneShotEpoch != seenEpoch ) ) {
    if ( curMood == MOOD_SLEEP ) startPop ( now );    // woken while the bubble was showing -> pop
    curMood   = m;
    moodSince = now;
  }
  if ( m == oneShotMood ) seenEpoch = oneShotEpoch;

  memset ( fb, 0, sizeof ( fb ) );
  if ( screenMode == SCREEN_INFO )
    renderInfo ( );
  else
    renderFace ( now, d );
  Oled_display_Update ( fb );
}

// The setup function is called once at Pluto's hardware startup
void plutoInit ( void ) {
  // Add your hardware initialization code here
  setUserLoopFrequency ( 50.0f );    // run plutoLoop every 50 ms
  Oled_Init ( );
}

// The function is called once before plutoLoop when you activate Developer Mode.
// onLoopStart() also runs again after every short Wi-Fi/RC hiccup (an RC frame
// more than 200 ms late). Only a gap longer than FRESH_START_GAP_MS counts as the
// pilot really switching Developer Mode on: only then do we reset and say hello.
// All face state is static, so it survives a hiccup untouched.
void onLoopStart ( void ) {
  // do your one time stuffs here
  const uint32_t now = millis ( );
  if ( ! Oled_Is_Mode ( User ) ) Oled_Mode ( User );

  const bool fresh = ( lastLoopMs == 0U ) || ( ( now - lastLoopMs ) > FRESH_START_GAP_MS );
  lastLoopMs       = now;
  if ( ! fresh ) return;

  rngState ^= now * 2654435761U;    // different blinks / antics / emoji every boot
  if ( rngState == 0U ) rngState = 12345U;

  seqStartMs   = now;
  lastFrameMs  = now - FRAME_MS;
  nextBlinkMs  = now + 3000U;
  nextJitterMs = now;
  lookX = lookY        = 0.0f;
  lidCur               = 100.0f;
  rollSm               = 0.0f;
  prevInit             = false;
  hasFlown             = false;
  hasLandedAfterFlight = false;
  landing              = false;
  takingOff            = false;
  dizzyUntil           = 0U;
  crashUntil           = 0U;
  motionInit           = false;
  motionSm             = 0.0f;
  benchShake           = 0.0f;
  shakeLoad            = 0.0f;
  lastMoveMs           = now;
  anticType            = AN_NONE;
  lastAntic            = AN_NONE;
  nextAnticMs          = now + 4000U;
  bubbleR              = 0.0f;
  popUntil             = 0U;
  startleUntil         = 0U;
  armedInit            = false;
  pendingDisarmAt      = 0U;
  oneShotUntil         = 0U;
  chainMs              = 0U;
  chain2Ms             = 0U;
  curMood              = MOOD_BOOT;    // connected / Developer Mode on
  moodSince            = now;
  startHello ( now );
}

// The loop function is called in an endless loop
void plutoLoop ( void ) {
  const uint32_t now = millis ( );
  lastLoopMs         = now;
  if ( now - lastFrameMs < FRAME_MS ) {
    return;
  }
  lastFrameMs = now;
  renderFrame ( now );
}

// The function is called once after plutoLoop when you deactivate Developer Mode
void onLoopFinish ( void ) {
  // do your cleanup stuffs here
  Oled_Mode ( System );
}