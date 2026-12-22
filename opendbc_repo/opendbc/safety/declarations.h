#ifndef SAFETY_DECLARATIONS_H
#define SAFETY_DECLARATIONS_H

#include <stdint.h>
#include <stdbool.h>

#include "opendbc/safety/can.h"
#include "opendbc/safety/sunnypilot/mads_declarations.h"

// from cereal.car.CarParams.SafetyModel
#define SAFETY_SILENT 0U
#define SAFETY_HONDA_NIDEC 1U
#define SAFETY_TOYOTA 2U
#define SAFETY_ELM327 3U
#define SAFETY_GM 4U
//#define SAFETY_HONDA_BOSCH_GIRAFFE 5U  // deprecated
#define SAFETY_FORD 6U
#define SAFETY_HYUNDAI 8U
#define SAFETY_CHRYSLER 9U
#define SAFETY_TESLA 10U
#define SAFETY_SUBARU 11U
#define SAFETY_MAZDA 13U
#define SAFETY_NISSAN 14U
#define SAFETY_VOLKSWAGEN_MQB 15U
#define SAFETY_ALLOUTPUT 17U
//#define SAFETY_GM_ASCM 18U  // deprecated
#define SAFETY_NOOUTPUT 19U
#define SAFETY_HONDA_BOSCH 20U
#define SAFETY_HYUNDAI_LEGACY 23U
//#define SAFETY_HYUNDAI_COMMUNITY 24U  // deprecated
//#define SAFETY_FAW 26U  // deprecated
#define SAFETY_BODY 27U
#define SAFETY_HYUNDAI_CANFD 28U
#define SAFETY_RIVIAN 33U
#define SAFETY_VOLKSWAGEN_MEB 34U

// Safety modes available only in debug builds
#ifdef ALLOW_DEBUG
#define SAFETY_VOLKSWAGEN_PQ 21U
#define SAFETY_SUBARU_PREGLOBAL 22U
#define SAFETY_VOLKSWAGEN_MLB 25U
#define SAFETY_CHRYSLER_CUSW 30U
#define SAFETY_PSA 31U
#define SAFETY_BYD 35U
#define SAFETY_MG 38U
#endif

#define GET_FLAG(value, mask) (((value) & (mask)) == (mask))

// length of an RX check array; fails to compile if it has more checks than rx_status can track:
// the array size is then negative ("size of unnamed array is negative"), which every compiler must diagnose
#define RX_CHECKS_LEN(rx) (((int)sizeof((rx)) / (int)sizeof((rx)[0])) + \
                           (0 * (int)sizeof(char[(2 * ((int)MAX_RX_CHECKS - ((int)sizeof((rx)) / (int)sizeof((rx)[0])))) + 1])))
#define BUILD_SAFETY_CFG(rx, tx) ((safety_config){(rx), RX_CHECKS_LEN(rx), \
                                                  (tx), SAFETY_ARRAY_LEN(tx), \
                                                  false})
#define SET_RX_CHECKS(rx, config) \
  do { \
    (config).rx_checks = (rx); \
    (config).rx_checks_len = RX_CHECKS_LEN(rx); \
    (config).disable_forwarding = false; \
  } while (false);

#define SET_TX_MSGS(tx, config) \
  do { \
    (config).tx_msgs = (tx); \
    (config).tx_msgs_len = SAFETY_ARRAY_LEN(tx); \
    (config).disable_forwarding = false; \
  } while (false);

#define UPDATE_VEHICLE_SPEED(val_ms) (update_sample(&safety.vehicle_speed, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))
#define UPDATE_VEHICLE_SPEED_2(val_ms) (update_sample(&safety.vehicle_speed_2, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))

#define MAX_ADDR_CHECK_MSGS 3U
// max number of RX checks in a safety config; their dynamic state is shared by all safety modes
#define MAX_RX_CHECKS 12U
#define MAX_SAMPLE_VALS 6
// used to represent floating point vehicle speed in a sample_t
#define VEHICLE_SPEED_FACTOR 1000.0f
#define MAX_RT_INTERVAL 250000U

// Conversions
#define KPH_TO_MS (1.0f / 3.6f)

// sample struct that keeps 6 samples in memory
struct sample_t {
  int values[MAX_SAMPLE_VALS];
  int min;
  int max;
};

// safety code requires floats
struct lookup_t {
  float x[3];
  float y[3];
};

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  bool check_relay;              // if true, trigger relay malfunction if existence on destination bus and block forwarding to destination bus
  bool disable_static_blocking;  // if true, static blocking is disabled so safety mode can dynamically handle it (e.g. selective AEB pass-through)
} CanMsg;

typedef enum {
  TorqueMotorLimited,   // torque steering command, limited by EPS output torque
  TorqueDriverLimited,  // torque steering command, limited by driver's input torque
} SteeringControlType;

typedef struct {
  // torque cmd limits
  const int max_torque;  // this upper limit is always enforced
  const bool dynamic_max_torque;  // use max_torque_lookup to apply torque limit based on speed
  const struct lookup_t max_torque_lookup;

  const int max_rate_up;
  const int max_rate_down;
  const int max_rt_delta;  // max change in torque per 250ms interval (MAX_RT_INTERVAL)

  const SteeringControlType type;

  // driver torque limits
  const int driver_torque_allowance;
  const int driver_torque_multiplier;

  // motor torque limits
  const int max_torque_error;

  // safety around steer req bit
  const int min_valid_request_frames;
  const int max_invalid_request_frames;
  const uint32_t min_valid_request_rt_interval;
  const bool has_steer_req_tolerance;
} TorqueSteeringLimits;

typedef struct {
  // angle cmd limits
  const int max_angle;

  const float angle_deg_to_can;
  const struct lookup_t angle_rate_up_lookup;
  const struct lookup_t angle_rate_down_lookup;
  const uint32_t frequency;              // Hz
} AngleSteeringLimits;

typedef struct {
  // curvature cmd limits
  const int max_curvature;               // rad/m * curvature_to_can
  const float curvature_to_can;          // CAN units per rad/m
  const uint32_t frequency;              // Hz
  const int max_curvature_error;         // rad/m * curvature_to_can, max deviation from measured curvature (0 disables)
  const float curvature_error_min_speed; // min speed for the curvature error check [m/s]
  const int max_steer_power;             // max steer power if EPS supports it (0 disables)
} CurvatureSteeringLimits;

// parameters for lateral accel/jerk angle limiting using a simple vehicle model
typedef struct {
  const float slip_factor;
  const float steer_ratio;
  const float wheelbase;
} AngleSteeringParams;

typedef struct {
  // acceleration cmd limits
  const int max_accel;
  const int min_accel;
  const int inactive_accel;

  // gas & brake cmd limits
  // inactive and min gas are 0 on most safety modes
  const int max_gas;
  const int min_gas;
  const int inactive_gas;
  const int max_brake;

  // transmission rpm limits
  const int max_transmission_rpm;
  const int min_transmission_rpm;
  const int inactive_transmission_rpm;

  // speed cmd limits
  const int inactive_speed;
} LongitudinalLimits;

typedef struct {
  const unsigned int addr : 29;
  const unsigned int bus : 3;
  const unsigned int len : 7;
  const unsigned int frequency : 7;   // expected frequency of the message [Hz], at least 10
  const bool ignore_checksum : 1;     // checksum check is not performed when set to true
  const bool ignore_counter : 1;      // counter check is not performed when set to true
  const unsigned int max_counter : 8; // maximum value of the counter, nonzero exactly when the counter is checked
  const bool ignore_quality_flag : 1; // true if quality flag check is skipped
  const bool ignore_frequency_check : 1; // true if the 10Hz minimum is skipped, lag threshold scales with frequency
} CanMsgCheck;

// dynamic state of an RX check, reset on safety mode init
typedef struct {
  uint32_t last_timestamp;           // micro-s
  int wrong_counters;                // counter of wrong counters, saturated between 0 and MAX_WRONG_COUNTERS
  uint8_t index;                     // if multiple messages are allowed to be checked, this stores the index of the first one seen. only msg[msg_index] will be used
  uint8_t last_counter;              // last counter value
  bool msg_seen;
  bool valid_checksum;               // true if and only if checksum check is passed
  bool valid_quality_flag;           // true if the message's quality/health/status signals are valid
  bool lagging;                      // true if and only if the time between updates is excessive
} RxStatus;

// params and flags about checksum, counter and frequency checks for each monitored address.
// constant: the state of the current safety config's checks is in rx_status, indexed alike
typedef struct {
  const CanMsgCheck msg[MAX_ADDR_CHECK_MSGS];  // check either messages (e.g. honda steer)
} RxCheck;

typedef struct {
  const RxCheck *rx_checks;
  int rx_checks_len;
  const CanMsg *tx_msgs;
  int tx_msgs_len;
  bool disable_forwarding;
} safety_config;

typedef uint32_t (*get_checksum_t)(const CANPacket_t *msg);
typedef uint32_t (*compute_checksum_t)(const CANPacket_t *msg);
typedef uint8_t (*get_counter_t)(const CANPacket_t *msg);
typedef bool (*get_quality_flag_valid_t)(const CANPacket_t *msg);

typedef safety_config (*safety_hook_init)(uint16_t param);
typedef void (*rx_hook)(const CANPacket_t *msg);
typedef bool (*tx_hook)(const CANPacket_t *msg);  // returns true if the message is allowed
typedef bool (*fwd_hook)(int bus_num, int addr);      // returns true if the message should be blocked from forwarding

typedef struct {
  safety_hook_init init;
  rx_hook rx;
  tx_hook tx;
  fwd_hook fwd;
  get_checksum_t get_checksum;
  compute_checksum_t compute_checksum;
  get_counter_t get_counter;
  get_quality_flag_valid_t get_quality_flag_valid;
} safety_hooks;

bool safety_rx_hook(const CANPacket_t *msg);
bool safety_tx_hook(CANPacket_t *msg);
bool get_longitudinal_allowed(void);

// provided by the platform (firmware timer driver, or the test harness)
uint32_t microsecond_timer_get(void);

void safety_tick(void);
void safety_heartbeat(bool engaged);
void safety_heartbeat_check(void);
void safety_alternative_experience(int alt_exp);

// sunnypilot
void safety_param_sp(uint16_t param_sp);
void safety_mads_alternative_experience(void);
void safety_heartbeat_mads(bool engaged_mads);

typedef enum {
  CHRYSLER_RAM_DT,
  CHRYSLER_RAM_HD,
  CHRYSLER_PACIFICA,  // plus Jeep
} ChryslerPlatform;

typedef enum {
  GM_ASCM,
  GM_CAM
} GmHardware;

typedef enum {HONDA_NIDEC, HONDA_BOSCH} HondaHw;

// for safety modes with curvature steering control
typedef struct {
  int desired_last;
  uint32_t rt_msgs;
  uint32_t rt_msgs_prev;
  uint32_t ts_check_last;
  int steer_power_last;
  struct sample_t meas;          // last 6 steer curvatures
} CurvatureSteeringState;

// sunnypilot fork (PROPOSED, lane S2B2, D-TX (b)): a frame a safety rule decided to transmit BY ITSELF from the rx path
// (today only the Hyundai gas-interceptor factory-cruise cancel, a classic 4-byte CLU11). The rx rule runs once per
// copy and each copy only QUEUES the frame into its own slot; safety_take_pending_tx() (safety.h) sends it ONCE, and
// only if both copies hold the same slot (presence and every transmitted field). Every take clears both slots.
// 12 bytes, no padding (the 1 Hz tick compares the copies byte by byte).
#define SAFETY_PENDING_TX_DATA_LEN 4U
typedef struct {
  uint16_t addr;           // CANPacket_t.addr, 11-bit identifier (the queue refuses 29-bit identifiers)
  bool pending;            // a frame waits for safety_take_pending_tx()
  bool extended;           // CANPacket_t.extended (always false: the queue refuses extended frames)
  bool fd;                 // CANPacket_t.fd (always false: the queue refuses CAN-FD frames)
  uint8_t bus;             // CANPacket_t.bus
  uint8_t data_len_code;   // CANPacket_t.data_len_code (at most SAFETY_PENDING_TX_DATA_LEN bytes)
  uint8_t spare;           // always 0: keeps the struct free of padding
  uint8_t data[SAFETY_PENDING_TX_DATA_LEN];
} SafetyPendingTx;

typedef struct {
  // This can be set by the safety hooks
  bool controls_allowed;
  bool relay_malfunction;
  bool gas_pressed;
  bool gas_pressed_prev;
  bool brake_pressed;
  bool brake_pressed_prev;
  bool regen_braking;
  bool regen_braking_prev;
  bool steering_disengage;
  bool steering_disengage_prev;
  bool cruise_engaged_prev;
  struct sample_t vehicle_speed;
  struct sample_t vehicle_speed_2;
  bool vehicle_moving;
  bool acc_main_on; // referred to as "ACC off" in ISO 15622:2018
  uint8_t cruise_button_prev;
  bool safety_rx_checks_invalid;

  // for safety modes with torque steering control
  int desired_torque_last;       // last desired steer torque
  int rt_torque_last;            // last desired torque for real time check
  int valid_steer_req_count;     // counter for steer request bit matching non-zero torque
  int invalid_steer_req_count;   // counter to allow multiple frames of mismatching torque request bit
  struct sample_t torque_meas;       // last 6 motor torques produced by the eps
  struct sample_t torque_driver;     // last 6 driver torques measured
  uint32_t ts_torque_check_last;
  uint32_t ts_steer_req_mismatch_last;  // last timestamp steer req was mismatched with torque

  // state for controls_allowed timeout logic
  bool heartbeat_engaged;             // openpilot enabled, passed in heartbeat USB command
  uint32_t heartbeat_engaged_mismatches;  // count of mismatches between heartbeat_engaged and controls_allowed

  // for safety modes with angle steering control
  uint32_t rt_angle_msgs;
  uint32_t ts_angle_check_last;
  int desired_angle_last;
  struct sample_t angle_meas;         // last 6 steer angles

  CurvatureSteeringState curvature_state;

  // time since safety mode has been changed
  uint32_t safety_mode_cnt;

  RxStatus rx_status[MAX_RX_CHECKS];  // dynamic state of current_safety_config.rx_checks

  uint32_t honda_brake;
  bool honda_brake_switch_prev;
  bool honda_fwd_brake;

  uint8_t hyundai_last_button_interaction;  // button messages since the user pressed an enable button
  bool hyundai_main_button_prev;
  bool hyundai_acc_main_on_prev;
  bool hyundai_acc_main_on_tx;
  uint32_t hyundai_acc_main_on_mismatches;

  bool tesla_stock_aeb;
  // Only rising edges while controls are not allowed are considered for these systems:
  // TODO: Only LKAS (non-emergency) is currently supported since we've only seen it
  bool tesla_stock_lkas;
  bool tesla_stock_lkas_prev;
  // Only Summon is currently supported due to Autopark not setting Autopark state properly
  bool tesla_autopark;
  bool tesla_autopark_prev;

  bool volkswagen_set_button_prev;
  bool volkswagen_resume_button_prev;
  bool volkswagen_brake_pedal_switch;
  bool volkswagen_brake_pressure_detected;

  // sunnypilot
  int gas_interceptor_prev;

  // MADS, see sunnypilot/mads.h
  ButtonState mads_button_press;
  MADSState m_mads_state;
  bool controls_allowed_lateral;
  bool heartbeat_engaged_mads;                 // MADS enabled, passed in heartbeat USB command
  uint32_t heartbeat_engaged_mads_mismatches;  // count of mismatches between heartbeat_engaged_mads and controls_allowed_lateral

  // sunnypilot fork (PROPOSED, lane S2B2, D-TX (b)): the frame THIS copy's rx rules decided to send (SafetyPendingTx).
  // 12 bytes at a 4-byte boundary, so the 4-byte block below stays aligned (no padding).
  SafetyPendingTx pending_tx;

  // sunnypilot fork (patch 0064): the Hyundai non-SCC state of modes/hyundai.h and modes/hyundai_common.h, one
  // instance per copy so the dual computation steps and compares it. Same names as the old file-scope variables.
  // Grouped by size (all 4-byte fields, then all 1-byte fields): no padding inside the block. Every field is reset
  // by set_hooks_copy (zero) and, where non-zero, by the mode's own resets (hyundai_init).
  // -- 4-byte fields --
  // fake-cruise CANCEL episode (hyundai_common.h)
  uint32_t hyundai_fc_cancel_start_ts;              // trigger time
  uint32_t hyundai_fc_cancel_next_us;               // earliest TX, microseconds after the trigger (attempt gap)
  uint32_t hyundai_fc_cancel_last_tx_ts;            // time of our last CLU11 (15 ms gap, lamp lag)
  uint32_t hyundai_fc_ems16_ts;                     // time of the latest bus-0 EMS16 (lamp freshness)
  // FCA11-long arm (hyundai.h)
  uint32_t hyundai_fca11_long_seen;                 // HYUNDAI_LONG_SEEN_* bits
  uint32_t hyundai_fca11_long_speed_max;            // raw, FASTEST wheel (stop-hold walking-pace bound)
  uint32_t hyundai_fca11_long_ts_speed;
  uint32_t hyundai_fca11_long_ts_gear;
  uint32_t hyundai_fca11_long_ts_brake;
  uint32_t hyundai_fca11_long_ts_gas;
  uint32_t hyundai_fca11_long_cam_quiet;            // non-braking camera 0x38D frames, saturating at HYUNDAI_FCA11_CAM_QUIET_FRAMES
  uint32_t hyundai_fca11_long_ts_tx;                // time of the last accepted 0x38D
  int hyundai_fca11_long_dec_last;                  // last ACCEPTED CR_VSM_DecCmd (rate-limit reference; -1 = none this arm)
  uint32_t hyundai_fca11_long_gas_released_ts;      // time of the last gas release edge
  uint32_t hyundai_fca11_long_host_hb_ts;           // time of the previous host TX hook call (0 = none yet this arm)
  uint32_t hyundai_fca11_long_host_brake_active_ts; // last host 0x38D with actuating brake fields (0 = none)
  // pedal fault (hyundai.h, 0045)
  uint32_t hyundai_init_ts;                         // time of the last hyundai_init (grace-window anchor)
  uint32_t hyundai_interceptor_pedal_fault_ts;      // time of the last pedal-fault observation
  uint32_t hyundai_interceptor_pedal_fault_run;     // consecutive pedal-fault frames
  // FCA11 rolling-test arm (hyundai.h)
  uint32_t hyundai_fca11_roll_seen;                 // HYUNDAI_ROLL_SEEN_* bits
  uint32_t hyundai_fca11_roll_speed_min;            // raw, slowest wheel
  uint32_t hyundai_fca11_roll_speed_max;            // raw, fastest wheel
  uint32_t hyundai_fca11_roll_ts_speed;
  uint32_t hyundai_fca11_roll_ts_gear;
  uint32_t hyundai_fca11_roll_ts_brake;
  uint32_t hyundai_fca11_roll_ts_gas;
  uint32_t hyundai_fca11_roll_ts_tx;                // time of the last accepted 0x38D
  uint32_t hyundai_fca11_roll_ts_act;               // start of the continuous actuation
  // parked LKAS11 test arm (hyundai.h)
  uint32_t hyundai_lkas_park_seen;                  // HYUNDAI_PARK_SEEN_* bits
  uint32_t hyundai_lkas_park_ts_arm;                // init time (the 60 s cap runs from here)
  uint32_t hyundai_lkas_park_ts_mdps;
  uint32_t hyundai_lkas_park_ts_speed;
  uint32_t hyundai_lkas_park_ts_gear;
  uint32_t hyundai_lkas_park_ts_angle;
  uint32_t hyundai_lkas_park_ts_gas;
  uint32_t hyundai_lkas_park_gear_ref;              // gear at the first LVR12 of this arm (must be P or N, must not change)
  uint32_t hyundai_lkas_park_gear;                  // latest LVR12 gear
  uint32_t hyundai_lkas_park_wheel_max;             // latest WHL_SPD11, fastest wheel (raw)
  uint32_t hyundai_lkas_park_ts_tx;                 // time of the last accepted 0x340
  int hyundai_lkas_park_torque_last;                // last ACCEPTED torque (rate reference)
  int hyundai_lkas_park_rt_last;                    // real-time reference torque
  uint32_t hyundai_lkas_park_ts_rt;                 // time the real-time reference was set
  // -- 1-byte fields --
  // factory MAIN lockout and pause/resume debounce (gas interceptor, hyundai_common.h)
  bool hyundai_factory_main_on;                     // EMS16 CRUISE_LAMP_M, latest sample (lockout)
  bool hyundai_pause_armed;                         // the current/last press will resume on its debounced release
  uint8_t hyundai_pause_released_cnt;               // consecutive NONE samples since the button was last 4
  // fake-cruise CANCEL episode (hyundai_common.h)
  bool hyundai_fc_active;                           // EMS16 CRUISE_LAMP_S, latest bus-0 sample
  bool hyundai_fc_cancel_armed;                     // a cancel episode is running
  bool hyundai_fc_cancel_done;                      // episode over: no new one until CRUISE_LAMP_S falls
  uint8_t hyundai_fc_cancel_attempt;
  uint8_t hyundai_fc_cancel_attempt_frames;
  uint8_t hyundai_fc_cancel_frames;                 // frames transmitted this episode
  uint8_t hyundai_fc_cancel_confirm;                // CRUISE_LAMP_S = 1 samples >= LAMP_LAG after the last attempt
  // pedal fault (hyundai_common.h)
  bool hyundai_interceptor_pedal_fault;             // pedal STATE is a fault (not 0/4/5), latest sensor frame
  // FCA11-long arm (hyundai.h)
  bool hyundai_fca11_long_cut;                      // LATCHED (pedal fault): no further actuation until the next init
  bool hyundai_fca11_long_gear_d;
  bool hyundai_fca11_long_esc_ack;                  // TCS13 FCA_ACK of the last frame
  bool hyundai_fca11_long_esc_standstill;           // TCS13 StandStill of the last frame
  bool hyundai_fca11_long_cam_brake;                // camera braking-class 0x38D within the last CAM_QUIET_FRAMES camera frames
  bool hyundai_fca11_long_tx_seen;                  // an accepted 0x38D since this arm
  bool hyundai_fca11_long_driver_cut;               // LATCHED (brake / gear != D) until a clean frame after a resume edge
  bool hyundai_fca11_long_controls_prev;            // resume-edge tracker (controls_allowed prev sample)
  bool hyundai_fca11_long_driver_cut_pending;
  bool hyundai_fca11_long_gas_release_seen;         // a gas release edge was observed this arm
  bool hyundai_fca11_long_gas_prev;                 // previous RX sample's gas_pressed (release-edge tracker)
  // FCA11 rolling-test arm (hyundai.h)
  bool hyundai_fca11_roll_cut;                      // LATCHED: no further actuation until the next init
  bool hyundai_fca11_roll_gear_d;
  bool hyundai_fca11_roll_camera_owns;              // LATCHED: camera requested actuation
  bool hyundai_fca11_roll_tx_seen;                  // an accepted 0x38D since this arm
  bool hyundai_fca11_roll_act_active;               // inside a continuous actuation
  // parked LKAS11 test arm (hyundai.h)
  bool hyundai_lkas_park_cut;                       // LATCHED: only passive frames until the next init
  bool hyundai_lkas_park_tx_seen;                   // an accepted 0x340 since this arm
} SafetyState;

typedef struct {
  uint16_t current_safety_mode;
  uint16_t current_safety_param;
  const safety_hooks *current_hooks;
  safety_config current_safety_config;
  int alternative_experience;

  ChryslerPlatform chrysler_platform;

  GmHardware gm_hw;
  const LongitudinalLimits *gm_long_limits;
  bool gm_pcm_cruise;

  bool honda_alt_brake_msg;
  bool honda_bosch_long;
  bool honda_bosch_radarless;
  bool honda_bosch_canfd;
  HondaHw honda_hw;

  bool hyundai_ev_gas_signal;
  bool hyundai_hybrid_gas_signal;
  bool hyundai_longitudinal;
  bool hyundai_camera_scc;
  bool hyundai_canfd_lka_steer_msg;
  bool hyundai_alt_limits;
  bool hyundai_fcev_gas_signal;
  bool hyundai_alt_limits_2;
  bool hyundai_legacy;
  bool hyundai_canfd_alt_buttons;
  bool hyundai_canfd_lka_steer_msg_alt;

  bool nissan_alt_eps;

  bool subaru_gen2;
  bool subaru_pg_reversed_driver_torque;

  bool tesla_longitudinal;

  bool toyota_secoc;
  bool toyota_alt_brake;
  bool toyota_stock_longitudinal;
  bool toyota_lta;
  bool toyota_enhanced_bsm;
  int toyota_dbc_eps_torque_factor;   // conversion factor for STEER_TORQUE_EPS in %: see dbc file

  bool volkswagen_longitudinal;
  bool volkswagen_meb_alt_crc;

  // sunnypilot
  uint16_t current_safety_param_sp;
  bool enable_gas_interceptor;

  bool gm_non_acc;

  bool honda_nidec_hybrid;

  bool hyundai_escc;
  bool hyundai_longitudinal_main_cruise_toggleable;
  bool hyundai_has_lda_button;
  bool hyundai_non_scc;
  bool hyundai_ccnc;

  bool subaru_stop_and_go;

  bool tesla_fsd_14;
  uint8_t tesla_mads_screen_button_fingers;  // touch points for a MADS button press, 0 = disabled

  // sunnypilot fork (patch 0064): Hyundai config flags, assigned on EVERY Hyundai init by hyundai_common_init
  // (SafetySetup is not zero-filled by set_hooks_copy); the legacy and CAN-FD inits then force 6 of them false
  bool hyundai_cn7_steer_ramp;                      // CN7 Elantra N: LKAS11 torque rate-up 4 instead of 3 (only with non-SCC)
  bool hyundai_gas_interceptor;                     // comma pedal longitudinal (non-SCC ICE only)
  bool hyundai_gas_interceptor_remapped;            // pedal on 0x700/0x701 instead of 0x200/0x201
  bool hyundai_fca11_brake_test;                    // TEST-ONLY parked FCA11 (0x38D) brake injection
  bool hyundai_fca11_rolling_test;                  // TEST-ONLY rolling-window extension of the FCA11 brake test
  bool hyundai_fca11_long;                          // PRODUCTION FCA11 braking on top of the gas interceptor
  bool hyundai_fca11_pedal_grace;                   // pedal-fault guard (a): no latch within the grace window after hyundai_init
  bool hyundai_fca11_pedal_frames_guard;            // pedal-fault guard (b): latch only after N consecutive fault frames
  bool hyundai_lkas_park_test;                      // TEST-ONLY parked LKAS11 steering-torque sweep
} SafetySetup;

typedef struct {
  SafetyState state;
  SafetySetup setup;
} SafetyCopy;

// sunnypilot fork (patch 0064): the panda linker script puts safety_a, safety_b, current_copy (4 B on the panda) and
// safety_redundancy_fault (1 B) into ONE 2048 B MPU region ("safety state doesn't fit its MPU region"), so
// 2 * sizeof(SafetyCopy) + 5 <= 2048, i.e. sizeof(SafetyCopy) <= 1020 at 4-byte alignment. 8 B per copy stay reserved
// (they were reserved for the D-TX pending frame; that slot, SafetyState.pending_tx, is now inside the struct, and the
// bound is kept unchanged as headroom), so state added by any other rider fails HERE, at compile time, once
// sizeof(SafetyCopy) > 1012. Host builds (libsafety, 8-byte pointers) are held to the same number.
#define SAFETY_MPU_REGION_BYTES 2048U
#define SAFETY_REGION_OVERHEAD_BYTES 5U
#define SAFETY_COPY_RESERVED_BYTES 8U
_Static_assert(((2U * (sizeof(SafetyCopy) + SAFETY_COPY_RESERVED_BYTES)) + SAFETY_REGION_OVERHEAD_BYTES) <= SAFETY_MPU_REGION_BYTES,
               "SafetyCopy too large for the 2 KiB safety MPU region (with the D-TX reserve)");

extern SafetyCopy safety_a;
extern SafetyCopy safety_b;
extern SafetyCopy *current_copy;
#define safety (current_copy->state)
#define safety_setup (current_copy->setup)

extern bool safety_redundancy_fault;

typedef struct {
  uint16_t id;
  const safety_hooks *hooks;
} safety_hook_config;

int safety_fwd_hook(int bus_num, int addr);
int set_safety_hooks(uint16_t mode, uint16_t param);
// sunnypilot fork (PROPOSED, lane S2B2, D-TX (b)): the board calls this exactly once per received frame, inside the MPU
// window right after safety_rx_hook() and safety_fwd_hook(), and transmits *out after mpu_safety_close() if it returns true
bool safety_take_pending_tx(CANPacket_t *out);

extern const safety_hooks chrysler_cusw_hooks;
extern const safety_hooks alloutput_hooks;
extern const safety_hooks subaru_preglobal_hooks;
extern const safety_hooks volkswagen_mlb_hooks;
extern const safety_hooks volkswagen_pq_hooks;
extern const safety_hooks psa_hooks;
extern const safety_hooks byd_hooks;
extern const safety_hooks mg_hooks;

#endif  // SAFETY_DECLARATIONS_H
