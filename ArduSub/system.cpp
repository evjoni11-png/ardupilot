#include "Sub.h"

/*****************************************************************************
*   The init_ardupilot function processes everything we need for an in - air restart
*        We will determine later if we are actually on the ground and process a
*        ground start in that case.
*
*****************************************************************************/

static void failsafe_check_static()
{
    sub.mainloop_failsafe_check();
}

static void startup_trace(const char *stage)
{
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "BOOTCHK: %s", stage);
    // Give the MAVLink status-text queue time to send this marker.
    hal.scheduler->delay(100);
}

void Sub::init_ardupilot()
{
    // Diagnostic pause: allow USB CDC and the ground station to reconnect
    // after a hardware reset before emitting one-shot startup markers.
    hal.scheduler->delay(10000);
    startup_trace("init_ardupilot.enter");

    // initialise notify system
    startup_trace("notify.begin");
    notify.init();
    startup_trace("notify.done");

    // initialise battery monitor
    startup_trace("battery.begin");
    battery.init();
    startup_trace("battery.done");

    startup_trace("barometer.init.begin");
    barometer.init();
    startup_trace("barometer.init.done");

#if AP_FEATURE_BOARD_DETECT
    // Detection won't work until after BoardConfig.init()
    switch (AP_BoardConfig::get_board_type()) {
    case AP_BoardConfig::PX4_BOARD_PIXHAWK2:
        AP_Param::set_default_by_name("BARO_EXT_BUS", 0);
        break;
    case AP_BoardConfig::PX4_BOARD_PIXHAWK:
        AP_Param::set_by_name("BARO_EXT_BUS", 1);
        break;
    default:
        AP_Param::set_default_by_name("BARO_EXT_BUS", 1);
        break;
    }
#elif CONFIG_HAL_BOARD != HAL_BOARD_LINUX
    AP_Param::set_default_by_name("BARO_EXT_BUS", 1);
#endif

#if AP_TEMPERATURE_SENSOR_ENABLED
    // In order to preserve Sub's previous AP_TemperatureSensor Behavior we set the Default I2C Bus Here
    AP_Param::set_default_by_name("TEMP1_BUS", barometer.external_bus());
#endif

    // initialise rc channels including setting mode
    startup_trace("rc.init.begin");
    rc().init();
    startup_trace("rc.init.done");


    startup_trace("rc_in.begin");
    init_rc_in();               // sets up rc channels from radio
    startup_trace("rc_in.done");
    startup_trace("rc_out.begin");
    init_rc_out();              // sets up motors and output to escs
    startup_trace("rc_out.done");
    startup_trace("joystick.begin");
    init_joystick();            // joystick initialization
    startup_trace("joystick.done");

#if AP_RELAY_ENABLED
    relay.init();
#endif

#if OSD_ENABLED
    startup_trace("osd.begin");
    osd.init();
    startup_trace("osd.done");
#endif

    /*
     *  setup the 'main loop is dead' check. Note that this relies on
     *  the RC library being initialised.
     */
    hal.scheduler->register_timer_failsafe(failsafe_check_static, 1000);

    // Do GPS init
    gps.set_log_gps_bit(MASK_LOG_GPS);
    startup_trace("gps.begin");
    gps.init();
    startup_trace("gps.done");

    AP::compass().set_log_bit(MASK_LOG_COMPASS);
    startup_trace("compass.begin");
    AP::compass().init();
    startup_trace("compass.done");

#if AP_AIRSPEED_ENABLED
    airspeed.set_log_bit(MASK_LOG_IMU);
#endif

#if AP_OPTICALFLOW_ENABLED
    // initialise optical flow sensor
    optflow.init(MASK_LOG_OPTFLOW);
#endif

#if HAL_MOUNT_ENABLED
    // initialise camera mount
    camera_mount.init();
    // This step is necessary so that the servo is properly initialized
    camera_mount.set_angle_target(0, 0, 0, false);
    // for some reason the call to set_angle_targets changes the mode to mavlink targeting!
    camera_mount.set_mode(AP_Mount::Mode::RC_TARGETING);
#endif

#if AP_CAMERA_ENABLED
    // initialise camera
    camera.init();
#endif

#ifdef USERHOOK_INIT
    USERHOOK_INIT
#endif

    // Init baro and determine if we have external (depth) pressure sensor
    barometer.set_log_baro_bit(MASK_LOG_IMU);
    startup_trace("baro_cal.begin");
    barometer.calibrate(false);
    startup_trace("baro_cal.done");
    barometer.update();

    for (uint8_t i = 0; i < barometer.num_instances(); i++) {
        if (barometer.get_type(i) == AP_Baro::BARO_TYPE_WATER) {
            barometer.set_primary_baro(i);
            depth_sensor_idx = i;
            ap.depth_sensor_present = true;
            sensor_health.depth = barometer.healthy(depth_sensor_idx); // initialize health flag
            break; // Go with the first one we find
        }
    }

    if (!ap.depth_sensor_present) {
        // We only have onboard baro
        // No external underwater depth sensor detected
        barometer.set_primary_baro(0);
        ahrs.set_alt_measurement_noise(10.0f);  // Readings won't correspond with rest of INS
    } else {
        ahrs.set_alt_measurement_noise(0.1f);
    }

    leak_detector.init();

    last_pilot_heading_rad = ahrs.get_yaw_rad();

    // initialise rangefinder
#if AP_RANGEFINDER_ENABLED
    init_rangefinder();
#endif

    // initialise mission library
    mission.init();
#if HAL_LOGGING_ENABLED
    mission.set_log_start_mission_item_bit(MASK_LOG_CMD);
#endif

    // initialise AP_Logger library
#if HAL_LOGGING_ENABLED
    logger.setVehicle_Startup_Writer(FUNCTOR_BIND(&sub, &Sub::Log_Write_Vehicle_Startup_Messages, void));
#endif

    startup_trace("ins_ground.begin");
    startup_INS_ground();
    startup_trace("ins_ground.done");

    // enable CPU failsafe
    mainloop_failsafe_enable();

    ins.set_log_raw_bit(MASK_LOG_IMU_RAW);

    // PARAMETER_CONVERSION - Added: Mar-2026
    if (g2.param_conversion_increment < 1) {
        update_actuators_from_jsbuttons();
        update_lights_from_rcin();
        g2.param_conversion_increment.set_and_save(1);
    }

    startup_trace("actuators.begin");
    g2.actuators.initialize_actuators();
    startup_trace("actuators.done");

#if LEAKDETECTOR_MAX_INSTANCES > 0
    update_leak_pins();
#endif
#if AP_RELAY_ENABLED
    update_relay_pins();
#endif
    // flag that initialisation has completed
    ap.initialised = true;
    startup_trace("all.done");
}


//******************************************************************************
//This function does all the calibrations, etc. that we need during a ground start
//******************************************************************************
void Sub::startup_INS_ground()
{
    // initialise ahrs (may push imu calibration into the mpu6000 if using that device).
    startup_trace("ahrs.begin");
    ahrs.init();
    startup_trace("ahrs.done");
    ahrs.set_vehicle_class(AP_AHRS::VehicleClass::SUBMARINE);
    ahrs.set_fly_forward(false);

    // Warm up and calibrate gyro offsets
    startup_trace("imu_cal.begin");
    ins.init(scheduler.get_loop_rate_hz());
    startup_trace("imu_cal.done");

    // reset ahrs including gyro bias
    ahrs.reset();
    startup_trace("ahrs.reset.done");
}

// calibrate gyros - returns true if successfully calibrated
// position_ok - returns true if the horizontal absolute position is ok and home position is set
bool Sub::position_ok()
{
    // return false if ekf failsafe has triggered
    if (failsafe.ekf) {
        return false;
    }

    // check ekf position estimate
    return (ekf_position_ok() || optflow_position_ok());
}

// ekf_position_ok - returns true if the ekf claims it's horizontal absolute position estimate is ok and home position is set
bool Sub::ekf_position_ok()
{
    if (!ahrs.have_inertial_nav()) {
        // do not allow navigation with dcm position
        return false;
    }

    // if disarmed we accept a predicted horizontal position
    if (!motors.armed()) {
        if (ahrs.configured_backend_has_status(AP_AHRS::Status::HORIZ_POS_ABS)) {
            return true;
        }
        if (ahrs.configured_backend_has_status(AP_AHRS::Status::PRED_HORIZ_POS_ABS)) {
            return true;
        }
        return false;
    }

    // once armed we require a good absolute position and EKF must not be in const_pos_mode
    if (ahrs.configured_backend_has_status(AP_AHRS::Status::CONST_POS_MODE)) {
        return false;
    }
    return ahrs.configured_backend_has_status(AP_AHRS::Status::HORIZ_POS_ABS);
}

// optflow_position_ok - returns true if optical flow based position estimate is ok
bool Sub::optflow_position_ok()
{
    // return immediately if EKF not used
    if (!ahrs.have_inertial_nav()) {
        return false;
    }

    // return immediately if neither optflow nor visual odometry is enabled
    bool enabled = false;
#if AP_OPTICALFLOW_ENABLED
    if (optflow.enabled()) {
        enabled = true;
    }
#endif
#if HAL_VISUALODOM_ENABLED
    if (visual_odom.enabled()) {
        enabled = true;
    }
#endif
    if (!enabled) {
        return false;
    }

    // if disarmed we accept a predicted horizontal relative position
    if (!motors.armed()) {
        return ahrs.configured_backend_has_status(AP_AHRS::Status::PRED_HORIZ_POS_REL);
    }

    if (ahrs.configured_backend_has_status(AP_AHRS::Status::CONST_POS_MODE)) {
        return false;
    }

    return ahrs.configured_backend_has_status(AP_AHRS::Status::HORIZ_POS_REL);
}

#if HAL_LOGGING_ENABLED
/*
  should we log a message type now?
 */
bool Sub::should_log(uint32_t mask)
{
    ap.logging_started = logger.logging_started();
    return logger.should_log(mask);
}
#endif

#include <AP_AdvancedFailsafe/AP_AdvancedFailsafe.h>
#include <AP_Avoidance/AP_Avoidance.h>
#include <AP_ADSB/AP_ADSB.h>

// dummy method to avoid linking AFS
#if AP_ADVANCEDFAILSAFE_ENABLED
bool AP_AdvancedFailsafe::gcs_terminate(bool should_terminate, const char *reason) { return false; }
AP_AdvancedFailsafe *AP::advancedfailsafe() { return nullptr; }
#endif

#if AP_ADSB_AVOIDANCE_ENABLED
// dummy method to avoid linking AP_Avoidance
AP_Avoidance *AP::ap_avoidance() { return nullptr; }
#endif  // AP_ADSB_AVOIDANCE_ENABLED
