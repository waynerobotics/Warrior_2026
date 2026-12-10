#pragma once

#include <limits>
#include <string>

namespace warrior::driver {

struct SwerveModuleConfig
{
    std::string name;

    std::string drive_device_name;
    std::string steer_device_name;

    int spark_can_id = 0;

    double steer_motor_rot_per_module_rot = 1.0;
    // Heading the wheel is physically set to during auto-calibration, in
    // algorithm coordinates (robot frame, CCW positive). 0 = straight forward.
    double calib_heading_rad              = 0.0;
    // Fixed correction (algorithm coords, CCW +) for a wheel that sits a little
    // off after calibration (pose error / gearbox backlash). Commanding X turns
    // the wheel to X + trim; feedback subtracts it again. Independent of the
    // calibration, so recalibrating keeps it: reset it after a careful recalib.
    double steer_trim_rad                 = 0.0;
    double steer_sign                     = 1.0;
    double encoder_pos_forward            = 0.0;
    // SPARK MAX power session encoder_pos_forward was measured in
    // ("<boot_id>/<usb serial>/<bus>-<devnum>"). The encoder only zeroes when
    // the SPARK resets, which re-enumerates its USB device and changes devnum,
    // so a matching session means encoder_pos_forward is still valid.
    std::string calib_session;
    // Raw averaged encoder reading (motor rotations) taken at calib_heading in
    // that session. encoder_pos_forward is recomputed from it with the CURRENT
    // steer_sign / calib_heading / gear, so editing those needs no recalibration.
    // NaN = unknown (old file) -> recalibrate.
    double calib_reading = std::numeric_limits<double>::quiet_NaN();
    double drive_sign                    = 1.0;
    double max_drive_rad_s                = 1.0;
    // Steer setpoint smoothing (see smooth_steer_setpoint()). The SPARK MAX
    // position PID otherwise slams to a new target at near full output.
    // tau: first-order time constant in s (0.2 ~ what gz_ros2_control does in
    // simulation); max rate: module rad/s cap. 0 disables either.
    double steer_smoothing_tau_s          = 0.0;
    double max_steer_rate_rad_s           = 0.0;
};

}  // namespace warrior::driver
