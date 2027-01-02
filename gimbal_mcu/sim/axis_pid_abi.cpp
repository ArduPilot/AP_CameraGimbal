// C linkage for the reference PID, which simulation.py loads on its own.
#include "../core/axis_pid.h"

extern "C" bool axis_pid_step(Gimbal::Axis_Pid *axis, float error_rad, float rate_rad_s,
                              float dt_s, float *torque_nm)
{
    return axis->step(error_rad, rate_rad_s, dt_s, *torque_nm);
}
