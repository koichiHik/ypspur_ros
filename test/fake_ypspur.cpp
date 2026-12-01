// Test-only API replacement: never opens IPC, a serial port, or a coordinator.
// Preload this library only into the subprocess under test.
#include <ypspur.h>

#include <cstdlib>
#include <fstream>
#include <string>

namespace
{
std::string mode = "normal";
double stamp = 1000.0;
double last_joint_stamp = 1000.0;
int joint_velocity_reads = 0;

void read_mode()
{
  if (const char *path = std::getenv("YPSPUR_TEST_MODE_FILE"))
  {
    std::ifstream stream(path);
    stream >> mode;
  }
}

double joint_stamp()
{
  if (mode == "joint_zero")
    return 0.0;
  if (mode == "joint_stale")
    return last_joint_stamp;
  last_joint_stamp = stamp;
  return stamp;
}
}

extern "C"
{
int YPSpur_initex(int) { return 1; }
int YPSpur_initex_reconnect(int, int) { read_mode(); return mode == "connection_error" ? -1 : 1; }
int YPSpur_get_coordinator_pid() { return mode == "restarted" ? 2002 : 2001; }
int YPSpur_get_connection_queue_id() { return -1; }
void YPSpur_close_client() {}
int YP_get_error_state() { return mode == "connection_error" ? 1 : 0; }
double YP_get_device_error_state(int, int *error) { *error = 0; return 0.0; }
int YP_get_parameter(int, double *value) { *value = 1.0; return 1; }

double YPSpur_get_pos(int, double *x, double *y, double *yaw)
{
  read_mode();
  stamp += 0.01;
  joint_velocity_reads = 0;
  *x = 1.0; *y = 2.0; *yaw = 0.25;
  if (mode == "pose_zero") return 0.0;
  if (mode == "pose_error") return -1.0;
  return stamp;
}
double YPSpur_get_vel(double *v, double *w)
{
  *v = 0.2; *w = 0.1;
  return stamp;
}
double YPSpur_get_force(double *force, double *torque)
{
  *force = 3.0; *torque = 4.0;
  if (mode == "force_zero") return 0.0;
  if (mode == "force_error") return -1.0;
  return stamp;
}
double YP_get_joint_ang(int id, double *value)
{
  *value = (mode == "restarted" ? 0.0 : 0.3) + id * 0.1;
  return joint_stamp();
}
double YP_get_joint_vel(int id, double *value)
{
  *value = 0.5 + id * 0.1;
  const bool mismatch = mode == "joint_mismatch" ||
                        (mode == "joint_retry" && joint_velocity_reads++ == 0);
  return joint_stamp() + (mismatch ? 1.0 : 0.0);
}
double YP_get_joint_torque(int id, double *value)
{
  *value = 0.7 + id * 0.1;
  return joint_stamp();
}
int YPSpur_vel(double v, double w)
{
  if (const char *path = std::getenv("YPSPUR_TEST_COMMAND_FILE"))
    std::ofstream(path, std::ios::app) << v << ' ' << w << '\n';
  return 1;
}

// Cover every other YP-Spur entry point used by ypspur_ros; no call can reach HW.
int YPSpur_free() { return 1; }
int YP_openfree() { return 1; }
int YPSpur_set_vel(double) { return 1; }
int YPSpur_set_accel(double) { return 1; }
int YPSpur_set_angvel(double) { return 1; }
int YPSpur_set_angaccel(double) { return 1; }
int YPSpur_adjust_pos(int, double, double, double) { return 1; }
int YP_set_io_data(unsigned char) { return 1; }
int YP_set_io_dir(unsigned char) { return 1; }
int YP_get_ad_value(int) { return 0; }
int YP_set_joint_vel(int, double) { return 1; }
int YP_set_joint_accel(int, double) { return 1; }
int YP_joint_ang(int, double) { return 1; }
int YP_joint_vel(int, double) { return 1; }
int YP_joint_ang_vel(int, double, double)
{
  if (const char *path = std::getenv("YPSPUR_TEST_JOINT_COMMAND_FILE"))
    std::ofstream(path, std::ios::app) << "trajectory\n";
  return 1;
}
}
