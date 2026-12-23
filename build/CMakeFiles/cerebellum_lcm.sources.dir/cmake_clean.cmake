file(REMOVE_RECURSE
  "CMakeFiles/cerebellum_lcm.sources"
  "quad/battery_status_t.hpp"
  "quad/imu_t.hpp"
  "quad/joint_state_t.hpp"
  "quad/motor_cmd_t.hpp"
  "quad/power_cmd_t.hpp"
  "quad/power_currents_t.hpp"
  "quad/power_status_t.hpp"
  "quad/rl_action_t.hpp"
  "quad/robot_state_t.hpp"
  "quad/safety_status_t.hpp"
  "quad/state_status_t.hpp"
  "quad/user_cmd_t.hpp"
)

# Per-language clean rules from dependency scanning.
foreach(lang )
  include(CMakeFiles/cerebellum_lcm.sources.dir/cmake_clean_${lang}.cmake OPTIONAL)
endforeach()
