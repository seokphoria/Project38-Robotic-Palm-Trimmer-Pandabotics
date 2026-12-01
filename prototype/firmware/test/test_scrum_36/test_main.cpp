#include <unity.h>
void setUp(void) {}
void tearDown(void) {}

void test_scrum36_scenario1_position_step_meets_performance_limits();
void test_scrum36_scenario1_force_pressure_units_and_derivative_setpoint_step();
void test_scrum36_scenario2_output_clamp_and_anti_windup();
void test_scrum36_scenario2_recovers_when_error_reverses();
void test_scrum36_scenario3_rejects_nonpositive_dt_and_invalid_reading_without_state_change();
void test_scrum36_scenario3_rejects_configuration_units_target_and_safety();
void test_scrum36_scenario3_numeric_overflow_does_not_look_like_saturation();
void test_scrum36_integration_valid_and_invalid_pid_output_in_csv();
void test_scrum36_integration_calibrated_position_and_sensor_disconnect();

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_scrum36_scenario1_position_step_meets_performance_limits);
    RUN_TEST(test_scrum36_scenario1_force_pressure_units_and_derivative_setpoint_step);
    RUN_TEST(test_scrum36_scenario2_output_clamp_and_anti_windup);
    RUN_TEST(test_scrum36_scenario2_recovers_when_error_reverses);
    RUN_TEST(test_scrum36_scenario3_rejects_nonpositive_dt_and_invalid_reading_without_state_change);
    RUN_TEST(test_scrum36_scenario3_rejects_configuration_units_target_and_safety);
    RUN_TEST(test_scrum36_scenario3_numeric_overflow_does_not_look_like_saturation);
    RUN_TEST(test_scrum36_integration_valid_and_invalid_pid_output_in_csv);
    RUN_TEST(test_scrum36_integration_calibrated_position_and_sensor_disconnect);
    return UNITY_END();
}
