#include <unity.h>
void setUp(void) {}
void tearDown(void) {}

void test_scrum22_scenario1_all_configured_channels_with_units_time_quality();
void test_scrum22_scenario2_unusable_data_blocks_dependent_control();
void test_scrum22_scenario2_invalid_calibration_and_optional_channel();
void test_scrum22_scenario3_reference_accuracy_max_rms_and_rejection();

void test_scrum22_integration_invalid_position_is_logged_as_fault_not_zero();

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_scrum22_scenario1_all_configured_channels_with_units_time_quality);
    RUN_TEST(test_scrum22_scenario2_unusable_data_blocks_dependent_control);
    RUN_TEST(test_scrum22_scenario2_invalid_calibration_and_optional_channel);
    RUN_TEST(test_scrum22_scenario3_reference_accuracy_max_rms_and_rejection);
    RUN_TEST(test_scrum22_integration_invalid_position_is_logged_as_fault_not_zero);
    return UNITY_END();
}
