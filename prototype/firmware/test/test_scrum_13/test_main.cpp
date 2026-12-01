#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

void test_scrum13_scenario1_complete_record();
void test_scrum13_scenario2_invalid_not_zero();
void test_scrum13_scenario3_state_fault_order_and_drops();
void test_scrum10_to_scrum13_calibrated_reading_in_csv();

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_scrum13_scenario1_complete_record);
    RUN_TEST(test_scrum13_scenario2_invalid_not_zero);
    RUN_TEST(test_scrum13_scenario3_state_fault_order_and_drops);
    RUN_TEST(test_scrum10_to_scrum13_calibrated_reading_in_csv);
    return UNITY_END();
}
