#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

void test_scrum10_scenario1_calibrate_references();
void test_scrum10_scenario2_reject_bad_references();
void test_scrum10_scenario3_convert_with_quality_and_timestamp();

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_scrum10_scenario1_calibrate_references);
    RUN_TEST(test_scrum10_scenario2_reject_bad_references);
    RUN_TEST(test_scrum10_scenario3_convert_with_quality_and_timestamp);
    return UNITY_END();
}
