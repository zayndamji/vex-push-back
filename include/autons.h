#include "barc/api.hpp"

enum AutonType { NINE_LONG, FOUR_PLUS_THREE };

extern barc::AllianceColor color;
extern AutonType autonType;

namespace auton {

void four_plus_three();
void nine_long();
void elims_test_1();
void elims_test_2();

} // namespace auton