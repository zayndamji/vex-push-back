#include "barc/api.hpp"

enum AutonType { NINE_LONG, FOUR_PLUS_THREE, SOLO_AWP };

extern barc::AllianceColor color;
extern AutonType autonType;

namespace auton {

void solo_awp();
void four_plus_three();
void nine_long();
void elims_test_1();
void elims_test_2();

} // namespace auton