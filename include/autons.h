#include "barc/allianceColor.hpp"
#include "barc/api.hpp"

namespace barc {
enum AutonType { NINE_LONG, FOUR_PLUS_THREE, SOLO_AWP, SKILLS };
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;
extern barc::AutonSide side;

namespace auton {

void solo_awp();
void four_plus_three();
void nine_long();
void elims_test_1();
void elims_test_2();

void skills();

} // namespace auton