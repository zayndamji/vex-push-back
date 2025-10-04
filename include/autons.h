#include "barc/allianceColor.hpp"
#include "barc/api.hpp"

namespace barc {
enum AutonType { ELIMS, SIX_THREE, SOLO_AWP, SKILLS };
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;
extern barc::AutonSide side;

namespace auton {

void elims();
void six_three();
void solo_awp();
void sig_awp();
// void elims_test_1();
// void elims_test_2();

void skills();

} // namespace auton