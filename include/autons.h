#include "barc/allianceColor.hpp"
#include "barc/api.hpp"

namespace barc {
enum AutonType { NINE_LONG, SEVEN_WING, FOUR_WING, SIX_THREE, FOUR_FIVE, SOLO_AWP, SKILLS };
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;
extern barc::AutonSide side;

namespace auton {

void nine_long();
void seven_wing();
void four_wing();
void six_three();
void four_five();
void solo_awp();
void old_solo_awp();

void skills();

} // namespace auton