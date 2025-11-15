#include "barc/allianceColor.hpp"
#include "barc/api.hpp"

namespace barc {
enum AutonType { NINE_LONG, SEVEN_WING, SIX_THREE, SOLO_AWP, SKILLS };
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;
extern barc::AutonSide side;

namespace auton {

void nine_long();
void seven_wing();
void six_three();
void solo_awp();
void sig_awp();

void skills();

} // namespace auton