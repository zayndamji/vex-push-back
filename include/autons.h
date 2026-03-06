#include "barc/allianceColor.hpp"
#include "barc/api.hpp"

namespace barc {
enum AutonType { SEVEN_WING, FOUR_WING, FOUR_THREE, SOLO_AWP, PLACEHOLDER_1, PLACEHOLDER_2, SKILLS };
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;
extern barc::AutonSide side;
    
namespace auton {

void seven_wing();
void four_wing();
void four_wing_loader();
void four_three();
void solo_awp();

void placeholder_1();
void placeholder_2();

void skills();

} // namespace auton