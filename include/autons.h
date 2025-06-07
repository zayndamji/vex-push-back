#include "barc/intake.hpp"

enum AutonType { NEGATIVE, POSITIVE, AWP };
enum MatchType { QUALS, ELIMS, SKILLS };
enum RiskLevel { SAFE, RUSH };

extern barc::AllianceColor color;
extern AutonType autonType;
extern MatchType matchType;
extern RiskLevel riskLevel;
extern bool withAllianceStake;

void skills();
void solo_awp();
void negative_rush();
// void positive_rush();
void positive_quals_2_goal();
void positive_rush_red();
void positive_rush_blue();
void negative_safe();
void positive_safe_quals();
void positive_safe_elims_red();
void positive_safe_elims_blue();