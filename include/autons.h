#include "barc/intake.hpp"

enum AutonType { NEGATIVE, POSITIVE, AWP };
enum MatchType { QUALS, ELIMS, SKILLS };
enum RiskLevel { SAFE, RUSH };

extern barc::AllianceColor color;
extern AutonType autonType;
extern MatchType matchType;
extern RiskLevel riskLevel;
extern bool withAllianceStake;
