#include "part/RobotOcctFeature.h"

RobotOcctFeature::RobotOcctFeature(std::string id, std::string name, RobotOcctFeatureKind kind)
    : id_(std::move(id))
    , name_(std::move(name))
    , kind_(kind)
{
}
