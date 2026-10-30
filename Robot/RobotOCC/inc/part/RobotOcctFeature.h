#ifndef _ROBOTOCC_FEATURE_H_
#define _ROBOTOCC_FEATURE_H_
#include "RobotExport.h"

#include "part/RobotOcctModelingTypes.h"

#include <memory>
#include <string>

#include <TopoDS_Shape.hxx>

struct ROBOTOCC_API RobotOcctPartRebuildContext
{
    TopoDS_Shape body;
    std::string linkedModelId;
};

class ROBOTOCC_API RobotOcctFeature
{
public:
    virtual ~RobotOcctFeature() = default;

    const std::string& id() const { return id_; }
    const std::string& name() const { return name_; }
    RobotOcctFeatureKind kind() const { return kind_; }
    bool isSuppressed() const { return suppressed_; }

    void setName(const std::string& name) { name_ = name; }
    void setSuppressed(bool suppressed) { suppressed_ = suppressed; }

    virtual std::unique_ptr<RobotOcctFeature> clone() const = 0;
    virtual bool rebuild(RobotOcctPartRebuildContext& context, std::string& errorMessage) const = 0;

protected:
    RobotOcctFeature(std::string id, std::string name, RobotOcctFeatureKind kind);

    std::string id_;
    std::string name_;
    RobotOcctFeatureKind kind_ = RobotOcctFeatureKind::Sketch;
    bool suppressed_ = false;
};

#endif // _ROBOTOCC_FEATURE_H_
