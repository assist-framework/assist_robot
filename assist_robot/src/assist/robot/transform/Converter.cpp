#include <assist/robot/transform/Converter.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::transform {

int ConverterClass = assist::core::ObjectFactory::RegisterObject()
.add<Converter >  (R"(* The `Converter` component converts a position between millimeters and meters.
     * It accepts a pose in the input frame and a boolean parameter to select conversion.
     * Based on this flag, it outputs the scaled pose for downstream processing in the task graph.)"
);

}
