#include <assist/robot/transform/Converter.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::transform {

int ConverterClass = assist::core::RegisterObject("Converter")
.add_task<Converter >  ();

}
