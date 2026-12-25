// Arduino compiles root sources but skips ordinary subdirectories.
// Include each component implementation once for both IDE and CLI builds.
#include "Conductor/ConductorEngine.cpp"
#include "Conductor/TiltGravityConductor.cpp"
#include "Conductor/TestPatternConductor.cpp"
#include "HardwareDriver/ServoController.cpp"
#include "HardwareDriver/WandReceiver.cpp"
